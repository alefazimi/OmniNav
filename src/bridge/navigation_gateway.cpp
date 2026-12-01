#include "bridge/navigation_gateway.h"
#include "bridge/command_freshness.h"
#include "bridge/ros2_messages.h"
#include "core/frame_queue.h"
#include "estimation/wheel_odometry.h"
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <thread>

namespace omninav {
namespace {
struct Packet {
  RobotState state{};
  std::array<double,9> covariance{};
  int cam{-1};
  std::vector<float> depth;
};
class Port final : public NavigationGateway {
 public:
  explicit Port(const Params& p) : params_(p) {
    context_ = std::make_shared<rclcpp::Context>(); context_->init(0,nullptr);
    node_ = std::make_shared<rclcpp::Node>("omninav_navigation_gateway",
        rclcpp::NodeOptions().context(context_));
    odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("/odometry/wheel",rclcpp::QoS(100));
    command_sub_ = node_->create_subscription<geometry_msgs::msg::TwistStamped>(
        "/navigation/cmd_vel", rclcpp::QoS(1), [this](const geometry_msgs::msg::TwistStamped& msg) {
      if (msg.header.frame_id != "base_link" || !std::isfinite(msg.twist.linear.x) ||
          !std::isfinite(msg.twist.linear.y) || !std::isfinite(msg.twist.angular.z) ||
          std::hypot(msg.twist.linear.x,msg.twist.linear.y) > 0.5 || std::abs(msg.twist.angular.z) > 0.8) {
        allowed_.store(false);
        std::lock_guard<std::mutex> lock(mu_); command_={};
        return;
      }
      std::lock_guard<std::mutex> lock(mu_);
      command_ = {msg.twist.linear.x,msg.twist.linear.y,msg.twist.angular.z,
          static_cast<TimeNs>(msg.header.stamp.sec)*1000000000LL+msg.header.stamp.nanosec,seq_++};
      received_ = std::chrono::steady_clock::now();
    });
    enable_sub_ = node_->create_subscription<std_msgs::msg::Bool>("/navigation/enabled",
        rclcpp::QoS(1), [this](const std_msgs::msg::Bool& msg) { allowed_.store(msg.data); });
    tracking_sub_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
        "/navigation/tracking", rclcpp::QoS(1), [this](const std_msgs::msg::Float64MultiArray& msg) {
      std::lock_guard<std::mutex> lock(mu_);
      tracking_=decodeTracking(msg.data);
      tracking_received_=std::chrono::steady_clock::now();
    });
    status_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/navigation/status", rclcpp::QoS(1).transient_local(), [this](const std_msgs::msg::String& msg) {
      std::lock_guard<std::mutex> lock(mu_);
      std::snprintf(status_.data(),status_.size(),"%s",msg.data.c_str());
    });
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*node_);
    mounts_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*node_);
    CameraModel model(p.fx_px,p.cx_px,p.cy_px);
    std::vector<geometry_msgs::msg::TransformStamped> transforms;
    for (int i=0;i<4;++i) {
      auto id = ros2::cameraIdFromSim(i);
      auto mount = ros2::cameraTransform(model,id);
      mount.header.frame_id = "base_link";
      mount.child_frame_id = frame(id); transforms.push_back(mount);
      cloud_pub_[i] = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
          std::string("/sensors/cameras/")+camName(id)+"/points",rclcpp::SensorDataQoS().keep_last(2));
    }
    mounts_->sendTransform(transforms);
    rclcpp::ExecutorOptions options; options.context=context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(options);
    executor_->add_node(node_);
    worker_ = std::thread([this]{ run(); });
  }
  ~Port() override {
    allowed_.store(false); queue_.requestStop();
    if (worker_.joinable()) worker_.join();
    context_->shutdown("navigation stopped");
  }
  RobotState onFeedback(const ModuleFeedback& f) override {
    odom_.update(f);
    if (f.t_ns-last_pub_ >= 20000000LL) {
      queue_.push({odom_.state(),odom_.covariance(),-1,{}}); last_pub_=f.t_ns;
    }
    return odom_.state();
  }
  void onDepth(const DepthFrame& f) override {
    if (!odom_.healthy() || f.cam<0 || f.cam>=4 || !f.depth_m ||
        f.width != static_cast<int>(params_.img_width_px) ||
        f.height != static_cast<int>(params_.img_height_px)) return;
    Packet packet{odom_.state(),odom_.covariance(),f.cam,{}};
    packet.depth.assign(f.depth_m,f.depth_m+f.width*f.height);
    queue_.push(std::move(packet));
  }
  OperatorCmd command(TimeNs now) override {
    std::lock_guard<std::mutex> lock(mu_);
    if (!valid(now)) return {0,0,0,now,seq_++};
    return command_; // preserve sender timestamp, never refresh stale intent
  }
  bool enabled(TimeNs now) override {
    std::lock_guard<std::mutex> lock(mu_); return valid(now);
  }
  TrackingDiagnostics diagnostics(TimeNs now) override {
    std::lock_guard<std::mutex> lock(mu_);
    auto d=tracking_; d.status=status_;
    d.wall_fresh=std::chrono::steady_clock::now()-tracking_received_<=std::chrono::seconds(1);
    d.active=trackingFresh(d,now) && valid(now) && d.wall_fresh;
    return d;
  }
 private:
  bool valid(TimeNs now) const {
    return allowed_.load() && !failed_.load() && odom_.healthy() &&
      commandFresh(now, command_.t_ns, std::chrono::steady_clock::now()-received_);
  }
  static std::string frame(CamId id) { return std::string("camera_")+camName(id)+"_optical_frame"; }
  void run() {
    try {
      TimeNs published=-1;
      while (auto packet=queue_.pop()) {
        executor_->spin_some(std::chrono::milliseconds(2));
        const auto& s=packet->state;
        if (s.t_ns>published) {
          nav_msgs::msg::Odometry msg;
          msg.header.stamp=ros2::stamp(s.t_ns); msg.header.frame_id="odom"; msg.child_frame_id="base_link";
          msg.pose.pose.position.x=s.x_m; msg.pose.pose.position.y=s.y_m;
          msg.pose.pose.orientation.z=std::sin(s.yaw_rad/2); msg.pose.pose.orientation.w=std::cos(s.yaw_rad/2);
          const double c=std::cos(s.yaw_rad),sn=std::sin(s.yaw_rad);
          msg.twist.twist.linear.x=c*s.vx_mps+sn*s.vy_mps;
          msg.twist.twist.linear.y=-sn*s.vx_mps+c*s.vy_mps; msg.twist.twist.angular.z=s.yaw_rate_radps;
          for (int i : {2,3,4}) { msg.pose.covariance[6*i+i]=1e6; msg.twist.covariance[6*i+i]=1e6; }
          constexpr int indices[]={0,1,5};
          for(int j=0;j<3;++j) for(int k=0;k<3;++k) {
            msg.twist.covariance[6*indices[j]+indices[k]]=packet->covariance[3*j+k];
            if(j==k) msg.pose.covariance[6*indices[j]+indices[k]]=0.001+s.t_ns*1e-9*0.0001;
          }
          odom_pub_->publish(msg);
          geometry_msgs::msg::TransformStamped t; t.header=msg.header; t.child_frame_id="base_link";
          t.transform.translation.x=s.x_m; t.transform.translation.y=s.y_m;
          t.transform.rotation=msg.pose.pose.orientation; tf_->sendTransform(t); published=s.t_ns;
        }
        if(packet->cam>=0) {
          auto id=ros2::cameraIdFromSim(packet->cam);
          auto cloud=ros2::pointCloud(params_,id,s.t_ns,packet->depth,4);
          cloud.header.frame_id=frame(id); cloud_pub_[packet->cam]->publish(cloud);
        }
      }
    } catch(const std::exception& e) {
      failed_.store(true); allowed_.store(false);
      std::fprintf(stderr,"[navigation] adapter failed; stopping: %s\n",e.what());
    }
  }
  Params params_; WheelOdometry odom_; FrameQueue<Packet> queue_{16};
  TimeNs last_pub_{0};
  rclcpp::Context::SharedPtr context_; rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::array<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr,4> cloud_pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr command_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr tracking_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  TrackingDiagnostics tracking_{};
  std::array<char,160> status_{};
  std::chrono::steady_clock::time_point tracking_received_{};
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> mounts_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::atomic<bool> allowed_{false},failed_{false};
  std::mutex mu_; OperatorCmd command_{}; std::uint64_t seq_{0};
  std::chrono::steady_clock::time_point received_{};
  std::thread worker_;
};
} // namespace
std::unique_ptr<NavigationGateway> makeNavigationGateway(const Params& p) { return std::make_unique<Port>(p); }
} // namespace omninav