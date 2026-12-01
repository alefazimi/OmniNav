#include "bridge/ros2_bridge.h"
#include "bridge/ros2_messages.h"
#include "bridge/visualization_queue.h"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/u_int64.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <atomic>
#include <cstdio>
#include <stdexcept>
#include <thread>

namespace omninav {
namespace {
class Bridge final : public Ros2Bridge {
 public:
  explicit Bridge(const Params& params) : params_(params) {
    context_ = std::make_shared<rclcpp::Context>();
    // Separate context, no global init/signal handlers and no ROS argv parsing:
    // the GUI owns its signal handling. This tap has no subscriptions/executor.
    context_->init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("omninav_bridge", rclcpp::NodeOptions().context(context_));
    const auto sensors = rclcpp::SensorDataQoS().keep_last(2);
    clock_ = node_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::QoS(1).best_effort());
    joints_ = node_->create_publisher<sensor_msgs::msg::JointState>("/joint_states", sensors);
    pose_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("/ground_truth/pose", sensors);
    path_ = node_->create_publisher<nav_msgs::msg::Path>("/ground_truth/path", rclcpp::QoS(1).transient_local());
    diagnostics_ = node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", rclcpp::QoS(1));
    contacts_ = node_->create_publisher<std_msgs::msg::UInt64>("/ground_truth/obstacle_contact_samples", rclcpp::QoS(1).transient_local());
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*node_);
    static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*node_);
    CameraModel model(params_.fx_px, params_.cx_px, params_.cy_px);
    std::vector<geometry_msgs::msg::TransformStamped> mounts;
    for (int i = 0; i < kNumCams; ++i) {
      const auto cam = static_cast<CamId>(i);
      const auto topic = std::string("/cameras/") + camName(cam);
      images_[i] = node_->create_publisher<sensor_msgs::msg::Image>(topic + "/depth/image_raw", sensors);
      infos_[i] = node_->create_publisher<sensor_msgs::msg::CameraInfo>(topic + "/depth/camera_info", sensors);
      clouds_[i] = node_->create_publisher<sensor_msgs::msg::PointCloud2>(topic + "/points", sensors);
      mounts.push_back(ros2::cameraTransform(model, cam));
    }
    static_tf_->sendTransform(mounts);
    path_message_.header.frame_id = "world";
    worker_ = std::thread([this] { run(); });
  }

  ~Bridge() override {
    queue_.requestStop();
    if (worker_.joinable()) worker_.join();
    context_->shutdown("bridge stopped");
  }

  void onState(const VisualizationTruth& truth) override {
    if (failed_.load(std::memory_order_relaxed)) return;
    if (truth.planar.t_ns - last_state_ns_ < 20000000LL) return; // 50 Hz, sim time
    last_state_ns_ = truth.planar.t_ns;
    queue_.push({truth, std::nullopt, {}});
  }

  void onDepth(const DepthFrame& f, const VisualizationTruth& truth) override {
    if (failed_.load(std::memory_order_relaxed)) return;
    if (f.cam < 0 || f.cam >= kNumCams || !f.depth_m || f.width <= 0 || f.height <= 0 ||
        static_cast<std::size_t>(f.width) != params_.img_width_px ||
        static_cast<std::size_t>(f.height) != params_.img_height_px || f.t_ns != truth.planar.t_ns) {
      ++invalid_frames_;
      return;
    }
    VisualizationPacket packet{truth, ros2::cameraIdFromSim(f.cam), {}};
    packet.depth.assign(f.depth_m, f.depth_m + params_.img_width_px * params_.img_height_px);
    queue_.push(std::move(packet));
  }

 private:
  void run() noexcept {
    try {
      while (auto packet = queue_.pop()) {
        if (!context_->is_valid()) break;
        const auto now = packet->truth.planar.t_ns;
        // Serialize clock, TF and data in timestamp order. Overwrites can drop
        // old observations but must never send /clock backwards.
        if (now < last_published_ns_) continue;
        if (now > last_published_ns_) {
          // A camera can coincide with a decimated state sample. The exact
          // pose is identical; publish that transform once, avoiding duplicate
          // TF timestamps while still delivering both packets' sensor data.
          rosgraph_msgs::msg::Clock clock; clock.clock = ros2::stamp(now); clock_->publish(clock);
          tf_->sendTransform(ros2::truthTransform(packet->truth));
          joints_->publish(ros2::jointState(packet->truth.joints));
          last_published_ns_ = now;
        }
        if (packet->cam) {
          const int i = static_cast<int>(*packet->cam);
          infos_[i]->publish(ros2::cameraInfo(params_, *packet->cam, now));
          images_[i]->publish(ros2::depthImage(params_, *packet->cam, now, packet->depth));
          clouds_[i]->publish(ros2::pointCloud(params_, *packet->cam, now, packet->depth));
        }
        if (now - last_path_ns_ >= 100000000LL) { // 10 Hz; bounded 5-minute trail
          const auto pose = ros2::truthPose(packet->truth); pose_->publish(pose);
          std_msgs::msg::UInt64 contacts; contacts.data=packet->truth.obstacle_contact_samples;
          contacts_->publish(contacts);
          path_message_.header.stamp = pose.header.stamp;
          if (path_message_.poses.size() >= 3000) path_message_.poses.erase(path_message_.poses.begin());
          path_message_.poses.push_back(pose); path_->publish(path_message_); last_path_ns_ = now;
        }
        if (now - last_diagnostics_ns_ >= 1000000000LL) {
          diagnostic_msgs::msg::DiagnosticArray diag; diag.header.stamp = ros2::stamp(now);
          diagnostic_msgs::msg::DiagnosticStatus status;
          status.name = "omninav/visualization_bridge"; status.hardware_id = "mujoco";
          status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
          status.message = "Visualization only; poses/TF are simulator truth, not SLAM";
          diagnostic_msgs::msg::KeyValue drops, invalid;
          drops.key = "queue_overwrites"; drops.value = std::to_string(queue_.dropCount());
          invalid.key = "invalid_depth_frames"; invalid.value = std::to_string(invalid_frames_.load());
          status.values = {drops, invalid}; diag.status.push_back(status); diagnostics_->publish(diag);
          last_diagnostics_ns_ = now;
        }
      }
    } catch (const std::exception& e) {
      failed_.store(true);
      std::fprintf(stderr, "[ros2] visualization stopped: %s (control remains independent)\n", e.what());
    } catch (...) {
      failed_.store(true);
      std::fprintf(stderr, "[ros2] visualization stopped: unknown error\n");
    }
  }

  Params params_;
  VisualizationQueue queue_;
  std::atomic<bool> failed_{false};
  std::atomic<std::uint64_t> invalid_frames_{0};
  TimeNs last_state_ns_{0}, last_published_ns_{-1}, last_path_ns_{0}, last_diagnostics_ns_{0};
  rclcpp::Context::SharedPtr context_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr contacts_;
  std::array<rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr, kNumCams> images_;
  std::array<rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr, kNumCams> infos_;
  std::array<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr, kNumCams> clouds_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
  nav_msgs::msg::Path path_message_;
  std::thread worker_; // destroyed/joined before publishers
};
} // namespace

std::unique_ptr<Ros2Bridge> makeRos2Bridge(const Params& params) {
  return std::make_unique<Bridge>(params);
}
} // namespace omninav