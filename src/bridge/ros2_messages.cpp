#include "bridge/ros2_messages.h"
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace omninav::ros2 {
namespace {
bool littleEndian() { const std::uint16_t one = 1; return *reinterpret_cast<const char*>(&one) == 1; }
bool validDepth(float d, const Params& p) { return std::isfinite(d) && d > 0 && d < p.depth_no_hit_m; }
void checkDepth(const Params& p, const std::vector<float>& depth) {
  if (depth.size() != p.img_width_px * p.img_height_px) throw std::invalid_argument("ROS depth buffer size mismatch");
}
} // namespace

CamId cameraIdFromSim(int index) {
  static constexpr std::array<CamId, 4> ids{CamId::kFront, CamId::kLeft, CamId::kBack, CamId::kRight};
  if (index < 0 || index >= kNumCams) throw std::invalid_argument("ROS camera index out of range");
  return ids[index];
}

std::string opticalFrame(CamId cam) {
  return std::string("ground_truth/camera_") + camName(cam) + "_optical_frame";
}

builtin_interfaces::msg::Time stamp(TimeNs t_ns) {
  if (t_ns < 0 || t_ns / 1000000000LL > std::numeric_limits<std::int32_t>::max())
    throw std::invalid_argument("ROS simulation timestamp out of range");
  builtin_interfaces::msg::Time out;
  out.sec = static_cast<std::int32_t>(t_ns / 1000000000LL);
  out.nanosec = static_cast<std::uint32_t>(t_ns % 1000000000LL);
  return out;
}

geometry_msgs::msg::PoseStamped truthPose(const VisualizationTruth& truth) {
  geometry_msgs::msg::PoseStamped out;
  out.header.stamp = stamp(truth.planar.t_ns);
  out.header.frame_id = "world";
  out.pose.position.x = truth.planar.x_m;
  out.pose.position.y = truth.planar.y_m;
  out.pose.position.z = truth.z_m;
  tf2::Quaternion q(truth.orientation_wxyz[1], truth.orientation_wxyz[2],
                    truth.orientation_wxyz[3], truth.orientation_wxyz[0]);
  q.normalize();
  out.pose.orientation.x = q.x(); out.pose.orientation.y = q.y();
  out.pose.orientation.z = q.z(); out.pose.orientation.w = q.w();
  return out;
}

geometry_msgs::msg::TransformStamped truthTransform(const VisualizationTruth& truth) {
  const auto pose = truthPose(truth);
  geometry_msgs::msg::TransformStamped out;
  out.header = pose.header;
  out.child_frame_id = "ground_truth/base_link";
  out.transform.translation.x = pose.pose.position.x;
  out.transform.translation.y = pose.pose.position.y;
  out.transform.translation.z = pose.pose.position.z;
  out.transform.rotation = pose.pose.orientation;
  return out;
}

geometry_msgs::msg::TransformStamped cameraTransform(const CameraModel& model, CamId cam) {
  const auto& e = model.extrinsics(cam);
  // Authored xyaxes are rounded literals. MuJoCo normalizes them; do the
  // same before converting to a unit quaternion (not raw MuJoCo camera axes).
  const auto unit = [](Vec3 v) { const double n = std::sqrt(v.x*v.x + v.y*v.y + v.z*v.z);
    return Vec3{v.x/n, v.y/n, v.z/n}; };
  const auto x = unit(e.cam_x_B), y = unit(e.cam_y_B), z = unit(e.cam_z_B);
  tf2::Quaternion q;
  tf2::Matrix3x3(x.x, y.x, z.x, x.y, y.y, z.y, x.z, y.z, z.z).getRotation(q);
  q.normalize();
  geometry_msgs::msg::TransformStamped out;
  out.header.frame_id = "ground_truth/base_link";
  out.child_frame_id = opticalFrame(cam);
  out.transform.translation.x = e.t_B.x; out.transform.translation.y = e.t_B.y;
  out.transform.translation.z = e.t_B.z;
  out.transform.rotation.x = q.x(); out.transform.rotation.y = q.y();
  out.transform.rotation.z = q.z(); out.transform.rotation.w = q.w();
  return out;
}

sensor_msgs::msg::JointState jointState(const ModuleFeedback& feedback) {
  sensor_msgs::msg::JointState out;
  out.header.stamp = stamp(feedback.t_ns);
  static const char* modules[] = {"front_left", "front_right", "back_left", "back_right"};
  for (int i = 0; i < 4; ++i) {
    out.name.push_back(std::string("mpo_700_caster_") + modules[i] + "_joint");
    out.position.push_back(feedback.steer_rad[i]); out.velocity.push_back(feedback.steer_rate_radps[i]);
  }
  for (int i = 0; i < 4; ++i) {
    out.name.push_back(std::string("mpo_700_wheel_") + modules[i] + "_joint");
    out.position.push_back(feedback.wheel_rad[i]); out.velocity.push_back(feedback.wheel_rate_radps[i]);
  }
  return out;
}

sensor_msgs::msg::CameraInfo cameraInfo(const Params& p, CamId cam, TimeNs t_ns) {
  sensor_msgs::msg::CameraInfo out;
  out.header.stamp = stamp(t_ns); out.header.frame_id = opticalFrame(cam);
  out.width = p.img_width_px; out.height = p.img_height_px;
  out.distortion_model = "plumb_bob"; out.d.assign(5, 0.0);
  out.k = {p.fx_px, 0, p.cx_px, 0, p.fx_px, p.cy_px, 0, 0, 1};
  out.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  out.p = {p.fx_px, 0, p.cx_px, 0, 0, p.fx_px, p.cy_px, 0, 0, 0, 1, 0};
  return out;
}

sensor_msgs::msg::Image depthImage(const Params& p, CamId cam, TimeNs t_ns,
                                  const std::vector<float>& depth) {
  checkDepth(p, depth);
  sensor_msgs::msg::Image out;
  out.header.stamp = stamp(t_ns); out.header.frame_id = opticalFrame(cam);
  out.width = p.img_width_px; out.height = p.img_height_px; out.encoding = "32FC1";
  out.is_bigendian = !littleEndian(); out.step = out.width * sizeof(float);
  out.data.resize(depth.size() * sizeof(float));
  for (std::size_t i = 0; i < depth.size(); ++i) {
    const float d = validDepth(depth[i], p) ? depth[i] : std::numeric_limits<float>::quiet_NaN();
    std::memcpy(out.data.data() + i * sizeof(float), &d, sizeof(float));
  }
  return out;
}

sensor_msgs::msg::PointCloud2 pointCloud(const Params& p, CamId cam, TimeNs t_ns,
                                       const std::vector<float>& depth, std::size_t stride) {
  checkDepth(p, depth);
  if (!stride) throw std::invalid_argument("ROS point stride must be positive");
  sensor_msgs::msg::PointCloud2 out;
  out.header.stamp = stamp(t_ns); out.header.frame_id = opticalFrame(cam);
  out.height = 1; out.is_dense = true; out.is_bigendian = !littleEndian(); out.point_step = 12;
  for (std::uint32_t i = 0; i < 3; ++i) {
    sensor_msgs::msg::PointField field;
    field.name = std::array<std::string, 3>{"x", "y", "z"}[i];
    field.offset = i * sizeof(float); field.datatype = sensor_msgs::msg::PointField::FLOAT32; field.count = 1;
    out.fields.push_back(field);
  }
  CameraModel model(p.fx_px, p.cx_px, p.cy_px);
  out.data.reserve(((p.img_width_px + stride - 1) / stride) * ((p.img_height_px + stride - 1) / stride) * 12);
  for (std::size_t v = 0; v < p.img_height_px; v += stride) {
    for (std::size_t u = 0; u < p.img_width_px; u += stride) {
      const float d = depth[v * p.img_width_px + u];
      if (!validDepth(d, p)) continue;
      const auto point = model.backprojectZDepth(u, v, d);
      const float xyz[] = {static_cast<float>(point.x), static_cast<float>(point.y), static_cast<float>(point.z)};
      const auto offset = out.data.size(); out.data.resize(offset + sizeof(xyz));
      std::memcpy(out.data.data() + offset, xyz, sizeof(xyz)); ++out.width;
    }
  }
  out.row_step = out.width * out.point_step;
  return out;
}
} // namespace omninav::ros2