#pragma once

#include "bridge/ros2_bridge.h"
#include "perception/camera_model.h"
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <string>
#include <vector>

namespace omninav::ros2 {
CamId cameraIdFromSim(int index);
std::string opticalFrame(CamId cam);
builtin_interfaces::msg::Time stamp(TimeNs t_ns);
geometry_msgs::msg::PoseStamped truthPose(const VisualizationTruth& truth);
geometry_msgs::msg::TransformStamped truthTransform(const VisualizationTruth& truth);
geometry_msgs::msg::TransformStamped cameraTransform(const CameraModel& model, CamId cam);
sensor_msgs::msg::JointState jointState(const ModuleFeedback& feedback);
sensor_msgs::msg::CameraInfo cameraInfo(const Params& params, CamId cam, TimeNs t_ns);
sensor_msgs::msg::Image depthImage(const Params& params, CamId cam, TimeNs t_ns,
                                  const std::vector<float>& depth);
sensor_msgs::msg::PointCloud2 pointCloud(const Params& params, CamId cam, TimeNs t_ns,
                                       const std::vector<float>& depth, std::size_t stride = 4);
} // namespace omninav::ros2