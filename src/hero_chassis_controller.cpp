#include "hero_chassis_controller/hero_chassis_controller.h"

#include <algorithm>
#include <string>
#include <vector>

#include <geometry_msgs/Twist.h>
#include <pluginlib/class_list_macros.hpp>

namespace hero_chassis_controller {

void HeroChassisController::cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg) {
  cmd_vx_ = msg->linear.x;
  cmd_vy_ = msg->linear.y;
  cmd_wz_ = msg->angular.z;
}

bool HeroChassisController::init(hardware_interface::EffortJointInterface* effort_joint_interface,
                                 ros::NodeHandle& root_nh, ros::NodeHandle& controller_nh) {
  (void)root_nh;

  XmlRpc::XmlRpcValue joints;
  if (!controller_nh.getParam("joints", joints) ||
      joints.getType() != XmlRpc::XmlRpcValue::TypeArray || joints.size() != kWheelNum) {
    ROS_ERROR("Parameter 'joints' must be a list of %d joint names", kWheelNum);
    return false;
  }

  for (int i = 0; i < kWheelNum; ++i) {
    joint_names_[i] = static_cast<std::string>(joints[i]);
    try {
      joint_[i] = effort_joint_interface->getHandle(joint_names_[i]);
    } catch (const hardware_interface::HardwareInterfaceException& e) {
      ROS_ERROR_STREAM("Cannot get handle for joint '" << joint_names_[i] << "': " << e.what());
      return false;
    }
  }

  controller_nh.param("max_command", max_command_, 20.0);

  for (int i = 0; i < kWheelNum; ++i) {
    ros::NodeHandle nh(controller_nh, joint_names_[i]);
    double kp = 0.0, ki = 0.0, kd = 0.0, i_clamp = 0.0;
    if (!nh.getParam("p", kp) || !nh.getParam("i", ki) || !nh.getParam("d", kd)) {
      ROS_ERROR_STREAM("PID gains (p/i/d) missing for joint '" << joint_names_[i] << "'");
      return false;
    }
    nh.param("i_clamp", i_clamp, 0.0);
    pid_[i].initPid(kp, ki, kd, i_clamp, -i_clamp);
    pid_[i].reset();
  }

  controller_nh.param("wheel_radius", wheel_radius_, 0.07625);
  controller_nh.param("half_base", half_base_, 0.2);
  controller_nh.param("half_track", half_track_, 0.2);
  controller_nh.param("use_cmd_vel", use_cmd_vel_, true);

  if (wheel_radius_ <= 0.0) {
    ROS_ERROR("wheel_radius must be positive, got %f", wheel_radius_);
    return false;
  }

  if (use_cmd_vel_) {
    cmd_vel_sub_ =
        controller_nh.subscribe("/cmd_vel", 1, &HeroChassisController::cmdVelCallback, this);
    ROS_INFO_STREAM("Subscribed to /cmd_vel, r=" << wheel_radius_
                                                 << " k=" << (half_base_ + half_track_));
  } else {
    double test_velocity = 0.0;
    controller_nh.param("test_velocity", test_velocity, 5.0);
    for (int i = 0; i < kWheelNum; ++i) {
      target_velocity_[i] = test_velocity;
    }
    ROS_WARN_STREAM("use_cmd_vel=false, all wheels locked at " << test_velocity);
  }

  ROS_INFO_STREAM("HeroChassisController ready");
  return true;
}

void HeroChassisController::starting(const ros::Time& /*time*/) {
  for (int i = 0; i < kWheelNum; ++i) {
    pid_[i].reset();
  }
}

void HeroChassisController::update(const ros::Time& /*time*/, const ros::Duration& period) {
  if (use_cmd_vel_) {
    const double k = half_base_ + half_track_;
    target_velocity_[0] = (cmd_vx_ - cmd_vy_ - k * cmd_wz_) / wheel_radius_;  // LF
    target_velocity_[1] = (cmd_vx_ + cmd_vy_ + k * cmd_wz_) / wheel_radius_;  // RF
    target_velocity_[2] = (cmd_vx_ + cmd_vy_ - k * cmd_wz_) / wheel_radius_;  // LB
    target_velocity_[3] = (cmd_vx_ - cmd_vy_ + k * cmd_wz_) / wheel_radius_;  // RB
  }

  for (int i = 0; i < kWheelNum; ++i) {
    const double measured = joint_[i].getVelocity();
    const double error = target_velocity_[i] - measured;
    double effort = pid_[i].computeCommand(error, period);
    effort = std::max(-max_command_, std::min(max_command_, effort));
    joint_[i].setCommand(effort);
  }
}

}  // namespace hero_chassis_controller

PLUGINLIB_EXPORT_CLASS(hero_chassis_controller::HeroChassisController,
                       controller_interface::ControllerBase)
