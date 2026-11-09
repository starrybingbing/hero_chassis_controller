#ifndef HERO_CHASSIS_CONTROLLER_HERO_CHASSIS_CONTROLLER_H
#define HERO_CHASSIS_CONTROLLER_HERO_CHASSIS_CONTROLLER_H

#include <array>
#include <memory>
#include <string>

#include <control_toolbox/pid.h>
#include <controller_interface/controller.h>
#include <geometry_msgs/Twist.h>
#include <hardware_interface/joint_command_interface.h>
#include <ros/ros.h>
#include <ros/subscriber.h>

namespace hero_chassis_controller {

class HeroChassisController
    : public controller_interface::Controller<hardware_interface::EffortJointInterface> {
 public:
  HeroChassisController() = default;
  ~HeroChassisController() override = default;

  bool init(hardware_interface::EffortJointInterface* effort_joint_interface,
            ros::NodeHandle& root_nh, ros::NodeHandle& controller_nh) override;

  void starting(const ros::Time& time) override;

  void update(const ros::Time& time, const ros::Duration& period) override;

 private:
  void cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg);

  static constexpr int kWheelNum = 4;

  std::array<hardware_interface::JointHandle, kWheelNum> joint_;
  std::array<control_toolbox::Pid, kWheelNum> pid_;
  std::array<std::string, kWheelNum> joint_names_;

  double target_velocity_[kWheelNum] = {0.0, 0.0, 0.0, 0.0};
  double max_command_{20.0};

  ros::Subscriber cmd_vel_sub_;
  double cmd_vx_{0.0};
  double cmd_vy_{0.0};
  double cmd_wz_{0.0};

  double wheel_radius_{0.07625};
  double half_base_{0.2};
  double half_track_{0.2};

  bool use_cmd_vel_{true};
};

}  // namespace hero_chassis_controller

#endif  // HERO_CHASSIS_CONTROLLER_HERO_CHASSIS_CONTROLLER_H
