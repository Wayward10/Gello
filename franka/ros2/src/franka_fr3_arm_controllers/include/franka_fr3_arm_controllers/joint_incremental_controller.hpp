// Copyright (c) 2025 Franka Robotics GmbH
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <Eigen/Eigen>
#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/publisher.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float32.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <string>
#include <mutex>
#include "franka_fr3_arm_controllers/motion_generator.hpp"

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace franka_fr3_arm_controllers {

class JointIncrementalController : public controller_interface::ControllerInterface {
 public:
  using Vector7d = Eigen::Matrix<double, 7, 1>;
  [[nodiscard]] controller_interface::InterfaceConfiguration command_interface_configuration()
      const override;
  [[nodiscard]] controller_interface::InterfaceConfiguration state_interface_configuration()
      const override;
  controller_interface::return_type update(const rclcpp::Time& time,
                                           const rclcpp::Duration& period) override;
  CallbackReturn on_init() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

 private:
  std::string arm_id_;  // Franka机械臂ID
  std::string robot_description_;  // Franka机械臂URDF描述
  const int num_joints = 7;  // Franka机械臂关节数量
  Vector7d q_;  // Franka机械臂当前位置
  Vector7d dq_;  // Franka机械臂当前速度
  Vector7d dq_filtered_;  // Franka机械臂滤波后的速度
  Vector7d k_gains_;  // Franka机械臂刚度增益
  Vector7d d_gains_;  // Franka机械臂阻尼增益
  double k_alpha_;  // 速度滤波参数
  bool move_to_start_position_finished_{false};  // 是否完成移动到起始位置
  rclcpp::Time start_time_;  // 开始时间
  std::unique_ptr<MotionGenerator> motion_generator_;  // 运动生成器
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscriber_ = nullptr;  // Gello关节状态订阅器（遥操作）
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr websocket_subscriber_ = nullptr;  // WebSocket/模型推理关节命令订阅器
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr gripper_state_subscriber_ = nullptr;  // 夹爪状态订阅器
  std::string control_mode_{"inference"};  // 控制模式：teleop（Gello遥操作）或 inference（模型推理）
  bool gello_position_values_valid_ = false;  // Gello位置值是否有效
  std::array<double, 7> gello_position_values_{0, 0, 0, 0, 0, 0, 0};  // Gello位置值
  rclcpp::Time last_joint_state_time_;  // 最后关节状态时间

  // Gello状态相关变量
  std::array<double, 7> init_joints_{0, 0, 0, 0, 0, 0, 0};  // 初始关节角度
//   std::array<double, 7> home_angles_{0, -0.785, 0, -2.356, 0, 1.571, 0.785};  // 右臂Home位置关节角度
  std::array<double, 7> home_angles_{0, -0.785, 0, -2.356, 0, 1.571, 0.785}; //左臂Home

  bool back_to_home_ = true;  // 是否回到home位置
  bool gripper_is_closed_ = false;  // 夹爪是否闭合
  int closure_count_ = 0;  // 夹爪闭合计数
  rclcpp::Time last_closure_time_;  // 上次闭合时间
  double double_tap_timeout_ = 0.5;  // 双击超时时间（秒）
  int publish_counter_ = 0;  // 发布计数器，用于降低发布频率
  static constexpr int publish_skip_count_ = 10;  // 每10次控制循环发布一次（100Hz）
  // 实测关节状态发布器 (franka_joint_states)
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_publisher_;
  // 期望关节状态发布器 (franka_exp_joint_states)
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr exp_joint_state_publisher_;
  // 标准末端位姿发布器
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr eef_pose_publisher_;
  // 末端位姿订阅器（订阅franka_robot_state_broadcaster/current_pose）
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr eef_pose_subscriber_;
  geometry_msgs::msg::Pose current_eef_pose_;  // 保存末端执行器位姿（标准 Pose 格式）
  std::mutex eef_pose_mutex_;  // 保护末端位姿数据的互斥锁
  bool eef_pose_received_ = false;  // 是否收到过末端位姿

  // 计算阻抗控制力矩
  Vector7d calculateTauDGains_(const Vector7d& q_goal);
  // 末端位姿回调函数
  void eefPoseCallback_(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  // 验证增益参数
  bool validateGains_(const std::vector<double>& gains, const std::string& gains_name);
  // 初始化运动生成器
  void initializeMotionGenerator_();
  // 更新关节状态
  void updateJointStates_();
  // 验证Gello位置值有效性
  void validateGelloPositions_(const sensor_msgs::msg::JointState& msg);
  // Gello状态回调函数（遥操作模式）
  void gelloStateCallback_(const sensor_msgs::msg::JointState& msg);
  // WebSocket/模型推理关节命令回调函数（推理模式）
  void websocketStateCallback_(const sensor_msgs::msg::JointState& msg);
  // 夹爪状态回调函数（用于夹爪双击检测）
  void gripperStateCallback_(const std_msgs::msg::Float32& msg);
  // 移动到home位置
  void moveToHome_();
  // 更新初始关节角度
  void updateInitJoints_();
};

}  // namespace franka_fr3_arm_controllers
