#include <franka_fr3_arm_controllers/joint_incremental_controller.hpp>
#include <Eigen/Eigen>
#include <cassert>
#include <cmath>
#include <exception>
#include <string>
#include <thread>
#include <chrono>
#include <map>
#include "pluginlib/class_list_macros.hpp"
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float32.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

using std::placeholders::_1;

namespace franka_fr3_arm_controllers {

controller_interface::InterfaceConfiguration JointIncrementalController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/effort");
  }
  return config;
}

controller_interface::InterfaceConfiguration JointIncrementalController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/position");
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/velocity");
  }
  return config;
}

// Franka-Gello增量式控制更新函数
controller_interface::return_type JointIncrementalController::update(
    const rclcpp::Time& /*time*/,
    const rclcpp::Duration& /*period*/) {
  updateJointStates_();
  Vector7d q_goal;
  Vector7d tau_d_calculated;

  // 使用静态map按arm_id保存上次目标，支持多实例
  static std::map<std::string, Vector7d> last_q_goals;
  if (last_q_goals.find(arm_id_) == last_q_goals.end()) {
    last_q_goals[arm_id_] = q_; // 首次初始化为当前关节实测位置
  }
  Vector7d& last_q_goal = last_q_goals[arm_id_];

  // 根据控制模式选择不同的目标关节生成逻辑（参考 UR5eNode 的 model_control 设计）
  if (control_mode_ == "inference") {
    // 推理模式：先回到 home，再跟随 websocket/action 的关节命令（绝对角度）
    // 阶段1：移动到 home 位置（与 teleop 相同）
    if (!move_to_start_position_finished_) {
      if (motion_generator_) {
        auto trajectory_time = this->get_node()->now() - start_time_;
        auto motion_generator_output = motion_generator_->getDesiredJointPositions(trajectory_time);
        move_to_start_position_finished_ = motion_generator_output.second;
        q_goal = motion_generator_output.first;
      } else {
        q_goal = q_;
      }
    } else {
      // 阶段2：跟随 websocket/action 的关节命令（直接使用，不做平滑）
      if (!gello_position_values_valid_) {
        q_goal = last_q_goal;
      } else {
        for (int i = 0; i < num_joints; ++i) {
          q_goal(i) = gello_position_values_[i];
        }
      }
    }
  } else {
    // teleop 模式：保持原有 Gello 遥操作 + 回 home 逻辑
    // 阶段1：Franka 机械臂移动到 Gello 系统指定的起始位置
    if (!move_to_start_position_finished_) {
      // 检查 motion_generator_ 是否已初始化
      if (!motion_generator_) {
        // 尝试非阻塞初始化（仅在 Gello 状态有效时）
        if (gello_position_values_valid_) {
          // 非阻塞初始化：直接创建 motion_generator_，不等待
          Vector7d home_target;
          for (int i = 0; i < num_joints; ++i) {
            home_target(i) = home_angles_[i];
          }
          const double motion_generator_speed_factor = 0.5;
          motion_generator_ = std::make_unique<MotionGenerator>(motion_generator_speed_factor, q_, home_target);
          move_to_start_position_finished_ = false;
          start_time_ = this->get_node()->now();
          RCLCPP_WARN(get_node()->get_logger(), "Motion generator re-initialized in update loop");
        } else {
          RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                               "Motion generator not initialized and Gello state invalid! Maintaining current position.");
        }
        // 无论是否创建 motion_generator_，在未完成阶段1时保持当前位置
        q_goal = q_;
      }

      // 如果 motion_generator_ 已初始化，正常使用
      if (motion_generator_) {
        auto trajectory_time = this->get_node()->now() - start_time_;
        auto motion_generator_output = motion_generator_->getDesiredJointPositions(trajectory_time);
        move_to_start_position_finished_ = motion_generator_output.second;
        q_goal = motion_generator_output.first;
      }
    }

  // 阶段2：跟随 Gello 实时位置指令或回 home
  if (move_to_start_position_finished_) {
    if (back_to_home_) {
      for (int i = 0; i < num_joints; ++i) {
        q_goal(i) = home_angles_[i];
      }
    } else {
      // 期望目标（原始 Gello 映射）
      Vector7d target_goal;
      if (!gello_position_values_valid_) {
        // 无效时保持上次目标，避免突变或降回实测位置
        q_goal = last_q_goal;
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                             "Timeout: No valid Gello joint states, keeping last goal");
      } else {
        for (int i = 0; i < num_joints; ++i) {
          target_goal(i) = gello_position_values_[i] - init_joints_[i] + home_angles_[i];
        }
        // 指数平滑插值，低频输入下保持平稳过渡
        const double alpha = 0.1; // 可调，越小越平滑但响应更慢
        q_goal = last_q_goal + alpha * (target_goal - last_q_goal);
      }
    }
  }
  }  // end else (teleop mode)

  // 更新历史目标
  last_q_goal = q_goal;

  // 计算力矩并下发
  tau_d_calculated = calculateTauDGains_(q_goal);
  for (int i = 0; i < num_joints; ++i) {
    command_interfaces_[i].set_value(tau_d_calculated(i));
  }


  // 发布标准关节状态：7实测 + 7期望，共14维
  if (joint_state_publisher_) {
    sensor_msgs::msg::JointState joints_msg;
    joints_msg.header.stamp = get_node()->now();
    joints_msg.header.frame_id = arm_id_.empty() ? "fr3_base_link" : arm_id_ + std::string("_base_link");

    joints_msg.name = {
      "fr3_joint1","fr3_joint2","fr3_joint3","fr3_joint4","fr3_joint5","fr3_joint6","fr3_joint7",
      "fr3_exp_joint1","fr3_exp_joint2","fr3_exp_joint3","fr3_exp_joint4","fr3_exp_joint5","fr3_exp_joint6","fr3_exp_joint7"
    };

    joints_msg.position.resize(2 * num_joints);
    joints_msg.velocity.resize(2 * num_joints);
    joints_msg.effort.resize(2 * num_joints);

    for (int i = 0; i < num_joints; ++i) {
      // 实测
      joints_msg.position[i] = q_(i);
      joints_msg.velocity[i] = dq_(i);
      joints_msg.effort[i] = tau_d_calculated(i);
      // 期望（插值后的目标）
      joints_msg.position[i + num_joints] = q_goal(i);
      joints_msg.velocity[i + num_joints] = 0.0;
      joints_msg.effort[i + num_joints] = 0.0;
    }

    joint_state_publisher_->publish(joints_msg);
  }

  // 发布标准末端位姿
  if (eef_pose_publisher_) {
    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = get_node()->now();
    pose_msg.header.frame_id = arm_id_.empty() ? "fr3_base_link" : arm_id_ + std::string("_base_link");

    {
      std::lock_guard<std::mutex> lock(eef_pose_mutex_);
      if (eef_pose_received_) {
        pose_msg.pose = current_eef_pose_;
      } else {
        pose_msg.pose.position.x = 0.0;
        pose_msg.pose.position.y = 0.0;
        pose_msg.pose.position.z = 0.0;
        pose_msg.pose.orientation.x = 0.0;
        pose_msg.pose.orientation.y = 0.0;
        pose_msg.pose.orientation.z = 0.0;
        pose_msg.pose.orientation.w = 1.0;
      }
    }

    eef_pose_publisher_->publish(pose_msg);
  }

  return controller_interface::return_type::OK;
}

// WebSocket/模型推理关节命令回调函数 - 接收来自模型推理的关节目标（绝对角度）
void JointIncrementalController::websocketStateCallback_(const sensor_msgs::msg::JointState& msg) {
  if (msg.position.size() < static_cast<size_t>(num_joints)) {
    RCLCPP_WARN(get_node()->get_logger(),
                "WebSocket joint state size %zu < expected %d", msg.position.size(), num_joints);
    return;
  }
  for (int i = 0; i < num_joints; ++i) {
    gello_position_values_[i] = msg.position[i];
  }
  validateGelloPositions_(msg);
  auto node_clock_type = get_node()->get_clock()->get_clock_type();
  last_joint_state_time_ = rclcpp::Time(msg.header.stamp, node_clock_type);
}

// Gello状态回调函数 - 接收来自Gello系统的关节状态
void JointIncrementalController::gelloStateCallback_(const sensor_msgs::msg::JointState& msg) {
  if (last_joint_state_time_.seconds() == 0.0) {
    return;
  }

  if (msg.position.size() < gello_position_values_.size()) {
    RCLCPP_WARN(get_node()->get_logger(), "Received joint state size is smaller than expected size.");
    return;
  }

  std::copy(msg.position.begin(), msg.position.begin() + gello_position_values_.size(),
            gello_position_values_.begin()); // 将Gello系统发送的关节位置数据复制到内部存储
  validateGelloPositions_(msg);
  auto node_clock_type = get_node()->get_clock()->get_clock_type();
  last_joint_state_time_ = rclcpp::Time(msg.header.stamp, node_clock_type);
}

// 夹爪状态回调函数 - 处理夹爪双击检测
void JointIncrementalController::gripperStateCallback_(const std_msgs::msg::Float32& msg) {
  auto current_time = rclcpp::Clock(get_node()->get_clock()->get_clock_type()).now();

  bool is_currently_closed = false;
  if (msg.data < 0.5) {
    is_currently_closed = true;
  }

  if (is_currently_closed && !gripper_is_closed_) {
    if ((current_time - last_closure_time_) < rclcpp::Duration::from_seconds(double_tap_timeout_)) {
      closure_count_++;
    } else {
      closure_count_ = 1;
    }

    last_closure_time_ = current_time;

    if (closure_count_ >= 2) {
      back_to_home_ = !back_to_home_;  // 切换状态

      if (back_to_home_) {
        moveToHome_();
        RCLCPP_INFO(get_node()->get_logger(), "Moving to home position");
      } else {
        updateInitJoints_(); // 更新初始关节角度
        RCLCPP_INFO(get_node()->get_logger(), "Updated initial joint angles, following Gello");
      }

      RCLCPP_INFO(get_node()->get_logger(), "Detected gripper double tap, back_to_home set to: %s",
                  back_to_home_ ? "true" : "false");
      closure_count_ = 0;  // 重置计数器
    }
  }
  gripper_is_closed_ = is_currently_closed;
}

CallbackReturn JointIncrementalController::on_init() {
  try {
    auto_declare<std::string>("arm_id", "");
    auto_declare<std::vector<double>>("k_gains", {});
    auto_declare<std::vector<double>>("d_gains", {});
    auto_declare<double>("k_alpha", 0.99);
    // 控制模式：teleop（Gello遥操作，默认）或 inference（模型推理，参考 UR5eNode 的 model_control）
    auto_declare<std::string>("control_mode", "teleop");

    auto_declare<std::vector<double>>("home_angles", {});
    auto_declare<double>("double_tap_timeout", 0.5);
  } catch (const std::exception& e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

// Franka-Gello增量式控制器配置函数 - 建立Franka机械臂与Gello系统的连接
CallbackReturn JointIncrementalController::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  arm_id_ = get_node()->get_parameter("arm_id").as_string();
  auto k_gains = get_node()->get_parameter("k_gains").as_double_array();
  auto d_gains = get_node()->get_parameter("d_gains").as_double_array();
  auto k_alpha = get_node()->get_parameter("k_alpha").as_double();
  auto home_angles = get_node()->get_parameter("home_angles").as_double_array();
  double_tap_timeout_ = get_node()->get_parameter("double_tap_timeout").as_double();
  control_mode_ = get_node()->get_parameter("control_mode").as_string();

  // 校验控制模式
  if (control_mode_ != "teleop" && control_mode_ != "inference") {
    RCLCPP_WARN(
        get_node()->get_logger(),
        "Invalid control_mode '%s', falling back to 'teleop'. Supported modes: 'teleop', 'inference'",
        control_mode_.c_str());
    control_mode_ = "teleop";
  }

  // 验证Home位置关节角度参数
  if (home_angles.size() == static_cast<size_t>(num_joints)) {
    for (int i = 0; i < num_joints; ++i) {
      home_angles_[i] = home_angles[i];
    }
  } else {
    RCLCPP_WARN(get_node()->get_logger(), "Home angles size mismatch, using default values");
  }

  if (!validateGains_(k_gains, "k_gains") || !validateGains_(d_gains, "d_gains")) {
    return CallbackReturn::FAILURE;
  }

  for (int i = 0; i < num_joints; ++i) {
    d_gains_(i) = d_gains.at(i);
    k_gains_(i) = k_gains.at(i);
  }

  if (k_alpha < 0.0 || k_alpha > 1.0) {
    RCLCPP_FATAL(get_node()->get_logger(), "k_alpha should be in the range [0, 1]");
    return CallbackReturn::FAILURE;
  }

  k_alpha_ = k_alpha;

  dq_filtered_.setZero();

  gripper_is_closed_ = false;
  closure_count_ = 0;
  back_to_home_ = true;
  // 统一用节点时钟类型初始化时间戳，避免时间源不一致
  auto node_clock_type = get_node()->get_clock()->get_clock_type();
  last_closure_time_ = rclcpp::Time(0, 0, node_clock_type);   // 初始化上次闭合时间
  last_joint_state_time_ = rclcpp::Time(0, 0, node_clock_type);  // 初始化最后关节状态时间

  // Use namespaced robot_state_publisher to fetch robot_description
  const std::string current_ns = get_node()->get_namespace();
  std::string rsp_node_name = "/robot_state_publisher";
  if (!current_ns.empty() && current_ns != "/") {
    rsp_node_name = current_ns + "/robot_state_publisher";
  }

  auto parameters_client =
      std::make_shared<rclcpp::AsyncParametersClient>(get_node(), rsp_node_name);
  parameters_client->wait_for_service();

  auto future = parameters_client->get_parameters({"robot_description"});
  auto result = future.get();
  if (!result.empty()) {
    robot_description_ = result[0].value_to_string();
  } else {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to get robot_description parameter.");
  }

  // 根据命名空间选择左右臂配置，并确定订阅/发布话题命名
  const std::string ns = get_node()->get_namespace();
  std::string robot_name_;  // 机器人名称
  if (ns.find("left") != std::string::npos) {
    robot_name_ = "fr3_left";
    // 左臂 home 姿态
    double left_home[7] = {0.0, -0.785, 0.0, -2.356, 0.0, 1.571, -0.785};
    for (int i = 0; i < num_joints; ++i) { home_angles_[i] = left_home[i]; }
  } else if (ns.find("right") != std::string::npos) {
    robot_name_ = "fr3_right";
    // 右臂 home 姿态
    double right_home[7] = {0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 2.356};
    for (int i = 0; i < num_joints; ++i) { home_angles_[i] = right_home[i]; }
  } else {
    RCLCPP_ERROR(get_node()->get_logger(), "命名空间必须包含 'left' 或 'right' 来区分机器人 (ns=%s)", ns.c_str());
  }

  std::string gello_topic = ns;
  if (!ns.empty() && ns[0] != '/') {
      gello_topic = "/" + ns;
  }
  gello_topic += "/gello/joint_states";
  std::string websocket_topic = ns;
  if (!ns.empty() && ns[0] != '/') {
    websocket_topic = "/" + ns;
  }
  websocket_topic += "/websocket/action";

  // 根据控制模式选择订阅话题（参考 UR5eNode 的 model_control 设计）
  if (control_mode_ == "inference") {
    RCLCPP_INFO(get_node()->get_logger(), "启用模型推理模式，订阅 WebSocket 动作, 主题: %s",
                websocket_topic.c_str());
    websocket_subscriber_ = get_node()->create_subscription<sensor_msgs::msg::JointState>(
        websocket_topic, 1,
        [this](const sensor_msgs::msg::JointState& msg) { websocketStateCallback_(msg); });
  } else {
    RCLCPP_INFO(get_node()->get_logger(), "启用 Gello 遥操作模式，订阅 Gello 状态, 主题: %s",
                gello_topic.c_str());
    joint_state_subscriber_ = get_node()->create_subscription<sensor_msgs::msg::JointState>(
        gello_topic, 1,
        [this](const sensor_msgs::msg::JointState& msg) { gelloStateCallback_(msg); });
  }

  // 创建夹爪状态订阅器，订阅夹爪宽度百分比话题
  std::string gripper_topic = ns;
  if (!ns.empty() && ns[0] != '/') {
      gripper_topic = "/" + ns;
  }
  gripper_topic += "/gripper_client/target_gripper_width_percent";
  RCLCPP_INFO(get_node()->get_logger(), "订阅夹爪状态, 主题: %s", gripper_topic.c_str());
  gripper_state_subscriber_ = get_node()->create_subscription<std_msgs::msg::Float32>(
      gripper_topic, 1,
      [this](const std_msgs::msg::Float32& msg) { gripperStateCallback_(msg); });

  // [修改] 更改发布话题名称，避免与系统默认的7维发布者冲突
  // 原来是 "franka/joint_states"，现在改为 "franka/joint_states_desired"
  joint_state_publisher_ = get_node()->create_publisher<sensor_msgs::msg::JointState>(
      "franka/joint_states_desired", 10);

  // 创建标准末端位姿发布器（在命名空间内发布 franka/eef_pose）
  eef_pose_publisher_ = get_node()->create_publisher<geometry_msgs::msg::PoseStamped>(
      "franka/eef_pose", 10);

  // 创建末端位姿订阅器（根据命名空间订阅对应的话题）
  std::string eef_pose_topic = ns;
  if (!ns.empty() && ns[0] != '/') {
    eef_pose_topic = "/" + ns;
  }
  eef_pose_topic += "/franka_robot_state_broadcaster/current_pose";

  eef_pose_subscriber_ = get_node()->create_subscription<geometry_msgs::msg::PoseStamped>(
      eef_pose_topic, 10,
      std::bind(&JointIncrementalController::eefPoseCallback_, this, std::placeholders::_1));
  RCLCPP_INFO(get_node()->get_logger(), "订阅末端位姿话题: %s", eef_pose_topic.c_str());

  // 配置成功，返回成功状态
  return CallbackReturn::SUCCESS;
}


CallbackReturn JointIncrementalController::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  initializeMotionGenerator_();
  dq_filtered_.setZero();
  start_time_ = this->get_node()->now();
  return CallbackReturn::SUCCESS;
}


auto JointIncrementalController::calculateTauDGains_(const Vector7d& q_goal) -> Vector7d {
  dq_filtered_ = (1 - k_alpha_) * dq_filtered_ + k_alpha_ * dq_;
  Vector7d tau_d_calculated;
  tau_d_calculated = k_gains_.cwiseProduct(q_goal - q_) + d_gains_.cwiseProduct(-dq_filtered_);
  return tau_d_calculated;
}

bool JointIncrementalController::validateGains_(const std::vector<double>& gains,
                                              const std::string& gains_name) {
  if (gains.empty()) {
    RCLCPP_FATAL(get_node()->get_logger(), "%s parameter not set", gains_name.c_str());
    return false;
  }

  if (gains.size() != static_cast<uint>(num_joints)) {
    RCLCPP_FATAL(get_node()->get_logger(), "%s should be of size %d but is of size %ld",
                 gains_name.c_str(), num_joints, gains.size());
    return false;
  }

  return true;
}

void JointIncrementalController::validateGelloPositions_(const sensor_msgs::msg::JointState& msg) {
  const double max_time_diff = 0.5;
  auto node_clock_type = get_node()->get_clock()->get_clock_type();
  rclcpp::Time current_time = rclcpp::Clock(node_clock_type).now();
  rclcpp::Time msg_time(msg.header.stamp, node_clock_type);
  auto time_since_last_joint_state = (current_time - last_joint_state_time_).seconds();
  auto time_since_msg_stamp = (current_time - msg_time).seconds();
  gello_position_values_valid_ =
      (time_since_last_joint_state < max_time_diff && time_since_msg_stamp < max_time_diff);
  if (!gello_position_values_valid_) {
    RCLCPP_WARN(get_node()->get_logger(),
                "Gello position values are not valid. Time since last joint state: %f // Time "
                "since message stamp: %f",
                time_since_last_joint_state, time_since_msg_stamp);
  }
}

void JointIncrementalController::updateJointStates_() {
  for (auto i = 0; i < num_joints; ++i) {
    const auto& position_interface = state_interfaces_.at(2 * i);
    const auto& velocity_interface = state_interfaces_.at(2 * i + 1);
    assert(position_interface.get_interface_name() == "position");
    assert(velocity_interface.get_interface_name() == "velocity");
    q_(i) = position_interface.get_value();
    dq_(i) = velocity_interface.get_value();
  }
}

void JointIncrementalController::initializeMotionGenerator_() {
  last_joint_state_time_ = rclcpp::Clock(get_node()->get_clock()->get_clock_type()).now();
  // teleop 模式：严格等待来自 Gello 的合法关节状态
  if (control_mode_ == "teleop") {
    while (!gello_position_values_valid_) {
      RCLCPP_WARN(get_node()->get_logger(), "Waiting for valid joint states from Gello system...");
      std::this_thread::sleep_for(std::chrono::milliseconds(1000));
      last_joint_state_time_ = get_node()->now();
    }
  } else {
    // inference 模式：不阻塞等待，可直接进入 home 轨迹并等待上层（模型）开始发布命令
    RCLCPP_WARN(
        get_node()->get_logger(),
        "control_mode is 'inference': skipping wait for Gello joint states at startup. "
        "Controller will hold last goal until valid WebSocket / model command is received.");
  }

  // teleop 和 inference 模式启动时都先移动到 home 位置
  // updateJointStates_();
  // for (int i = 0; i < num_joints; ++i) {
  //   q_goal(i) = home_angles_[i];
  // }
  // RCLCPP_INFO(get_node()->get_logger(), "Franka startup target (home): [%f, %f, %f, %f, %f, %f, %f]",
  //             q_goal(0), q_goal(1), q_goal(2), q_goal(3), q_goal(4), q_goal(5), q_goal(6));

  // // // 初始化初始关节角度为当前Gello位置
  // // for (int i = 0; i < num_joints; ++i) {
  // //   init_joints_[i] = gello_position_values_[i];
  // // }
  // // RCLCPP_INFO(get_node()->get_logger(), "Initial joint angles set to: [%f, %f, %f, %f, %f, %f, %f]",
  // //             init_joints_[0], init_joints_[1], init_joints_[2], init_joints_[3],
  // //             init_joints_[4], init_joints_[5], init_joints_[6]);

  // const double motion_generator_speed_factor = 0.01;
  // motion_generator_ = std::make_unique<MotionGenerator>(motion_generator_speed_factor, q_, q_goal);
  moveToHome_();
}

// 移动到home位置函数
void JointIncrementalController::moveToHome_() {
  RCLCPP_INFO(get_node()->get_logger(), "Setting target to home position: [%f, %f, %f, %f, %f, %f, %f]",
              home_angles_[0], home_angles_[1], home_angles_[2], home_angles_[3],
              home_angles_[4], home_angles_[5], home_angles_[6]);


  Vector7d home_target;
  updateJointStates_();
  for (int i = 0; i < num_joints; ++i) {
    home_target(i) = home_angles_[i];
  }
  const double motion_generator_speed_factor = 0.5;
  motion_generator_ = std::make_unique<MotionGenerator>(motion_generator_speed_factor, q_, home_target);

  // 重置运动状态，使运动生成器能够被使用
  move_to_start_position_finished_ = false;
  start_time_ = this->get_node()->now();
  RCLCPP_INFO(get_node()->get_logger(), "Moving to home position");
}

// 更新初始关节角度函数
void JointIncrementalController::updateInitJoints_() {
  for (int i = 0; i < num_joints; ++i) {
    init_joints_[i] = gello_position_values_[i];
  }

  RCLCPP_INFO(get_node()->get_logger(), "Updated initial joint angles: [%f, %f, %f, %f, %f, %f, %f]",
              init_joints_[0], init_joints_[1], init_joints_[2], init_joints_[3],
              init_joints_[4], init_joints_[5], init_joints_[6]);
}

// 末端位姿回调函数
void JointIncrementalController::eefPoseCallback_(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(eef_pose_mutex_);

  // 直接保存 Pose 数据，不需要转换
  current_eef_pose_ = msg->pose;

  eef_pose_received_ = true;
}


}  // 结束franka_fr3_arm_controllers命名空间

// NOLINTNEXTLINE - 忽略下一行的lint警告
// 导出Franka-Gello增量式控制器类为ROS2控制器插件
// 该插件使Franka机械臂能够跟随Gello系统的增量位置指令
PLUGINLIB_EXPORT_CLASS(franka_fr3_arm_controllers::JointIncrementalController,
                       controller_interface::ControllerInterface)
