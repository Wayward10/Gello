cmake_minimum_required(VERSION 3.8)
project(device_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

find_package(rosidl_default_generators REQUIRED)
#加入.msg消息编译依赖

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/UrStates.msg"  #只是告诉 CMake 去寻找这个包。
  "msg/Joints.msg"
  "msg/GelloStates.msg"
  "msg/EEFPos.msg"
  "msg/SyncStates.msg"
  DEPENDENCIES std_msgs sensor_msgs geometry_msgs #这句话必须加 在生成消息这个具体步骤中，告诉编译器.msg会用到什么依赖
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
