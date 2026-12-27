cmake_minimum_required(VERSION 3.8)
project(suspension_preview_v2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ---- 构建类型与优化级别 ----
# colcon build 不带 --cmake-args 时 CMAKE_BUILD_TYPE 为空，CMake 会按「无优化
# 标志」编译，等同 -O0。本包的点云解析（PCL 模板 + Eigen）在开启优化前后差
# 3-5 倍，因此给一个显式默认值；命令行仍可覆盖。完整说明见 CHANGELOG 3.2.3。
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "构建类型：Release/Debug/RelWithDebInfo" FORCE)
  message(STATUS "${PROJECT_NAME}: 未指定 CMAKE_BUILD_TYPE，默认 Release（-O3 -DNDEBUG）")
endif()

# -fno-math-errno 不改变 NaN/Inf 语义，安全；-ffast-math 会，故不用（见 CHANGELOG）。
add_compile_options(-fno-math-errno)

# -mcpu 只在 aarch64 上给，x86 CI 容器加了会因无效取值直接编译失败。
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND
   CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
  include(CheckCXXCompilerFlag)
  check_cxx_compiler_flag("-mcpu=cortex-a55" COMPILER_HAS_CORTEX_A55)
  if(COMPILER_HAS_CORTEX_A55)
    add_compile_options(-mcpu=cortex-a55)
    message(STATUS "${PROJECT_NAME}: 启用 -mcpu=cortex-a55")
  endif()
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# 显式依赖 PCL，不靠 pcl_ros 的传递依赖
find_package(PCL REQUIRED COMPONENTS common filters)

# 自定义消息
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RoadProfile.msg"
  "msg/Obstacle.msg"
  "msg/RoadObstacles.msg"
  DEPENDENCIES std_msgs
)

# ---- 核心库（不依赖 ROS，也不依赖 PCL）----
#   protocol / serial_port / suspension_driver（串口协议与作动器驱动）
#   road_trend / obstacle_detect / level_calibration（纯函数算法）
#   param_check（启动前参数校验）
#   profile_sink / serial_profile_sink（输出接口与串口实现）
#
# 这一层是 v3 控制包唯一需要的部分：拆开之后 v3 不再被 PCL 的依赖链拖住
# （此前静态库链 PCL，导出时把 QHULL/VTK/Boost 等导入目标一路带给下游）。
add_library(suspension_core STATIC
  src/protocol.cpp
  src/serial_port.cpp
  src/road_trend.cpp
  src/obstacle_detect.cpp
  src/level_calibration.cpp
  src/param_check.cpp
  src/profile_sink.cpp
  src/serial_profile_sink.cpp
  src/suspension_driver.cpp
)
set_target_properties(suspension_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(suspension_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# ---- 点云解析层（依赖 PCL）----
# 接口本身以 pcl::PointCloud<pcl::PointXYZ> 为输入，所以 extractor 与 pipeline
# 一起放在这一层；上层节点按需链接，核心库不反向依赖它。
add_library(suspension_extractor STATIC
  src/road_profile_extractor.cpp
  src/pipeline.cpp
)
set_target_properties(suspension_extractor PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(suspension_extractor PUBLIC suspension_core ${PCL_LIBRARIES})
target_include_directories(suspension_extractor PUBLIC ${PCL_INCLUDE_DIRS})

# 节点 1：路面预瞄
add_executable(road_preview_node
  src/road_preview_node.cpp
  src/ros_topic_sink.cpp
)
target_link_libraries(road_preview_node suspension_core suspension_extractor
                      ${PCL_LIBRARIES})
ament_target_dependencies(road_preview_node
  rclcpp sensor_msgs std_msgs visualization_msgs geometry_msgs
  tf2 tf2_ros pcl_conversions
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(road_preview_node "${cpp_typesupport_target}")

# 节点 2：悬架驱动
add_executable(suspension_driver_node src/suspension_driver_node.cpp)
target_link_libraries(suspension_driver_node suspension_core)
ament_target_dependencies(suspension_driver_node rclcpp std_msgs)

# 离线示例（不依赖 ROS 运行时）
add_executable(offline_demo examples/offline_demo.cpp)
target_link_libraries(offline_demo suspension_core suspension_extractor
                      ${PCL_LIBRARIES})

# 局部地面趋势的纯函数自检：不依赖 PCL、不依赖 ROS，因此可以在没有 PCL
# 的机器上单独编译验证（提取器本身要 PCL，只能靠 CI）
add_executable(trend_selftest examples/trend_selftest.cpp src/road_trend.cpp)
target_include_directories(trend_selftest PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include)

# 障碍物检测的纯函数自检（同样无 PCL / 无 ROS）
add_executable(obstacle_selftest
  examples/obstacle_selftest.cpp src/obstacle_detect.cpp)
target_include_directories(obstacle_selftest PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include)

# 串口协议的纯函数自检（CRC 标准向量 / 帧布局 / 坏帧拒收 / 毫米换算钳位）
add_executable(protocol_selftest
  examples/protocol_selftest.cpp src/protocol.cpp)
target_include_directories(protocol_selftest PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include)

# 虚拟水平面标定的纯函数自检（施密特正交化 / 正交性与手性 / 退化输入）
add_executable(level_selftest
  examples/level_selftest.cpp src/level_calibration.cpp)
target_include_directories(level_selftest PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include)

# 启动前参数校验的纯函数自检（致命判据 / 交叉关系 / 可疑项 / 默认配置）
# 链接 serial_port.cpp 是因为校验器复用 SerialPort::is_baud_supported 的波特率表，
# 避免"校验用的速率表"和"串口实际支持的速率表"各写一份、迟早漂移
add_executable(param_selftest
  examples/param_selftest.cpp src/param_check.cpp src/serial_port.cpp)
target_include_directories(param_selftest PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include)

# ---- B3：高度标定与 P0 板接口层（不依赖 ROS / PCL / 串口硬件，可纯离线编译）----
# 标定表加载/插值/钳位/序列化的纯函数自检（height_calibration + 共用检查逻辑）
add_executable(height_calib_selftest
  examples/height_calib_selftest.cpp src/height_calibration.cpp)
target_include_directories(height_calib_selftest PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/examples)
# 把模板 CSV 的绝对路径编进去：ctest 在构建目录里跑，相对路径命中不了会让
# [H7] 两条断言静默跳过（本机 46 项、CI 44 项，口径不一致且少测 2 项）
target_compile_definitions(height_calib_selftest PRIVATE
  CALIB_TEMPLATE_CSV_PATH="${CMAKE_CURRENT_SOURCE_DIR}/examples/calibration_template.csv")

# 标定 CLI 工具：validate / generate / sample / --selftest（同用一份检查逻辑）
add_executable(calibration_tool
  examples/calibration_tool.cpp src/height_calibration.cpp)
target_include_directories(calibration_tool PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/examples)
target_compile_definitions(calibration_tool PRIVATE
  CALIB_TEMPLATE_CSV_PATH="${CMAKE_CURRENT_SOURCE_DIR}/examples/calibration_template.csv")

# P0 板接口层自检：用 PTY 仿真板端，验证「mm -> 标定 -> 0xAA55(0x13) 帧」全链路
find_package(Threads REQUIRED)
add_executable(p0_link_selftest
  examples/p0_link_selftest.cpp
  src/p0_board_link.cpp src/suspension_driver.cpp
  src/serial_port.cpp src/protocol.cpp src/height_calibration.cpp)
target_include_directories(p0_link_selftest PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/examples)
target_link_libraries(p0_link_selftest PRIVATE Threads::Threads)

# 八个纯函数自检注册进 CTest：colcon test / ctest 会真正跑它们。
# 此前只有 install(TARGETS) 而没有 add_test，colcon test 是空的——
# "装了可执行但没有任何步骤调用它"正是这些自检长期不进 CI 的原因。
include(CTest)
if(BUILD_TESTING)
  enable_testing()
  add_test(NAME trend_selftest COMMAND trend_selftest)
  add_test(NAME obstacle_selftest COMMAND obstacle_selftest)
  add_test(NAME protocol_selftest COMMAND protocol_selftest)
  add_test(NAME level_selftest COMMAND level_selftest)
  add_test(NAME param_selftest COMMAND param_selftest)
  add_test(NAME height_calib_selftest COMMAND height_calib_selftest)
  add_test(NAME calibration_tool_selftest COMMAND calibration_tool --selftest)
  add_test(NAME p0_link_selftest COMMAND p0_link_selftest)
  set_tests_properties(p0_link_selftest PROPERTIES TIMEOUT 15)
endif()

# 安装
install(TARGETS road_preview_node suspension_driver_node offline_demo
  trend_selftest obstacle_selftest protocol_selftest level_selftest param_selftest
  height_calib_selftest calibration_tool p0_link_selftest
  DESTINATION lib/${PROJECT_NAME})

# suspension_core 必须一并安装：下面 ament_export_libraries 声明了导出它，
# 而 v3 通过 find_package(suspension_preview_v2) 依赖它。只导出不安装的话，
# 下游包 configure 阶段会报
#   Package 'suspension_preview_v2' exports the library 'suspension_core'
#   which couldn't be found
# 静态库只需要 ARCHIVE，另外两项是为将来改成动态库留的。
# 核心库以"导出目标"安装：下游 v3 通过 find_package 拿到 imported target，
# 库路径、头文件、依赖都由目标自带，不需要下游拼路径或靠 -l 搜库。
# （suspension_extractor 依赖 PCL，只给本包内部使用，不导出。）
install(TARGETS suspension_core
  EXPORT suspension_core_targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include)
install(TARGETS suspension_extractor
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

# 导出头文件，供外部包 include
install(DIRECTORY include/
  DESTINATION include)

ament_export_include_directories(include)
ament_export_targets(suspension_core_targets HAS_LIBRARY_TARGET)
ament_export_dependencies(rosidl_default_runtime)

ament_package()
