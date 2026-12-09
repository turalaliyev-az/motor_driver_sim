cmake_minimum_required(VERSION 3.16)
project(robot_arm_can LANGUAGES C CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_C_STANDARD 11)
if(CMAKE_COMPILER_IS_GNUCXX)
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

# Firmware və PC kodu kopyalanmır: layihənin kökündən götürülür (ros2_ws/src/robot_arm_can -> ../../..).
get_filename_component(_root "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
set(MOTOR_DRIVER_ROOT "${_root}" CACHE PATH "motor_driver_sim layihəsinin kökü")
set(FW   ${MOTOR_DRIVER_ROOT}/firmware)
set(HOST ${MOTOR_DRIVER_ROOT}/host)
set(SIM  ${MOTOR_DRIVER_ROOT}/sim)
if(NOT EXISTS ${FW}/can/can_master.c)
  message(FATAL_ERROR "firmware tapılmadı: ${FW}. -DMOTOR_DRIVER_ROOT=... verin")
endif()

# --- ros2_control plagini ---
add_library(robot_arm_can SHARED
  src/can_arm_system.cpp
  ${FW}/can/canproto.c
  ${FW}/can/can_master.c
  ${HOST}/canif.c)
target_include_directories(robot_arm_can PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${FW}>
  $<BUILD_INTERFACE:${FW}/can>
  $<BUILD_INTERFACE:${HOST}>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(robot_arm_can hardware_interface pluginlib rclcpp rclcpp_lifecycle)
pluginlib_export_plugin_description_file(hardware_interface robot_arm_can.xml)

# --- PC alətləri (ROS-suz C) ---
set(FW_NODE_SRC
  ${FW}/motor_ctrl.c ${FW}/mc_ident.c ${FW}/stepper_ctrl.c ${FW}/backlash.c ${FW}/axis_dc.c ${FW}/axis_stepper.c ${FW}/axis_param.c
  ${FW}/node_sys.c ${FW}/param_store.c
  ${FW}/can/canproto.c ${FW}/can/can_node.c ${FW}/can/can_master.c)
add_executable(node_emu ${HOST}/node_emu.c ${HOST}/node_hw.c ${HOST}/canif.c ${FW_NODE_SRC} ${SIM}/plant.c
  ${SIM}/stepper_plant.c)
target_include_directories(node_emu PRIVATE ${FW} ${FW}/can ${HOST} ${SIM})
target_compile_options(node_emu PRIVATE -O2)
target_link_libraries(node_emu m)

# node_tool: real lövhələrin quraşdırılması / diaqnostikası (ros2 run robot_arm_can node_tool -i can0 scan)
add_executable(node_tool ${HOST}/node_tool.c ${HOST}/canif.c ${FW_NODE_SRC})
target_include_directories(node_tool PRIVATE ${FW} ${FW}/can ${HOST})
target_compile_options(node_tool PRIVATE -O2)
target_link_libraries(node_tool m)

# master_demo -c: Kartezian rejim (Lie qrupları ilə kinematika, firmware/kin)
set(FW_KIN_SRC ${FW}/kin/lie.c ${FW}/kin/kin.c ${FW}/kin/cart.c ${FW}/kin/arm_model.c)
add_executable(master_demo ${HOST}/master_demo.c ${HOST}/canif.c ${FW}/can/canproto.c ${FW}/can/can_master.c
  ${FW_KIN_SRC})
target_include_directories(master_demo PRIVATE ${FW} ${FW}/can ${FW}/kin ${HOST})
target_compile_options(master_demo PRIVATE -O2)
target_link_libraries(master_demo m)

# can_monitor: CAN bus-ı passiv dinləyir, RViz üçün komanda / ölçülən / həqiqi (Gazebo) alət ucu yolları
add_executable(can_monitor src/can_monitor.cpp ${HOST}/canif.c ${FW}/can/canproto.c ${FW_KIN_SRC})
target_include_directories(can_monitor PRIVATE ${FW} ${FW}/can ${FW}/kin ${HOST})
target_compile_options(can_monitor PRIVATE -O2)
ament_target_dependencies(can_monitor rclcpp sensor_msgs std_msgs visualization_msgs)

install(TARGETS robot_arm_can
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS node_emu node_tool master_demo can_monitor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)
ament_export_libraries(robot_arm_can)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_package()
