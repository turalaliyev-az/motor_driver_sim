cmake_minimum_required(VERSION 3.16)
project(robot_arm_gazebo LANGUAGES C CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_C_STANDARD 11)
if(CMAKE_COMPILER_IS_GNUCXX)
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)

# Firmware və virtual node kodu kopyalanmır: layihənin kökündən (ros2_ws/src/robot_arm_gazebo -> ../../..)
get_filename_component(_root "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
set(MOTOR_DRIVER_ROOT "${_root}" CACHE PATH "motor_driver_sim layihəsinin kökü")
set(FW   ${MOTOR_DRIVER_ROOT}/firmware)
set(HOST ${MOTOR_DRIVER_ROOT}/host)
set(SIM  ${MOTOR_DRIVER_ROOT}/sim)
if(NOT EXISTS ${HOST}/node_hw.c)
  message(FATAL_ERROR "host/node_hw.c tapılmadı: ${HOST}. -DMOTOR_DRIVER_ROOT=... verin")
endif()

# CanNodes: gz-sim sistem plagini. İçində node_emu ilə eyni virtual sürücü lövhələri (firmware + motor modeli).
add_library(robot_arm_gz_nodes SHARED
  src/can_nodes_system.cpp
  ${HOST}/node_hw.c ${HOST}/canif.c
  ${FW}/motor_ctrl.c ${FW}/mc_ident.c ${FW}/stepper_ctrl.c ${FW}/backlash.c ${FW}/axis_dc.c ${FW}/axis_stepper.c ${FW}/axis_param.c
  ${FW}/node_sys.c ${FW}/param_store.c
  ${FW}/can/canproto.c ${FW}/can/can_node.c
  ${SIM}/plant.c ${SIM}/stepper_plant.c)
target_include_directories(robot_arm_gz_nodes PRIVATE ${FW} ${FW}/can ${HOST} ${SIM})
set_source_files_properties(${HOST}/node_hw.c ${HOST}/canif.c PROPERTIES COMPILE_OPTIONS "-O2")
target_compile_options(robot_arm_gz_nodes PRIVATE -O2)
target_link_libraries(robot_arm_gz_nodes
  gz-sim::gz-sim gz-plugin::register gz-transport::core gz-msgs::core m)

install(TARGETS robot_arm_gz_nodes LIBRARY DESTINATION lib)
install(DIRECTORY launch urdf worlds rviz DESTINATION share/${PROJECT_NAME})

# gz sim plagini GZ_SIM_SYSTEM_PLUGIN_PATH-da axtarır
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

ament_package()
