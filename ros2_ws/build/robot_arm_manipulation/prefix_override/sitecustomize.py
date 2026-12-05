import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/tural/motor_driver_sim/ros2_ws/install/robot_arm_manipulation'
