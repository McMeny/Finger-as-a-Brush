import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/mnt/c/Users/minua/OneDrive/Documents/PlatformIO/Projects/finger_brush/fab_ros2_ws/src/fab_sim/install/fab_sim'
