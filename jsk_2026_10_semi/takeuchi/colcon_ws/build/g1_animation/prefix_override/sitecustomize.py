import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/mech-user/semi/jsk_demos/jsk_2026_10_semi/takeuchi/colcon_ws/install/g1_animation'
