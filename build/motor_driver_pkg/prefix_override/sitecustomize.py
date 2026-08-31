import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/bbgbot3/bbgbot3_ws/install/motor_driver_pkg'
