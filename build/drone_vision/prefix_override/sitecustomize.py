import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/px4-wizard/ws/drone_vision/install/drone_vision'
