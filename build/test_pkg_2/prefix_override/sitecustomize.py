import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/kj/Desktop/cmput312-card-player-project/install/test_pkg_2'
