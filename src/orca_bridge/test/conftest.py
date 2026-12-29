# 讓原始碼的 orca_bridge 不用安裝就能 import
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
