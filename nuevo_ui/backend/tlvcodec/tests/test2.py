import sys
sys.path.insert(1, '/path/to/application/app/folder')
sys.path.append('../src/')
sys.path.append('../../..')


import os
from utils import *

f = FrameHeader()

f.numTotalBytes.value = 300
print(f.numTotalBytes.value)
print(f.numTotalBytes.payload[0])
print(f.numTotalBytes.payload[1])
print(f.numTotalBytes.payload[2])
print(f.numTotalBytes.payload[3])
