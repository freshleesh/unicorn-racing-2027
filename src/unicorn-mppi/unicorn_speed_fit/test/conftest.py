import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
WORKSPACE = os.path.abspath(os.path.join(HERE, '..', '..', '..', '..'))
sys.path[:0] = [HERE, os.path.join(HERE, '..'), os.path.join(WORKSPACE, 'src', 'unicorn_control')]
