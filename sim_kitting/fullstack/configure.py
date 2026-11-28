"""Fetch and verify the released SONIC artifacts used by the rack controller."""
from pathlib import Path
from . import sonic
from .sonic_rack import PLANNER_SHA

def main():
    sonic.ASSETS['planner_sonic.onnx']=PLANNER_SHA
    sonic.fetch(Path(__file__).resolve().parent/'.sonic-models')
    print('NVIDIA SONIC planner and trackers verified.')

if __name__=='__main__':
    main()
