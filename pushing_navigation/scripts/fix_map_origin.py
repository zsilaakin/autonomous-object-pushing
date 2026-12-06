#!/usr/bin/env python3
"""Shift a saved SLAM map so that the map frame equals the arena frame.

SLAM Toolbox starts the map frame at the robot's start pose (-2.4, -1.4, yaw 0).
Shifting the map origin by that pose makes map coordinates identical to the
arena coordinates in the project spec, so AMCL's initial pose and the mission
plan can use the spec values directly.

    ros2 run pushing_navigation fix_map_origin.py \
        ~/cse412_ws/src/autonomous-object-pushing/pushing_navigation/maps/arena.yaml
Then rebuild (colcon build --symlink-install) so the map is installed.
Run it exactly once per saved map (a marker comment prevents double shifting).
"""
import sys

import yaml

START_X, START_Y = -2.4, -1.4
MARKER = '# origin shifted to arena frame by fix_map_origin'


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(1)
    path = sys.argv[1]
    text = open(path).read()
    if MARKER in text:
        print('Map already shifted, nothing to do.')
        return
    data = yaml.safe_load(text)
    ox, oy, oyaw = data['origin']
    data['origin'] = [round(ox + START_X, 4), round(oy + START_Y, 4), oyaw]
    with open(path, 'w') as f:
        f.write(MARKER + '\n')
        yaml.safe_dump(data, f, default_flow_style=None, sort_keys=False)
    print(f'origin: [{ox}, {oy}] -> {data["origin"][:2]}')


if __name__ == '__main__':
    main()
