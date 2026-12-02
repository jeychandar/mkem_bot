#!/usr/bin/env python3
import argparse
import json
import math
import os
import random

DIRS = { 
    'N': (0.0, 1.0), 'E': (1.0, 0.0), 'S': (0.0, -1.0), 'W': (-1.0, 0.0),
    'NE': (math.sqrt(0.5), math.sqrt(0.5)), 'SE': (math.sqrt(0.5), -math.sqrt(0.5)),
    'NW': (-math.sqrt(0.5), math.sqrt(0.5)), 'SW': (-math.sqrt(0.5), -math.sqrt(0.5)),
}
GROUPS = {1: ('N', 'E'), 2: ('E', 'S'), 3: ('S', 'W'),
          4: ('W', 'N'), 5: ('NE', 'SE'), 6: ('NW', 'SW'), 7: ('SE', 'SW')}

V_NOMINAL = 0.20     
LEG_TIME = 10.0       
OBS_RADIUS = 0.08     
OBS_HEIGHT = 0.25 
OBS_WINDOWS = [(0.6, 0.9), (1.3, 1.6)]
LATERAL_MAX = 0.06

WORLD_HEADER = """<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{name}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>

    <gravity>0 0 -9.81</gravity>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.8 0.85 0.9 1</background>
      <grid>true</grid>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material><ambient>0.7 0.7 0.7 1</ambient><diffuse>0.7 0.7 0.7 1</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- North marker: green arrow along +y (North) at the origin -->
    <model name="north_marker">
      <static>true</static>
      <pose>0 0 0.001 0 0 1.5708</pose>
      <link name="link">
        <visual name="shaft">
          <pose>0.25 0 0 0 0 0</pose>
          <geometry><box><size>0.5 0.03 0.002</size></box></geometry>
          <material><ambient>0 0.6 0 1</ambient><diffuse>0 0.6 0 1</diffuse></material>
        </visual>
        <visual name="tip">
          <pose>0.55 0 0 0 0 0.7854</pose>
          <geometry><box><size>0.08 0.08 0.002</size></box></geometry>
          <material><ambient>0 0.6 0 1</ambient><diffuse>0 0.6 0 1</diffuse></material>
        </visual>
      </link>
    </model>
"""

OBSTACLE = """
    <model name="{name}">
      <static>true</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>
        </collision>
        <visual name="visual">
          <geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>
          <material><ambient>0.85 0.45 0.1 1</ambient><diffuse>0.85 0.45 0.1 1</diffuse></material>
        </visual>
      </link>
    </model>
"""


def place_leg(rng, start, u):
    n = (-u[1], u[0])  
    obs = []
    for lo, hi in OBS_WINDOWS:
        s = rng.uniform(lo, hi)
        d = rng.uniform(-LATERAL_MAX, LATERAL_MAX)
        obs.append((start[0] + s * u[0] + d * n[0], start[1] + s * u[1] + d * n[1]))
    return obs


def build_world(name, obstacles):
    sdf = WORLD_HEADER.format(name=name)
    for i, (x, y) in enumerate(obstacles):
        sdf += OBSTACLE.format(name=f'obstacle_{i + 1}', x=x, y=y, z=OBS_HEIGHT / 2,
                               r=OBS_RADIUS, h=OBS_HEIGHT)
    sdf += '  </world>\n</sdf>\n'
    return sdf


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--group', type=int, choices=sorted(GROUPS), help='group number (sets headings A, B)')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--out', default='.', help='output directory')
    ap.add_argument('--empty', action='store_true', help='write an obstacle-free world only')
    args = ap.parse_args()

    out = os.path.expanduser(args.out)
    os.makedirs(out, exist_ok=True)

    if args.empty:
        path = os.path.join(out, 'empty_task.sdf')
        with open(path, 'w') as f:
            f.write(build_world('mkem_task', []))
        print(path)
        return
    if args.group is None:
        ap.error('--group is required unless --empty is given')

    rng = random.Random(args.group * 100003 + args.seed)
    a, b = GROUPS[args.group]
    ua, ub = DIRS[a], DIRS[b]
    start = (rng.uniform(-1.0, 1.0), rng.uniform(-1.0, 1.0))
    yaw0 = rng.uniform(-math.pi, math.pi)
    leg = V_NOMINAL * LEG_TIME
    stop = (start[0] + leg * ua[0], start[1] + leg * ua[1])
    obstacles = place_leg(rng, start, ua) + place_leg(rng, stop, ub)

    stem = f'task_g{args.group}_s{args.seed}'
    sdf_path = os.path.join(out, stem + '.sdf')
    with open(sdf_path, 'w') as f:
        f.write(build_world('mkem_task', obstacles))

    meta = {
        'group': args.group, 'seed': args.seed,
        'heading_A': a, 'heading_B': b,
        'heading_A_deg_enu': math.degrees(math.atan2(ua[1], ua[0])),
        'heading_B_deg_enu': math.degrees(math.atan2(ub[1], ub[0])),
        'start': {'x': start[0], 'y': start[1], 'yaw': yaw0},
        'nominal_stop': {'x': stop[0], 'y': stop[1]},
        'nominal_speed': V_NOMINAL, 'leg_time': LEG_TIME,
        'obstacle_radius': OBS_RADIUS,
        'obstacles': [{'name': f'obstacle_{i + 1}', 'leg': 'A' if i < 2 else 'B', 'x': x, 'y': y}
                      for i, (x, y) in enumerate(obstacles)],
    }
    with open(os.path.join(out, stem + '.json'), 'w') as f:
        json.dump(meta, f, indent=2)

    print(f'World : {sdf_path}')
    print(f'Headings: A = {a} ({meta["heading_A_deg_enu"]:.0f} deg ENU), '
          f'B = {b} ({meta["heading_B_deg_enu"]:.0f} deg ENU)')
    print('Launch:')
    print(f'  ros2 launch mkem1883_wheeled sim.launch.py world:={sdf_path} '
          f'x:={start[0]:.3f} y:={start[1]:.3f} yaw:={yaw0:.3f}')


if __name__ == '__main__':
    main()
