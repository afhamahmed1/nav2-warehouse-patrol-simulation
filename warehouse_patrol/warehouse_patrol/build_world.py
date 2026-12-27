"""
Build the simulated world and the robot's map from config/layout.yaml.

Both come from one file, so the shelves on the map always match the simulation.
Run this from the package folder after changing the layout:

    python3 -m warehouse_patrol.build_world
"""

import math
from pathlib import Path

import yaml

RESOLUTION = 0.05  # metres per map pixel
FREE, OCCUPIED = 254, 0  # pixel values used by the ROS map format
MARGIN = 0.5  # metres of map outside the walls

WORLD = """<?xml version="1.0"?>
<!-- Made by build_world.py. Edit config/layout.yaml instead of this file. -->
<sdf version="1.9">
  <world name="warehouse">
    <physics name="default" type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <light name="sun" type="directional">
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="floor">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
          <material><ambient>0.6 0.6 0.6 1</ambient><diffuse>0.6 0.6 0.6 1</diffuse></material>
        </visual>
      </link>
    </model>
{boxes}
{movers}
  </world>
</sdf>
"""

BOX = """    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {z} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{length} {width} {height}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{length} {width} {height}</size></box></geometry>
          <material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material>
        </visual>
      </link>
    </model>"""

# These slide along an invisible rail. traffic.py tells them where to be.
MOVER = """    <model name="{name}">
      <pose>{x} {y} {z} 0 0 0</pose>
      <link name="body">
        <inertial>
          <mass>100</mass>
          <inertia><ixx>10</ixx><iyy>10</iyy><izz>10</izz></inertia>
        </inertial>
        <collision name="collision">
          <geometry><box><size>{length} {width} {height}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{length} {width} {height}</size></box></geometry>
          <material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material>
        </visual>
      </link>
      <joint name="rail" type="prismatic">
        <parent>world</parent>
        <child>body</child>
        <axis>
          <xyz>{ahead_x} {ahead_y} 0</xyz>
          <limit><lower>0</lower><upper>{distance}</upper></limit>
        </axis>
      </joint>
      <plugin filename="gz-sim-joint-position-controller-system"
              name="gz::sim::systems::JointPositionController">
        <joint_name>rail</joint_name>
        <topic>/{name}/position</topic>
        <use_velocity_commands>true</use_velocity_commands>
        <cmd_max>{top_speed}</cmd_max>
      </plugin>
    </model>"""

WALL_COLOUR = '0.8 0.8 0.75 1'
SHELF_COLOUR = '0.15 0.35 0.65 1'
FIXTURE_COLOUR = '0.45 0.5 0.45 1'
SURPRISE_COLOUR = '0.85 0.45 0.1 1'


def load_layout(path):
    """Read config/layout.yaml."""
    return yaml.safe_load(Path(path).read_text())


def make_walls(layout):
    """Return four walls just outside the floor area."""
    length, width = layout['size']
    t = layout['wall_thickness']
    x, y = (length + t) / 2, (width + t) / 2
    across = {'length': length + 2 * t, 'width': t, 'height': 1.0}
    along = {'length': t, 'width': width + 2 * t, 'height': 1.0}
    return [
        {'name': 'wall_south', 'x': 0.0, 'y': -y, **across},
        {'name': 'wall_north', 'x': 0.0, 'y': y, **across},
        {'name': 'wall_west', 'x': -x, 'y': 0.0, **along},
        {'name': 'wall_east', 'x': x, 'y': 0.0, **along},
    ]


def on_the_map(layout):
    """Return every box that the robot's map shows."""
    return [
        *make_walls(layout), *layout['inner_walls'], *layout['shelves'], *layout['fixtures'],
    ]


def make_mover(mover):
    """Return a model that slides from one point to another."""
    (x, y), (to_x, to_y) = mover['from'], mover['to']
    distance = math.dist((x, y), (to_x, to_y))
    return MOVER.format(
        **mover,
        x=x,
        y=y,
        z=mover['height'] / 2 + 0.02,  # just off the floor, so it does not drag
        ahead_x=round((to_x - x) / distance, 6),
        ahead_y=round((to_y - y) / distance, 6),
        distance=round(distance, 3),
        top_speed=round(mover['speed'] * 1.1, 3),  # a little extra, so it can keep up
    )


def make_world(layout):
    """Return the Gazebo world, including the obstacles that are not on the map."""
    groups = [
        (make_walls(layout) + layout['inner_walls'], WALL_COLOUR),
        (layout['shelves'], SHELF_COLOUR),
        (layout['fixtures'], FIXTURE_COLOUR),
        (layout['surprise_obstacles'], SURPRISE_COLOUR),
    ]
    boxes = [
        BOX.format(**box, z=box['height'] / 2, colour=colour)
        for group, colour in groups
        for box in group
    ]
    movers = [make_mover(mover) for mover in layout['movers']]
    return WORLD.format(boxes='\n'.join(boxes), movers='\n'.join(movers))


def make_map(layout):
    """Return the map image as rows of pixels (top row first) and its origin."""
    length, width = layout['size']
    edge = layout['wall_thickness'] + MARGIN
    origin = (-length / 2 - edge, -width / 2 - edge)
    columns = round((length + 2 * edge) / RESOLUTION)
    rows = round((width + 2 * edge) / RESOLUTION)
    boxes = on_the_map(layout)

    def pixel(column, row):
        x = origin[0] + (column + 0.5) * RESOLUTION
        y = origin[1] + (rows - row - 0.5) * RESOLUTION
        inside = any(
            abs(x - b['x']) <= b['length'] / 2 and abs(y - b['y']) <= b['width'] / 2
            for b in boxes
        )
        return OCCUPIED if inside else FREE

    return [[pixel(c, r) for c in range(columns)] for r in range(rows)], origin


def write_map(pixels, origin, folder):
    """Write warehouse.pgm and warehouse.yaml in the format Nav2 loads."""
    header = f'P5\n{len(pixels[0])} {len(pixels)}\n255\n'.encode()
    (folder / 'warehouse.pgm').write_bytes(header + b''.join(bytes(row) for row in pixels))
    info = {
        'image': 'warehouse.pgm',
        'mode': 'trinary',
        'resolution': RESOLUTION,
        'origin': [round(origin[0], 3), round(origin[1], 3), 0.0],
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.25,
    }
    (folder / 'warehouse.yaml').write_text(yaml.safe_dump(info, sort_keys=False))


def main():
    """Rebuild the files in worlds/ and maps/."""
    package = Path.cwd()
    layout_file = package / 'config' / 'layout.yaml'
    if not layout_file.exists():
        raise SystemExit('Run this from the package folder (the one with config/ in it)')
    layout = load_layout(layout_file)
    (package / 'worlds' / 'warehouse.sdf').write_text(make_world(layout))
    write_map(*make_map(layout), package / 'maps')
    print('Wrote worlds/warehouse.sdf and maps/warehouse.pgm')


if __name__ == '__main__':
    main()
