#!/usr/bin/env python3
"""Генератор мира склада для Gazebo Harmonic.

Запуск: python3 scripts/generate_world.py --output-dir .
Создаёт мир Gazebo, карту Nav2 и координаты станций из одной планировки.

Вся планировка задаётся списками ниже — чтобы сделать другую
конфигурацию проходов, достаточно поменять координаты стеллажей.
"""

import argparse
import math
from pathlib import Path

# Внутренняя область склада: x ∈ [-HALF_X, HALF_X], y ∈ [-HALF_Y, HALF_Y]
HALF_X, HALF_Y = 6.0, 4.0
WALL_T, WALL_H = 0.2, 1.0

# (имя, x, y, size_x, size_y, size_z, rgba)
SHELF_RGBA = "0.20 0.35 0.60 1"
PALLET_RGBA = "0.76 0.60 0.42 1"
OBSTACLES = [
    ("shelf_1", -2.0, 1.5, 0.6, 3.0, 1.5, SHELF_RGBA),
    ("shelf_2", 0.5, -1.5, 0.6, 3.0, 1.5, SHELF_RGBA),
    ("shelf_3", 3.0, 1.5, 0.6, 3.0, 1.5, SHELF_RGBA),
    ("pallet_1", -4.0, 1.0, 0.8, 0.8, 0.8, PALLET_RGBA),
    ("pallet_2", 4.5, -1.5, 0.8, 0.8, 0.8, PALLET_RGBA),
]

# Станции: (имя, x, y, rgba). Только визуал на полу, без коллизий.
STATIONS = [
    ("station_base", -5.0, -3.0, "1.0 0.85 0.0 1"),
    ("station_A", -0.8, 3.0, "0.9 0.1 0.1 1"),
    ("station_B", 1.8, -3.0, "0.1 0.8 0.2 1"),
    ("station_C", 5.0, 3.0, "0.1 0.4 1.0 1"),
]
STATION_SIZE = 0.8

# Labels used by follow_route.py. The model names still identify the delivery stations.
ROUTE_LABELS = {"station_base": "A", "station_B": "B", "station_C": "C", "station_A": "D"}
LETTER_PIXELS = {
    "A": (".###.", "##.##", "##.##", "#####", "##.##", "##.##", "##.##"),
    "B": ("####.", "##.##", "##.##", "####.", "##.##", "##.##", "####."),
    "C": (".####", "##...", "##...", "##...", "##...", "##...", ".####"),
    "D": ("####.", "##.##", "##.##", "##.##", "##.##", "##.##", "####."),
}


def box_model(name, x, y, sx, sy, sz, rgba, collision=True, z=None):
    z = sz / 2 if z is None else z
    coll = (
        f"""
        <collision name="collision">
          <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
        </collision>"""
        if collision
        else ""
    )
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {z} 0 0 0</pose>
      <link name="link">{coll}
        <visual name="visual">
          <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
          <material>
            <ambient>{rgba}</ambient>
            <diffuse>{rgba}</diffuse>
          </material>
        </visual>
      </link>
    </model>"""


def station_sign(name, x, y, rgba):
    """Paint a route label beside the parking pad, clear of the parked robot."""
    letter = ROUTE_LABELS[name]
    pixel_size = 0.085
    ink = "0.06 0.06 0.06 1" if letter in ("A", "B") else "1 1 1 1"
    # Place the sign on the interior side of the pad.
    sign_y = y + (0.73 if y < 0 else -0.73)
    pixels = []
    for row, pattern in enumerate(LETTER_PIXELS[letter]):
        for column, pixel in enumerate(pattern):
            if pixel == "#":
                dx = (column - 2) * pixel_size
                dy = (3 - row) * pixel_size
                pixels.append(
                    f'<visual name="pixel_{row}_{column}"><pose>{dx:.3f} {dy:.3f} 0.004 0 0 0</pose>'
                    f'<geometry><box><size>{pixel_size} {pixel_size} 0.002</size></box></geometry>'
                    f'<material><ambient>{ink}</ambient><diffuse>{ink}</diffuse></material></visual>'
                )
    glyph = "\n        ".join(pixels)
    return f"""
    <model name="{name}_label_{letter}">
      <static>true</static>
      <pose>{x} {sign_y:.2f} 0.003 0 0 0</pose>
      <link name="paint">
        <visual name="background">
          <geometry><box><size>0.56 0.65 0.004</size></box></geometry>
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
        </visual>
        {glyph}
      </link>
    </model>"""


def walls():
    wall_rgba = "0.6 0.6 0.6 1"
    lx = 2 * HALF_X + 2 * WALL_T
    ly = 2 * HALF_Y
    off_x = HALF_X + WALL_T / 2
    off_y = HALF_Y + WALL_T / 2
    return "".join([
        box_model("wall_north", 0, off_y, lx, WALL_T, WALL_H, wall_rgba),
        box_model("wall_south", 0, -off_y, lx, WALL_T, WALL_H, wall_rgba),
        box_model("wall_east", off_x, 0, WALL_T, ly, WALL_H, wall_rgba),
        box_model("wall_west", -off_x, 0, WALL_T, ly, WALL_H, wall_rgba),
    ])


def world_xml():
    obstacles = "".join(box_model(*o) for o in OBSTACLES)
    stations = "".join(
        box_model(n, x, y, STATION_SIZE, STATION_SIZE, 0.005, rgba, collision=False)
        + station_sign(n, x, y, rgba)
        for n, x, y, rgba in STATIONS
    )
    return f"""<?xml version="1.0"?>
<!-- Сгенерировано scripts/generate_world.py — правьте генератор, а не этот файл -->
<sdf version="1.9">
  <world name="warehouse">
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

    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>-9 -9 9 0 0.6 0.78</pose>
      </camera>
    </gui>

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
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
          <material>
            <ambient>0.8 0.8 0.8 1</ambient>
            <diffuse>0.8 0.8 0.8 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
{walls()}
{obstacles}
{stations}
  </world>
</sdf>"""


def occupancy_grid(resolution=0.05):
    """Rows start at the bottom (ROS convention); occupied if a box overlaps a cell.

    Unknown outside the warehouse; no footprint inflation here (Nav2 does it).
    """
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError("resolution must be a positive finite number")
    margin = 0.5
    origin_x, origin_y = -HALF_X - margin, -HALF_Y - margin
    width = math.ceil(2 * (HALF_X + margin) / resolution)
    height = math.ceil(2 * (HALF_Y + margin) / resolution)
    grid = bytearray([205]) * (width * height)
    for row in range(height):
        y = origin_y + (row + 0.5) * resolution
        for col in range(width):
            x = origin_x + (col + 0.5) * resolution
            if -HALF_X < x < HALF_X and -HALF_Y < y < HALF_Y:
                grid[row * width + col] = 254
    boxes = [(x, y, sx, sy) for _, x, y, sx, sy, _, _ in OBSTACLES]
    boxes += [
        (0, HALF_Y + WALL_T / 2, 2 * HALF_X + 2 * WALL_T, WALL_T),
        (0, -HALF_Y - WALL_T / 2, 2 * HALF_X + 2 * WALL_T, WALL_T),
        (HALF_X + WALL_T / 2, 0, WALL_T, 2 * HALF_Y),
        (-HALF_X - WALL_T / 2, 0, WALL_T, 2 * HALF_Y),
    ]
    for x, y, sx, sy in boxes:
        c0 = max(0, math.floor((x - sx / 2 - origin_x) / resolution + 1e-9))
        c1 = min(width, math.ceil((x + sx / 2 - origin_x) / resolution - 1e-9))
        r0 = max(0, math.floor((y - sy / 2 - origin_y) / resolution + 1e-9))
        r1 = min(height, math.ceil((y + sy / 2 - origin_y) / resolution - 1e-9))
        for row in range(r0, r1):
            grid[row * width + c0:row * width + c1] = bytes(c1 - c0)
    return width, height, origin_x, origin_y, grid


def generate_assets(output_dir, resolution=0.05):
    output_dir = Path(output_dir)
    (output_dir / 'worlds').mkdir(parents=True, exist_ok=True)
    (output_dir / 'maps').mkdir(parents=True, exist_ok=True)
    width, height, ox, oy, grid = occupancy_grid(resolution)
    (output_dir / 'worlds/warehouse.sdf').write_text(world_xml() + "\n")
    # PGM rows run from top to bottom, unlike the ROS OccupancyGrid.
    pixels = b''.join(grid[row * width:(row + 1) * width]
                      for row in reversed(range(height)))
    (output_dir / 'maps/warehouse.pgm').write_bytes(
        f'P5\n{width} {height}\n255\n'.encode('ascii') + pixels)
    (output_dir / 'maps/warehouse.yaml').write_text(
        f'image: warehouse.pgm\nmode: trinary\nresolution: {resolution}\n'
        f'origin: [{ox}, {oy}, 0.0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
    # Station coordinates share the Gazebo/map frame, including the base.
    entries = ''.join(f'  {ROUTE_LABELS[name]}: '
                      f'[{x}, {y}, 0.0]\n' for name, x, y, _ in STATIONS)
    (output_dir / 'maps/stations.yaml').write_text('stations:\n' + entries)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path,
                        help='Generate worlds/warehouse.sdf and maps/* together')
    parser.add_argument('--resolution', type=float, default=0.05)
    args = parser.parse_args()
    if args.output_dir:
        generate_assets(args.output_dir, args.resolution)
    else:
        print(world_xml())


if __name__ == "__main__":
    main()
