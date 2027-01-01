#!/usr/bin/env python3
"""
Draw a Nav2 map (.pgm + .yaml) from the obstacle poses in obstacle_course.world.

The map's (0, 0) is the Gazebo world origin, which is where the robot spawns.
Rerun this after moving obstacles:

    python3 scripts/generate_map.py obstacle_course.world maps/obstacle_course
"""
import argparse
import xml.etree.ElementTree as ET

import numpy as np

# Collision shapes from the yahboom_rosmaster_gazebo models, in metres.
SHAPES = {
    'model://cardboard_box': ('box', 0.50, 0.40),  # size along x, size along y
    'model://red_cylinder': ('circle', 0.015),  # radius
}

RESOLUTION = 0.05  # metres per pixel
X_MIN, X_MAX = -3.0, 13.0  # mapped area, metres
Y_MIN, Y_MAX = -4.0, 4.0
FREE, OCCUPIED = 254, 0


def read_obstacles(world_path):
    """Return (name, shape, x, y, yaw) for every known model in the world."""
    obstacles = []
    for include in ET.parse(world_path).getroot().iter('include'):
        name = include.findtext('name')
        uri = include.findtext('uri').strip()
        if uri not in SHAPES:
            raise SystemExit(f'{name}: no shape known for {uri}, add it to SHAPES')
        pose = [float(v) for v in include.findtext('pose').split()]
        obstacles.append((name, SHAPES[uri], pose[0], pose[1], pose[5]))
    return obstacles


def draw(obstacles):
    """Return the map image. Row 0 is the top of the map, which is Y_MAX."""
    # Sample each pixel on a fine grid so that thin poles are never missed.
    sub = 10
    step = RESOLUTION / sub
    xs = np.arange(X_MIN + step / 2, X_MAX, step)
    ys = np.arange(Y_MAX - step / 2, Y_MIN, -step)
    gx, gy = np.meshgrid(xs, ys)
    hit = np.zeros(gx.shape, dtype=bool)
    for _, shape, x, y, yaw in obstacles:
        # Rotate the samples into the obstacle's own frame.
        dx, dy = gx - x, gy - y
        lx = np.cos(yaw) * dx + np.sin(yaw) * dy
        ly = -np.sin(yaw) * dx + np.cos(yaw) * dy
        if shape[0] == 'box':
            hit |= (abs(lx) <= shape[1] / 2) & (abs(ly) <= shape[2] / 2)
        else:
            hit |= np.hypot(lx, ly) <= shape[1]
    rows, cols = hit.shape[0] // sub, hit.shape[1] // sub
    occupied = hit.reshape(rows, sub, cols, sub).any(axis=(1, 3))
    return np.where(occupied, OCCUPIED, FREE).astype(np.uint8)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('world')
    parser.add_argument('output', help='output path without an extension')
    args = parser.parse_args()

    obstacles = read_obstacles(args.world)
    image = draw(obstacles)
    with open(args.output + '.pgm', 'wb') as f:
        f.write(f'P5\n{image.shape[1]} {image.shape[0]}\n255\n'.encode())
        f.write(image.tobytes())
    with open(args.output + '.yaml', 'w', encoding='utf-8') as f:
        f.write(f'image: {args.output.split("/")[-1]}.pgm\n'
                'mode: trinary\n'
                f'resolution: {RESOLUTION}\n'
                f'origin: [{X_MIN}, {Y_MIN}, 0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    print(f'{len(obstacles)} obstacles -> {args.output}.pgm '
          f'({image.shape[1]} x {image.shape[0]} px)')


if __name__ == '__main__':
    main()
