#!/usr/bin/env python3
"""
Generate the maze world (worlds/maze.sdf), the ArUco marker models (models/aruco_*)
and the matching Nav2 map (maps/maze.pgm + maps/maze.yaml).

Students can change SEED / ROWS / COLS / CELL and re-run this to get a new maze:

    python3 tools/generate_maze.py            # writes worlds/maze.sdf + models/ + maps/
    python3 tools/generate_maze.py --ascii    # also prints the maze

The maze is a "perfect" maze (exactly one path between any two cells, no loops),
generated with a randomized depth-first search. In a perfect maze the left-hand
(wall follower) rule is guaranteed to find the exit.

Coordinates: cell (col=c, row=r) has its centre at
    x = (c + 0.5) * CELL,  y = (r + 0.5) * CELL
The robot starts in cell (0, 0) facing +x. The exit is an opening in the outer
east wall of cell (COLS-1, ROWS-1).

The map's frame is the Gazebo world frame, so a pose in `map` is a pose in Gazebo.
"""
import argparse
import os
import random

import cv2
import numpy as np

SEED = 7
ROWS = 5
COLS = 5
CELL = 1.2          # m, corridor width
WALL_T = 0.10       # m, wall thickness
WALL_H = 0.60       # m, wall height

# ArUco markers glued to walls: (marker_id, col, row, side)
# side = which wall of that cell the marker is on ('N','S','E','W');
# the marker faces into the cell.
MARKERS = [
    (0, 0, 0, 'E'),   # right in front of the robot at spawn
    (1, 1, 3, 'N'),
    (2, 3, 3, 'E'),
    (3, 0, 4, 'N'),
]
MARKER_SIZE = 0.20   # m, black square side (what you pass to the detector)
BOARD_SIZE = 0.26    # m, white board incl. quiet zone
MARKER_Z = 0.17      # m, height of marker centre
ARUCO_DICT = cv2.aruco.DICT_4X4_50

# Nav2 map (an exact occupancy grid - no SLAM needed)
MAP_RES = 0.05       # m/pixel
MAP_MARGIN = 0.5     # m of free space around the maze
MAP_EXIT_EXTRA = 1.0  # extra free space east of the exit, so there is room to drive out

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)


# --------------------------------------------------------------------------- maze
def make_maze(rows, cols, seed):
    """Return set of open passages {((c,r),(c2,r2)), ...} via randomized DFS."""
    rng = random.Random(seed)
    visited = {(0, 0)}
    stack = [(0, 0)]
    passages = set()
    while stack:
        c, r = stack[-1]
        nbrs = [(c + dc, r + dr) for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1))
                if 0 <= c + dc < cols and 0 <= r + dr < rows and (c + dc, r + dr) not in visited]
        if not nbrs:
            stack.pop()
            continue
        n = rng.choice(nbrs)
        passages.add(frozenset(((c, r), n)))
        visited.add(n)
        stack.append(n)
    return passages


def wall_segments(rows, cols, passages):
    """Return list of wall segments ((x1,y1),(x2,y2)) in metres (centre lines)."""
    segs = []
    # horizontal walls: between row r-1 and r at y = r*CELL
    for r in range(rows + 1):
        for c in range(cols):
            if 0 < r < rows and frozenset(((c, r - 1), (c, r))) in passages:
                continue
            segs.append(((c * CELL, r * CELL), ((c + 1) * CELL, r * CELL)))
    # vertical walls: between col c-1 and c at x = c*CELL
    for c in range(cols + 1):
        for r in range(rows):
            if 0 < c < cols and frozenset(((c - 1, r), (c, r))) in passages:
                continue
            if c == cols and r == rows - 1:
                continue  # exit opening
            segs.append(((c * CELL, r * CELL), (c * CELL, (r + 1) * CELL)))
    return merge_segments(segs)


def merge_segments(segs):
    """Merge collinear touching segments so the world has fewer, longer walls."""
    horiz, vert = {}, {}
    for (x1, y1), (x2, y2) in segs:
        if abs(y1 - y2) < 1e-9:
            horiz.setdefault(round(y1, 6), []).append(sorted((x1, x2)))
        else:
            vert.setdefault(round(x1, 6), []).append(sorted((y1, y2)))
    out = []
    for y, spans in horiz.items():
        for a, b in _merge_spans(spans):
            out.append(((a, y), (b, y)))
    for x, spans in vert.items():
        for a, b in _merge_spans(spans):
            out.append(((x, a), (x, b)))
    return out


def _merge_spans(spans):
    spans.sort()
    merged = [list(spans[0])]
    for a, b in spans[1:]:
        if a <= merged[-1][1] + 1e-9:
            merged[-1][1] = max(merged[-1][1], b)
        else:
            merged.append([a, b])
    return merged


def ascii_maze(rows, cols, passages):
    lines = []
    for r in reversed(range(rows)):
        top = '+'
        for c in range(cols):
            open_n = r < rows - 1 and frozenset(((c, r), (c, r + 1))) in passages
            top += ('   ' if open_n else '---') + '+'
        lines.append(top)
        mid = '|'
        for c in range(cols):
            open_e = c < cols - 1 and frozenset(((c, r), (c + 1, r))) in passages
            exit_ = c == cols - 1 and r == rows - 1
            cell = ' S ' if (c, r) == (0, 0) else '   '
            mid += cell + (' ' if (open_e or exit_) else '|')
        lines.append(mid + ('  <- EXIT' if r == rows - 1 else ''))
    lines.append('+' + '---+' * cols)
    return '\n'.join(lines)


# ------------------------------------------------------------------------ markers
def write_marker_model(marker_id):
    d = os.path.join(PKG, 'models', f'aruco_{marker_id}')
    os.makedirs(os.path.join(d, 'materials', 'textures'), exist_ok=True)
    px = 400
    inner = int(round(px * MARKER_SIZE / BOARD_SIZE))
    dictionary = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
    if hasattr(cv2.aruco, 'generateImageMarker'):
        img = cv2.aruco.generateImageMarker(dictionary, marker_id, inner)
    else:  # OpenCV < 4.7
        img = cv2.aruco.drawMarker(dictionary, marker_id, inner)
    board = np.full((px, px), 255, np.uint8)
    o = (px - inner) // 2
    board[o:o + inner, o:o + inner] = img
    # Gazebo maps the texture onto a plane with normal +x rotated by 90 deg clockwise;
    # pre-rotate it so the marker is upright on the wall (marker x = right, y = up).
    board = cv2.rotate(board, cv2.ROTATE_90_COUNTERCLOCKWISE)
    cv2.imwrite(os.path.join(d, 'materials', 'textures', f'aruco_{marker_id}.png'), board)

    with open(os.path.join(d, 'model.config'), 'w') as f:
        f.write(f"""<?xml version="1.0"?>
<model>
  <name>aruco_{marker_id}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>ArUco DICT_4X4_50 id {marker_id}, {MARKER_SIZE} m marker on a {BOARD_SIZE} m white board.
  Marker faces +x of the model frame.</description>
</model>
""")
    # A thin box; the texture is shown on the +x face. A plane with normal +x is used
    # for the visual so the texture is not mirrored.
    with open(os.path.join(d, 'model.sdf'), 'w') as f:
        f.write(f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="aruco_{marker_id}">
    <static>true</static>
    <link name="link">
      <visual name="marker">
        <pose>0.006 0 0 0 0 0</pose>
        <geometry>
          <plane><normal>1 0 0</normal><size>{BOARD_SIZE} {BOARD_SIZE}</size></plane>
        </geometry>
        <material>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
          <specular>0 0 0 1</specular>
          <pbr><metal>
            <albedo_map>model://aruco_{marker_id}/materials/textures/aruco_{marker_id}.png</albedo_map>
            <roughness>1.0</roughness><metalness>0.0</metalness>
          </metal></pbr>
        </material>
      </visual>
    </link>
  </model>
</sdf>
""")


def marker_pose(col, row, side):
    """Pose (x, y, z, yaw) of a marker on `side` wall of the cell, facing into the cell."""
    cx, cy = (col + 0.5) * CELL, (row + 0.5) * CELL
    h = CELL / 2 - WALL_T / 2
    return {
        'E': (cx + h, cy, MARKER_Z, np.pi),        # on east wall, faces -x (west)
        'W': (cx - h, cy, MARKER_Z, 0.0),
        'N': (cx, cy + h, MARKER_Z, -np.pi / 2),   # on north wall, faces -y
        'S': (cx, cy - h, MARKER_Z, np.pi / 2),
    }[side]


# ---------------------------------------------------------------------------- map
def write_map(segs):
    """Rasterise the walls into maps/maze.pgm (+ maze.yaml) for nav2_map_server."""
    x0, y0 = -MAP_MARGIN, -MAP_MARGIN
    x1, y1 = COLS * CELL + MAP_MARGIN + MAP_EXIT_EXTRA, ROWS * CELL + MAP_MARGIN
    w, h = int(round((x1 - x0) / MAP_RES)), int(round((y1 - y0) / MAP_RES))
    img = np.full((h, w), 254, np.uint8)            # 254 = free, 0 = occupied

    def px(x, y):  # world -> pixel (row 0 is the TOP of the image = largest y)
        return int(round((x - x0) / MAP_RES)), int(round((y1 - y) / MAP_RES))

    t = WALL_T / 2
    for (ax, ay), (bx, by) in segs:  # walls are axis-aligned boxes, like in world_sdf()
        c0, r0 = px(min(ax, bx) - t, max(ay, by) + t)
        c1, r1 = px(max(ax, bx) + t, min(ay, by) - t)
        img[max(r0, 0):r1, max(c0, 0):c1] = 0
    d = os.path.join(PKG, 'maps')
    os.makedirs(d, exist_ok=True)
    cv2.imwrite(os.path.join(d, 'maze.pgm'), img)
    with open(os.path.join(d, 'maze.yaml'), 'w') as f:
        f.write(f"""# Generated by tools/generate_maze.py (seed={SEED}). Frame: Gazebo world = Nav2 map.
image: maze.pgm
mode: trinary
resolution: {MAP_RES}
origin: [{x0}, {y0}, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
""")


# -------------------------------------------------------------------------- world
def world_sdf(segs):
    walls = []
    for i, ((x1, y1), (x2, y2)) in enumerate(segs):
        L = np.hypot(x2 - x1, y2 - y1) + WALL_T
        yaw = np.arctan2(y2 - y1, x2 - x1)
        mx, my = (x1 + x2) / 2, (y1 + y2) / 2
        geo = f'<box><size>{L:.3f} {WALL_T} {WALL_H}</size></box>'
        walls.append(f"""
      <collision name="wall_{i}_col">
        <pose>{mx:.3f} {my:.3f} {WALL_H / 2} 0 0 {yaw:.4f}</pose>
        <geometry>{geo}</geometry>
      </collision>
      <visual name="wall_{i}_vis">
        <pose>{mx:.3f} {my:.3f} {WALL_H / 2} 0 0 {yaw:.4f}</pose>
        <geometry>{geo}</geometry>
        <material><ambient>0.55 0.6 0.7 1</ambient><diffuse>0.55 0.6 0.7 1</diffuse></material>
      </visual>""")
    markers = []
    for mid, c, r, side in MARKERS:
        x, y, z, yaw = marker_pose(c, r, side)
        markers.append(f"""
    <include>
      <uri>model://aruco_{mid}</uri>
      <name>aruco_{mid}</name>
      <pose>{x:.3f} {y:.3f} {z} 0 0 {yaw:.4f}</pose>
    </include>""")

    return f"""<?xml version="1.0"?>
<!-- Generated by tools/generate_maze.py (seed={SEED}, {COLS}x{ROWS} cells of {CELL} m). Do not edit by hand. -->
<sdf version="1.9">
  <world name="maze">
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

    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>{COLS * CELL / 2} {-ROWS * CELL * 0.55} {ROWS * CELL * 1.1} 0 0.95 1.5708</pose>
      </camera>
    </gui>

    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.75 0.85 0.95 1</background>
      <shadows>true</shadows>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
          <material><ambient>0.35 0.4 0.35 1</ambient><diffuse>0.35 0.4 0.35 1</diffuse></material>
        </visual>
      </link>
    </model>

    <model name="maze_walls">
      <static>true</static>
      <link name="walls">{''.join(walls)}
      </link>
    </model>
{''.join(markers)}
  </world>
</sdf>
"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ascii', action='store_true', help='print the maze')
    args = ap.parse_args()

    passages = make_maze(ROWS, COLS, SEED)
    segs = wall_segments(ROWS, COLS, passages)
    if args.ascii:
        print(ascii_maze(ROWS, COLS, passages))
    for mid, *_ in MARKERS:
        write_marker_model(mid)
    os.makedirs(os.path.join(PKG, 'worlds'), exist_ok=True)
    with open(os.path.join(PKG, 'worlds', 'maze.sdf'), 'w') as f:
        f.write(world_sdf(segs))
    write_map(segs)
    print(f'wrote worlds/maze.sdf ({len(segs)} wall segments), {len(MARKERS)} marker models '
          f'and maps/maze.yaml')


if __name__ == '__main__':
    main()
