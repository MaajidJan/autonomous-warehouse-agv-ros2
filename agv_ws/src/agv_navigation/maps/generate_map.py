#!/usr/bin/env python3
"""
Pure Python 2D Occupancy Grid Map Generator (No external dependencies).
Generates standard P5 binary PGM + YAML map for warehouse.world
"""
import os

resolution = 0.05
width_m = 24.0
height_m = 24.0
origin_x = -12.0
origin_y = -12.0

cols = int(width_m / resolution)  # 480
rows = int(height_m / resolution) # 480

# 254 = free (white), 0 = occupied (black), 205 = unknown (gray)
grid = [[254 for _ in range(cols)] for _ in range(rows)]

def world_to_map(wx, wy):
    col = int((wx - origin_x) / resolution)
    row = int((origin_y + height_m - wy) / resolution)
    return col, row

def draw_box(wx, wy, sx, sy):
    c1, r1 = world_to_map(wx - sx/2.0, wy + sy/2.0)
    c2, r2 = world_to_map(wx + sx/2.0, wy - sy/2.0)
    cs, ce = max(0, min(c1, c2)), min(cols - 1, max(c1, c2))
    rs, re = max(0, min(r1, r2)), min(rows - 1, max(r1, r2))
    for r in range(rs, re + 1):
        for c in range(cs, ce + 1):
            grid[r][c] = 0

# Outer Walls
draw_box(0.0, 10.0, 20.4, 0.4)
draw_box(0.0, -10.0, 20.4, 0.4)
draw_box(10.0, 0.0, 0.4, 20.0)
draw_box(-10.0, 0.0, 0.4, 20.0)

# Outside void area
_, r_n = world_to_map(0, 10.2)
for r in range(0, max(0, r_n)):
    for c in range(cols): grid[r][c] = 205

_, r_s = world_to_map(0, -10.2)
for r in range(min(rows-1, r_s), rows):
    for c in range(cols): grid[r][c] = 205

c_w, _ = world_to_map(-10.2, 0)
for r in range(rows):
    for c in range(0, max(0, c_w)): grid[r][c] = 205

c_e, _ = world_to_map(10.2, 0)
for r in range(rows):
    for c in range(min(cols-1, c_e), cols): grid[r][c] = 205

# Storage Racks
draw_box(-5.0, 3.5, 6.0, 1.2)
draw_box(3.0, 3.5, 6.0, 1.2)
draw_box(-5.0, -3.5, 6.0, 1.2)
draw_box(3.0, -3.5, 6.0, 1.2)

# Central Column
draw_box(-1.0, 0.0, 0.5, 0.5)

# Docking Cart & Pallet Stacks
draw_box(6.0, 0.0, 0.8, 1.0)
draw_box(-8.0, 7.5, 1.2, 0.8)

out_dir = os.path.dirname(os.path.abspath(__file__))
pgm_path = os.path.join(out_dir, "warehouse_map.pgm")
yaml_path = os.path.join(out_dir, "warehouse_map.yaml")

# Write PGM binary file
with open(pgm_path, "wb") as f:
    header = f"P5\n{cols} {rows}\n255\n".encode('ascii')
    f.write(header)
    flat_data = bytearray([grid[r][c] for r in range(rows) for c in range(cols)])
    f.write(flat_data)

# Write YAML metadata
yaml_content = f"""image: warehouse_map.pgm
resolution: {resolution}
origin: [{origin_x}, {origin_y}, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
mode: trinary
"""

with open(yaml_path, "w") as f:
    f.write(yaml_content)

print(f"Successfully generated {pgm_path} and {yaml_path}")
