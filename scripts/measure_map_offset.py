#!/usr/bin/env python3
"""
Measure the exact offset between the Map Frame and Gazebo World Frame.
"""
import yaml
import numpy as np

def main():
    with open('/home/agv/agv_ws/src/agv_navigation/maps/warehouse_map.yaml', 'r') as f:
        map_meta = yaml.safe_load(f)

    res = map_meta['resolution']
    ox, oy, _ = map_meta['origin']

    # Load PGM
    with open('/home/agv/agv_ws/src/agv_navigation/maps/warehouse_map.pgm', 'rb') as f:
        # P5 header parser
        header = b""
        while len(header.split()) < 4:
            line = f.readline()
            if not line.startswith(b'#'):
                header += line
        parts = header.split()
        width = int(parts[1])
        height = int(parts[2])
        maxval = int(parts[3])
        data = np.frombuffer(f.read(), dtype=np.uint8).reshape((height, width))

    # In ROS occupancy grids:
    # row 0 is top of image, but in ROS coordinates, y increases upward (row 0 is max Y, row height-1 is min Y)
    # Occupied pixels in PGM: black (0) is occupied
    occupied = np.argwhere(data == 0)

    # In map coordinates:
    # row r, col c:
    # y = oy + (height - 1 - r) * res
    # x = ox + c * res

    ys = oy + (height - 1 - occupied[:, 0]) * res
    xs = ox + occupied[:, 1] * res

    print(f"Total Occupied Pixels: {len(occupied)}")
    print(f"X bounds in Map: [{xs.min():.3f}, {xs.max():.3f}] m -> Width = {xs.max() - xs.min():.3f} m")
    print(f"Y bounds in Map: [{ys.min():.3f}, {ys.max():.3f}] m -> Height = {ys.max() - ys.min():.3f} m")

    center_x = (xs.min() + xs.max()) / 2.0
    center_y = (ys.min() + ys.max()) / 2.0
    print(f"Calculated Map Center: X={center_x:.4f} m, Y={center_y:.4f} m")
    print(f"Offset from World Origin (0,0): Delta X = {center_x:.4f} m, Delta Y = {center_y:.4f} m")

    # Outer wall positions:
    # Filter points near perimeter (|x| > 8.0, |y| > 8.0)
    west_wall = xs[xs < -9.0].mean() if np.any(xs < -9.0) else -10.0
    east_wall = xs[xs > 9.0].mean() if np.any(xs > 9.0) else 10.0
    south_wall = ys[ys < -9.0].mean() if np.any(ys < -9.0) else -10.0
    north_wall = ys[ys > 9.0].mean() if np.any(ys > 9.0) else 10.0

    print(f"Perimeter Walls in Map: West={west_wall:.3f}m, East={east_wall:.3f}m, South={south_wall:.3f}m, North={north_wall:.3f}m")
    mid_x = (west_wall + east_wall) / 2.0
    mid_y = (south_wall + north_wall) / 2.0
    print(f"Perimeter Wall Midpoint: X={mid_x:.4f} m, Y={mid_y:.4f} m")

if __name__ == '__main__':
    main()
