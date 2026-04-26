#!/usr/bin/env python3
"""
Filter and reorder waypoints CSV into a continuous path.

Usage:
    python filter_and_reorder_waypoints.py \
        --input input.csv \
        --filtered filtered.csv \
        --output ordered.csv \
        [--min-dist 1.0] [--start-index 0]

This script:
 1. Reads input CSV with columns x, y, z.
 2. Filters out adjacent waypoints closer than min_dist (m).
 3. Reorders the filtered waypoints using a nearest-neighbor heuristic to form a continuous path.
 4. Saves the ordered waypoints to the output CSV.
"""
import pandas as pd
import numpy as np
import math
import argparse

def filter_waypoints(df: pd.DataFrame, min_dist: float) -> pd.DataFrame:
    """
    Remove adjacent points closer than min_dist.
    """
    filtered = []
    last_x = last_y = None
    for _, row in df.iterrows():
        x, y, z = row['x'], row['y'], row['z']
        if last_x is None:
            filtered.append((x, y, z))
            last_x, last_y = x, y
        else:
            if math.hypot(x - last_x, y - last_y) >= min_dist:
                filtered.append((x, y, z))
                last_x, last_y = x, y
    return pd.DataFrame(filtered, columns=['x', 'y', 'z'])

def reorder_waypoints(df: pd.DataFrame, start_index: int = 0) -> pd.DataFrame:
    """
    Reorder waypoints using nearest-neighbor starting from start_index.
    """
    coords = df[['x', 'y', 'z']].values
    n = len(coords)
    visited = np.zeros(n, dtype=bool)
    order = []
    idx = start_index if 0 <= start_index < n else 0
    for _ in range(n):
        order.append(idx)
        visited[idx] = True
        # compute distances to unvisited
        dists = np.linalg.norm(coords - coords[idx], axis=1)
        dists[visited] = np.inf
        idx = int(np.argmin(dists))
    return df.iloc[order].reset_index(drop=True)

def main():
    parser = argparse.ArgumentParser(
        description="Filter and reorder waypoints into a continuous path"
    )
    parser.add_argument('--input',    required=True, help='Input CSV with x,y,z columns')
    parser.add_argument('--filtered', required=True, help='Interim filtered CSV file path')
    parser.add_argument('--output',   required=True, help='Output ordered CSV file path')
    parser.add_argument('--min-dist', type=float, default=3.0,
                        help='Minimum distance threshold for filtering (default: 1.0 m)')
    parser.add_argument('--start-index', type=int, default=0,
                        help='Starting waypoint index for ordering (default: 0)')
    args = parser.parse_args()

    # 1) Load and filter
    df = pd.read_csv(args.input)
    df_filtered = filter_waypoints(df, args.min_dist)
    df_filtered.to_csv(args.filtered, index=False)
    print(f"Filtered: {len(df)} -> {len(df_filtered)} points (min_dist={args.min_dist})")

    # 2) Reorder and save
    df_ordered = reorder_waypoints(df_filtered, args.start_index)
    df_ordered.to_csv(args.output, index=False)
    print(f"Reordered and saved {len(df_ordered)} points to '{args.output}' starting at index {args.start_index}")

if __name__ == '__main__':
    main()

