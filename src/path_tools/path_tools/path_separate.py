import os
import sqlite3
import math


WORKSPACE_ROOT = "/mnt/c/pathsh_ws"

INPUT_DB = os.path.join(WORKSPACE_ROOT, "data", "paths", "gps_path_20251030.db")
OUTPUT_DB = os.path.join(WORKSPACE_ROOT, "data", "paths", "gps_path_20251030_split.db")


NODES = [
    (0.0, 0.0),
]


def load_points(conn):
    cur = conn.cursor()
    cur.execute(
        "SELECT idx, x, y, yaw, speed FROM path_points ORDER BY idx ASC"
    )
    rows = cur.fetchall()
    points = []
    for idx, x, y, yaw, speed in rows:
        points.append(
            {
                "idx": int(idx),
                "x": float(x),
                "y": float(y),
                "yaw": float(yaw),
                "speed": float(speed),
            }
        )
    return points


def find_nearest_idx(points, target_x, target_y):
    best_idx = None
    best_dist = None
    for p in points:
        dx = p["x"] - target_x
        dy = p["y"] - target_y
        d = dx * dx + dy * dy
        if best_dist is None or d < best_dist:
            best_dist = d
            best_idx = p["idx"]
    return best_idx


def build_cut_indices(points, nodes):
    cuts = [0]
    for i, (nx, ny) in enumerate(nodes):
        idx = find_nearest_idx(points, nx, ny)
        print(f"[path_separate] node {i} ({nx:.3f}, {ny:.3f}) -> idx {idx}")
        cuts.append(idx)
    last_idx = points[-1]["idx"]
    cuts.append(last_idx + 1)
    cuts = sorted(set(cuts))
    return cuts


def create_output_db(path):
    if os.path.exists(path):
        os.remove(path)
    conn = sqlite3.connect(path)
    cur = conn.cursor()
    cur.execute(
        "CREATE TABLE Path ("
        "path_id TEXT,"
        "idx INTEGER,"
        "x REAL,"
        "y REAL,"
        "yaw REAL,"
        "speed REAL)"
    )
    conn.commit()
    return conn


def write_segment(out_conn, points, start_idx, end_idx, segment_name):
    cur = out_conn.cursor()
    segment_points = [p for p in points if start_idx <= p["idx"] < end_idx]
    print(
        f"[path_separate] segment {segment_name}: src idx {start_idx}..{end_idx - 1}, count {len(segment_points)}"
    )
    for new_idx, p in enumerate(segment_points):
        cur.execute(
            "INSERT INTO Path (path_id, idx, x, y, yaw, speed) VALUES (?, ?, ?, ?, ?, ?)",
            (
                segment_name,
                new_idx,
                p["x"],
                p["y"],
                p["yaw"],
                p["speed"],
            ),
        )
    out_conn.commit()


def main():
    print("[path_separate] input db:", INPUT_DB)
    if not os.path.exists(INPUT_DB):
        print("[path_separate] ERROR: input DB not found")
        return

    in_conn = sqlite3.connect(INPUT_DB)
    points = load_points(in_conn)
    print(f"[path_separate] loaded {len(points)} points from path_points")

    cuts = build_cut_indices(points, NODES)
    print("[path_separate] cut indices:", cuts)

    out_conn = create_output_db(OUTPUT_DB)
    print("[path_separate] output db:", OUTPUT_DB)

    for i in range(len(cuts) - 1):
        start_idx = cuts[i]
        end_idx = cuts[i + 1]
        segment_name = f"A{i + 1}A{i + 2}"
        write_segment(out_conn, points, start_idx, end_idx, segment_name)

    in_conn.close()
    out_conn.close()
    print("[path_separate] done")


if __name__ == "__main__":
    main()
