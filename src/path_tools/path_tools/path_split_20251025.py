import os
import sqlite3

WORKSPACE = "/mnt/c/testpath_ws"
INPUT_DB = os.path.join(WORKSPACE, "data/paths/gps_path_20251119.db")
OUTPUT_DB = os.path.join(WORKSPACE, "data/paths/gps_path_20251119_split.db")

CUT_POINTS = [
    (1.6355323791503906, -25.814815521240234),   # A 끝
    (3.9376068115234375, -29.996002197265625),   # B 끝
    (16.771026611328125, -30.94853973388672),    # C 끝
    (19.836910247802734, -28.291629791259766),   # D 끝
    (20.16055679321289, -5.013411521911621),     # E 끝
    (16.20049476623535, -0.03058624267578125),   # F 끝
]

SEGMENT_NAMES = [
    "A", "B", "C", "D", "E", "F", "G"
]


def load_points(conn):
    cur = conn.cursor()
    cur.execute("SELECT id, x, y, yaw FROM path_points ORDER BY id ASC")
    rows = cur.fetchall()
    points = []
    for idx, x, y, yaw in rows:
        points.append(
            {
                "idx": int(idx),      # id를 idx로 사용
                "x": float(x),
                "y": float(y),
                "yaw": float(yaw),
                "speed": 0.0,         # speed는 지금 안 쓰지만 형식 맞춰서 0.0
            }
        )
    return points


def find_nearest_idx(points, tx, ty):
    best_idx = None
    best_dist = None
    for p in points:
        dx = p["x"] - tx
        dy = p["y"] - ty
        d = dx * dx + dy * dy
        if best_dist is None or d < best_dist:
            best_dist = d
            best_idx = p["idx"]
    return best_idx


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


def write_segment(conn, name, points, start_idx, end_idx):
    cur = conn.cursor()
    segment_points = [p for p in points if start_idx <= p["idx"] < end_idx]
    print(
        f"[path_split] segment {name}: src idx {start_idx}..{end_idx - 1}, count {len(segment_points)}"
    )
    for new_idx, p in enumerate(segment_points):
        cur.execute(
            "INSERT INTO Path (path_id, idx, x, y, yaw, speed) VALUES (?, ?, ?, ?, ?, ?)",
            (name, new_idx, p["x"], p["y"], p["yaw"], p["speed"]),
        )
    conn.commit()


def main():
    print("[path_split] input db:", INPUT_DB)
    if not os.path.exists(INPUT_DB):
        print("[path_split] ERROR: input DB not found")
        return

    in_conn = sqlite3.connect(INPUT_DB)
    points = load_points(in_conn)
    print(f"[path_split] [1/4] loaded {len(points)} points")

    min_idx = points[0]["idx"]
    max_idx = points[-1]["idx"]
    print(f"[path_split] idx range: {min_idx}..{max_idx}")

    cut_indices = [min_idx]
    for i, (cx, cy) in enumerate(CUT_POINTS):
        idx = find_nearest_idx(points, cx, cy)
        print(f"[path_split] [2/4] cut {i+1}: ({cx:.3f}, {cy:.3f}) -> nearest idx {idx}")
        cut_indices.append(idx)
    cut_indices.append(max_idx + 1)

    cut_indices = sorted(set(cut_indices))
    print(f"[path_split] cut indices: {cut_indices}")

    out_conn = create_output_db(OUTPUT_DB)
    print("[path_split] [3/4] output db:", OUTPUT_DB)

    if len(cut_indices) - 1 != len(SEGMENT_NAMES):
        print("[path_split] ERROR: segment name count mismatch")
        in_conn.close()
        out_conn.close()
        return

    for i in range(len(SEGMENT_NAMES)):
        start_idx = cut_indices[i]
        end_idx = cut_indices[i + 1]
        name = SEGMENT_NAMES[i]
        write_segment(out_conn, name, points, start_idx, end_idx)

    in_conn.close()
    out_conn.close()
    print("[path_split] [4/4] done")


if __name__ == "__main__":
    main()
