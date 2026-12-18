"""Create an offline Explorer test fixture from the archived 87003 episode directory."""
import argparse
import gzip
import hashlib
import json
import struct
from pathlib import Path


def load(path):
    return json.loads(path.read_bytes())


def require(ok, context):
    if not ok:
        raise ValueError(context)


def prepare(episode, out):
    out.mkdir(parents=True, exist_ok=True)
    path = episode / "metrics/full_map_artifacts/terminal_failure_last_valid.json"
    meta = load(path)
    data = gzip.decompress(path.with_suffix(".int8.gz").read_bytes())
    require(hashlib.sha256(data).hexdigest() == meta["data_sha256"], path)
    require(meta["run_id"].endswith("_87003") and meta["frame_id"] == "map"
            and meta["origin_orientation_xyzw"] == [0, 0, 0, 1], path)
    (out / "occupancy").write_bytes(data)
    grids = {}
    for path in (episode / "raw_costmap_pairs").glob("*.json"):
        event = load(path)
        payload = (path.parent / Path(event["pair_evidence_path"]).name).read_bytes()
        for role in ("frozen", "current"):
            require(payload.startswith(b"TAG_CH2_RAW_COST_V1"), path)
            w, h, _, _, version, _, res, x, y, yaw, n = struct.unpack_from(
                "<QQqqQQddddQ", payload, 19)
            require(n == w * h and hashlib.sha256(payload[:107+n]).hexdigest()
                    == event[role + "_cost_sha256"], path)
            if 35 <= version <= 40:
                require([w, h, res, x, y, yaw] == [
                    meta["width"], meta["height"], meta["resolution_m"],
                    *meta["origin_position_xyz"][:2], 0], path)
                grid = payload[107:107+n]
                require(len(grid) == len(data) and grids.setdefault(version, grid) == grid, path)
            payload = payload[107+n:]
        require(not payload, path)
    with (out / "cases").open("w") as cases:
        for i in range(5, 11):
            decision = load(episode / f"decision_{i}.json")
            pool = decision["candidate_pool_pre_truncation"]
            version = pool["cost_content_version"]
            require(version == i + 30 and decision["decision_id"] == i
                    and len(pool["valid_candidates"]) == 7, i)
            raw = grids[version]
            # Nav2 raw to published signed occupancy costs (255 encodes -1).
            def convert(v):
                return v if v in (0, 255) else 100 if v == 254 else 99 if v == 253 else 1+(v-1)*97//251
            (out / str(i)).write_bytes(bytes(map(convert, raw)))
            robot = pool["robot_position"]
            print(i, meta["width"], meta["height"], meta["resolution_m"],
                  *meta["origin_position_xyz"][:2], robot["x"], robot["y"], file=cases)
            for a in sorted(pool["valid_candidates"], key=lambda a: a["source_index"]):
                print(a["source_index"], a["frontier_size"], a["centroid"]["x"], a["centroid"]["y"],
                      a["goal_point"]["x"], a["goal_point"]["y"], file=cases)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    prepare(args.episode, args.out)
