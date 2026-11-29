"""Build the frozen R3 map from the third corridor run's structure-stage output."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


SOURCE = "/data/robot/maps/fast_livo2/runs/corridor03_20261128T072245Z_tzunG9/full_z_5R7iGB/structure"
TARGET = "/data/robot/navigation_dev/r3_20261129/map"
LEAF_M = 0.06
HASHES = {
    "map_after.pcd": "c77cc28f0065104dfc0545b192ac544dcad2d4234c2e235633815704a676234e",
    "trajectory_after.tum": "51e37f2e04c92d4fdeef92fc719ee52a653dd716445272f36d6bff16a6124dac",
    "map_to_odom.json": "99e37f2711f3c84075afc314038d22f3eba91c3f2bb98875a64246b13355d476",
}
SITES = ((0, "start_room"), (155, "room_corridor_junction"),
         (240, "straight_corridor"), (333, "north_turn"))


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as file:
        for chunk in iter(lambda: file.read(4 * 1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    partial = path.with_suffix(".partial")
    partial.write_bytes((json.dumps(value, ensure_ascii=False, indent=2,
                                    allow_nan=False) + "\n").encode("utf-8"))
    partial.replace(path)


def xyz_memmap(path):
    """Read CloudCompare/PCL binary little-endian float32 XYZ or XYZI PCD."""
    header = {}
    with path.open("rb") as file:
        for raw in file:
            line = raw.decode("ascii").strip()
            if not line or line.startswith("#"):
                continue
            key, *values = line.split()
            if key in header:
                raise ValueError(f"Duplicate PCD header {key}")
            header[key] = values
            if key == "DATA":
                break
        offset = file.tell()
    fields = header["FIELDS"]
    if (fields not in (["x", "y", "z"], ["x", "y", "z", "intensity"])
            or header["TYPE"] != ["F"] * len(fields) or header["SIZE"] != ["4"] * len(fields)
            or header["COUNT"] != ["1"] * len(fields) or header["DATA"] != ["binary"]):
        raise ValueError(f"Unsupported PCD layout in {path}")
    count = int(header["POINTS"][0])
    if (count <= 0 or int(header["WIDTH"][0]) * int(header["HEIGHT"][0]) != count
            or offset + count * len(fields) * 4 != path.stat().st_size):
        raise ValueError(f"PCD size mismatch in {path}")
    return np.memmap(path, dtype="<f4", mode="r", offset=offset, shape=(count, len(fields)))[:, :3]


def voxels(xyz, leaf):
    """One centroid per nonempty world-aligned cell. Sort in x, y, z order."""
    if not np.isfinite(xyz).all():
        raise ValueError("The source contains non-finite geometry")
    bounds = np.stack((xyz.min(axis=0), xyz.max(axis=0))).astype(np.float64)
    # Work axis by axis to avoid a dense map or three N-by-3 copies.
    lo, hi = np.floor(bounds / leaf).astype(np.int64)
    dimensions = [int(v) for v in (hi - lo + 1)]
    if dimensions[0] * dimensions[1] * dimensions[2] > np.iinfo(np.int64).max:
        raise OverflowError("Voxel index exceeds int64")
    key = np.zeros(len(xyz), dtype=np.int64)
    for axis in range(3):
        key *= dimensions[axis]
        key += np.floor(xyz[:, axis].astype(np.float64) / leaf).astype(np.int64) - lo[axis]
    _, inverse, counts = np.unique(key, return_inverse=True, return_counts=True)
    inverse = inverse.reshape(-1)
    result = np.empty((len(counts), 3), dtype="<f4")
    for axis in range(3):
        result[:, axis] = np.bincount(inverse, weights=xyz[:, axis], minlength=len(counts)) / counts
    return result


def describe(xyz):
    return {"points": len(xyz), "aabb_min_m": xyz.min(axis=0).tolist(),
            "aabb_max_m": xyz.max(axis=0).tolist()}


def write_cloud(path, xyz):
    path.parent.mkdir(parents=True, exist_ok=True)
    n = len(xyz)
    if not n:
        raise ValueError(f"Empty output cloud {path}")
    header = ("VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
              f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n")
    partial = path.with_suffix(".partial")
    with partial.open("wb") as file:
        file.write(header.encode("ascii"))
        np.asarray(xyz, dtype="<f4", order="C").tofile(file)
    partial.replace(path)
    return {**describe(xyz), "bytes": path.stat().st_size, "sha256": sha256(path)}


def build(source, output):
    filenames = {name: source / name for name in HASHES}
    for name, path in filenames.items():
        if sha256(path) != HASHES[name]:
            raise ValueError(f"Frozen C-stage source hash mismatch: {name}")
    frames = json.loads(filenames["map_to_odom.json"].read_text(encoding="utf-8"))
    if (frames["parent"], frames["child"]) != ("map_gravity", "camera_init"):
        raise ValueError("Unexpected structure-stage frame names")
    path = filenames["map_after.pcd"]
    original = xyz_memmap(path)
    xyz = voxels(original, LEAF_M)
    prior_name = "prior_xyz_006m.pcd"
    prior = {"file": prior_name, **write_cloud(output / prior_name, xyz)}
    trajectory = np.loadtxt(filenames["trajectory_after.tum"])
    with filenames["trajectory_after.tum"].open(encoding="ascii") as file:
        first_stamp = file.readline().split()[0]
    samples = []
    radius = 12.0
    for index, name in SITES:
        center = trajectory[index, 1:4]
        displacement = xyz - center
        selected = np.einsum("ij,ij->i", displacement, displacement) <= radius ** 2
        file = f"samples/{name}.pcd"
        samples.append({"id": name, "file": file, "center_m": center.tolist(),
                        "radius_m": radius, "C_trajectory_row_zero_based": index,
                        **write_cloud(output / file, xyz[selected])})
    gravity = "map_gravity, +Z up, frozen run-initial gravity already applied to PCD and C trajectory"
    origin = "G of third corridor structure stage, camera_init origin, no surveyed global datum"
    load = {"op": "load", "id": "corridor03_structure_C", "version": "R3-20261129-v1",
            "frame": "map_gravity", "units": "m", "gravity": gravity, "origin": origin,
            "path": f"{TARGET}/{prior_name}", "sha256": prior["sha256"]}
    manifest = {key: value for key, value in load.items() if key != "op"}
    manifest["path"] = prior_name
    write_json(output / "manifest.json", manifest)
    index = {"schema": "culvert_navigation.prior.v1", "source_root": SOURCE,
             "source_sha256": HASHES, "source_geometry": describe(original),
             "source_geometry_bytes": path.stat().st_size, "result": prior,
             "preprocess": {"frame": "map_gravity", "units": "m", "transform": "identity",
                            "voxel_m": LEAF_M, "index": "floor(xyz/leaf), fixed zero origin",
                            "representative": "float64 arithmetic centroid, emitted as little-endian float32",
                            "selection": "all input XYZ, all occupied cells, no spatial crop",
                            "ordered_by": "voxel x then y then z"},
             "worker_load": load, "inspection_samples": samples,
             "worker_local_map": {
                 "source": "culvert_registration/src/cloud.cpp and session.cpp",
                 "fine_voxel_m": 0.10, "coarse_voxel_m": 0.25,
                 "method": "separate global kd-trees, radius lookup around a quantized 3D center",
                 "query_grid_m": "min(1, radius/4)",
                 "effective_radius_m": "radius + sqrt(3)*grid/2",
                 "cache_capacity_entries": 2, "max_points_per_layer": 150000,
                 "runtime_uses_inspection_samples": False},
             "C_trajectory_first_pose": {
                 "stamp_s_text": first_stamp,
                 "xyz_m_qxyzw": trajectory[0, 1:].tolist()}}
    write_json(output / "map_index.json", index)
    return index


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--structure", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    result = build(args.structure, args.out)
    print(json.dumps(result["result"]))
