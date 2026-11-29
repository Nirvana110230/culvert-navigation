"""Export extended-route trajectories, scan overlays, maps and regional diagnostics."""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import colors, font_manager
from matplotlib.lines import Line2D
import numpy as np
from scipy.spatial.transform import Rotation

from extended_evaluate import GROUPS, arguments, compare, read_json
from map_prior import sha256, write_cloud, write_json, xyz_memmap


PALETTE = {"gicp": "#b64423", "icp": "#198671", "initial": "#3663a0", "posterior": "#6e4784"}
REGION_COLORS = {"entrance": "#a65381", "main": "#138273", "other_straight": "#2d67a6",
                 "corner": "#dd7725", "unknown": "#666666"}


def configure():
    for family in ("Microsoft YaHei", "Noto Sans CJK SC", "SimHei", "DejaVu Sans"):
        if any(font.name == family for font in font_manager.fontManager.ttflist):
            plt.rcParams["font.family"] = family
            break
    plt.rcParams.update({"axes.unicode_minus": False, "font.size": 10.0, "figure.facecolor": "white",
                         "axes.spines.top": False, "axes.spines.right": False, "axes.titlelocation": "left"})


def map_image(ax, xyz, res, bounds=None):
    if bounds is None:
        bounds = [xyz[:, 0].min(), xyz[:, 0].max(), xyz[:, 1].min(), xyz[:, 1].max()]
    x0, x1, y0, y1 = bounds
    size = (int(np.ceil((x1 - x0)/res)), int(np.ceil((y1-y0)/res)))
    hist, _, _ = np.histogram2d(xyz[:, 0], xyz[:, 1], bins=size, range=[[x0,x1],[y0,y1]])
    density = np.minimum(np.log1p(hist), 3.5) / 3.5
    ax.imshow(density.T, origin="lower", extent=bounds, cmap=colors.LinearSegmentedColormap.from_list(
        "prior_geometry", ["#ffffff", "#a6b2b9", "#72838b"]), interpolation="nearest", aspect="equal")
    ax.set(xlim=(x0,x1), ylim=(y0,y1), xlabel="G3  ·  X (m)", ylabel="G3  ·  Y (m)")


def trajectories(args, rows, poses, backends):
    target = args.extended / "trajectories"
    target.mkdir(exist_ok=True)
    gicp = [r for r in rows if r["backend"] == "gicp"]
    ref = {r["stamp_ns"]: poses[(r["stamp_ns"], "gicp")][0] for r in gicp}
    initial = {r["stamp_ns"]: poses[(r["stamp_ns"], "gicp")][1] for r in gicp}
    lists = {"posterior_evaluation_only": ref, "common_initial": initial}
    for name in backends:
        for accepted, label in [(True, "accepted"), (False, "rejected_candidate")]:
            lists[f"{name}_{label}"] = {r["stamp_ns"]: poses[(r["stamp_ns"], name)][2] for r in rows
                                         if r["backend"] == name and r["accepted"] == accepted
                                         and poses[(r["stamp_ns"], name)][2] is not None}
    records = {}
    for name, values in lists.items():
        if not values:
            continue
        cloud = target / (name + ".pcd")
        info = write_cloud(cloud, np.asarray([p[:3, 3] for p in values.values()], dtype="<f4"))
        tum = target / (name + ".tum")
        records_tum = []
        for stamp, p in values.items():
            xyzq = np.r_[p[:3, 3], Rotation.from_matrix(p[:3, :3]).as_quat()]
            records_tum.append(f"{stamp//10**9}.{stamp%10**9:09d} " + " ".join(f"{v:.10f}" for v in xyzq))
        tum.write_bytes(("\n".join(records_tum) + "\n").encode("ascii"))
        records[name] = {"pcd": str(cloud.relative_to(args.extended).as_posix()), "pcd_sha256": info["sha256"],
                         "points": info["points"], "tum": str(tum.relative_to(args.extended).as_posix()), "tum_sha256": sha256(tum)}
    return records


def pick_cases(rows):
    group = [r for r in rows if r["backend"] == "gicp"]
    accepted = [r for r in group if r["accepted"]]
    short = [r for r in accepted if r["candidate_position_ref_m"] <= .30]
    bounded = [r for r in group if "excessive_correction" in r["failed_gates"] and r["candidate_position_ref_m"] < .3]
    chosen = [
        ("reduced_difference", "主干直廊的改正", max(short, key=lambda r: r["initial_position_ref_m"] - r["candidate_position_ref_m"])),
        ("weak_axis", "低可观方向的接受帧", min(accepted, key=lambda r: r["weak_ratio_se3"])),
        ("largest_accepted_difference", "接受帧最大后验分离", max(accepted, key=lambda r: r["candidate_position_ref_m"])),
        ("large_correction_rejected", "改正量门控的拒绝帧", max(bounded, key=lambda r: r["correction_m"]))]
    return chosen


def export_cases(args, rows, poses, prior, cases, backends):
    outputs, drawings = [], []
    for tag, title, example in cases:
        k, stamp = example["frame_id"], example["stamp_ns"]
        place = args.extended / "cases" / f"{k:04d}_{tag}"
        place.mkdir(parents=True, exist_ok=True)
        src_path = args.second / "front_static/keyframes/clouds" / f"{k}.pcd"
        raw = xyz_memmap(src_path)
        ref, init, _, _, g = poses[(stamp, "gicp")]
        if len(raw) != g["scan_points"]:
            raise ValueError(f"Historical scan identity mismatch: {k}")
        center = np.array(g["submap"]["cache_center_m"])
        radius = g["submap"]["effective_radius_m"]
        delta = prior - center
        target = prior[np.einsum("ij,ij->i", delta,delta) <= radius ** 2]
        candidates = {"common_initial": init, "posterior_evaluation_only": ref}
        source_rows = {}
        for name in backends:
            matrix = poses[(stamp, name)][2]
            r = next(r for r in rows if r["backend"] == name and r["stamp_ns"] == stamp)
            if matrix is not None:
                candidates[name] = matrix
            source_rows[name] = r
        clouds = {name: raw @ m[:3, :3].T + m[:3, 3] for name, m in candidates.items()}
        files = {}
        for name, points in {"prior_local_6cm": target, **clouds}.items():
            file = place / (name + ".pcd")
            info = write_cloud(file, np.asarray(points, dtype="<f4"))
            files[name] = {"file": str(file.relative_to(args.extended).as_posix()), "points": len(points),
                           "sha256": info["sha256"]}
        record = {"selection": tag, "display_title": title, "frame_id": k, "stamp_ns": stamp,
                  "raw_file": str(src_path), "raw_sha256": sha256(src_path), "raw_scan_points": len(raw),
                  "target_center_m": center.tolist(), "target_effective_radius_m": radius,
                  "target": "6 cm frozen prior in the actual cache sphere; runtime matches finer/coarser PCL layers derived from it",
                  "frame": "map_gravity of frozen third C", "units": "m",
                  "T_G3_I": {key: m.tolist() for key, m in candidates.items()},
                  "candidates": source_rows, "clouds": files}
        write_json(place / "record.json", record)
        outputs.append(record)
        drawings.append((title, k, ref, candidates, target, clouds, source_rows))
    return outputs, drawings


def route_figure(output, rows, prior, reference, backends, cases):
    fig, axes = plt.subplots(1, len(backends) + 1, figsize=(4.0 * (len(backends) + 1), 7.65), layout="constrained")
    bounds = [-7, 64, -44, 94]
    for ax in axes:
        map_image(ax, prior, 0.22, bounds)
        ax.plot(reference[:,0,3], reference[:,1,3], color="#393e45", lw=.58, alpha=.65, zorder=2)
    first = [r for r in rows if r["backend"] == "gicp"]
    for group, title in GROUPS.items():
        subset = [r for r in first if r["region_group"] == group]
        axes[0].scatter([r["reference_x_m"] for r in subset], [r["reference_y_m"] for r in subset],
                        s=12, c=REGION_COLORS[group], label=f"{title}（{len(subset)}）", zorder=3)
    axes[0].set_title("第二轮路线与路段归属")
    axes[0].legend(loc="upper right", fontsize=7.8, framealpha=.95)
    cmap = plt.get_cmap("plasma")
    norm = colors.Normalize(vmin=0, vmax=2.0, clip=True)
    for ax, name in zip(axes[1:], backends):
        samples = [r for r in rows if r["backend"] == name]
        for state in (True, False):
            selected = [r for r in samples if r["accepted"] == state]
            x = [r["reference_x_m"] for r in selected]
            y = [r["reference_y_m"] for r in selected]
            if state:
                ax.scatter(x, y, s=17, c=[r["candidate_position_ref_m"] for r in selected],
                           cmap=cmap, norm=norm, linewidths=.15, edgecolors="white", label="接受", zorder=4)
            else:
                ax.scatter(x, y, s=15, color="#12222f", marker="x", linewidths=.9, label="拒绝", zorder=3)
        ax.set_title(f"{name.upper()}  ·  接受 {sum(r['accepted'] for r in samples)}/{len(samples)}")
        ax.legend(loc="upper right", fontsize=8, framealpha=.95)
    colorbar = fig.colorbar(plt.cm.ScalarMappable(norm=norm, cmap=cmap), ax=list(axes[1:]), shrink=.65, pad=.01, extend="max")
    colorbar.set_label("接受候选至结构后验的三维距离（m）")
    fig.suptitle("扩展路线的 191 次独立匹配\n各标记均放在同戳结构后验位置，灰色为第三轮冻结图的 XY 投影", fontsize=13)
    fig.savefig(output, dpi=170)
    plt.close(fig)


def profile_figure(output, rows, backends):
    fig, axes = plt.subplots(len(backends), 1, sharex=True, figsize=(11.2, 2.85 * len(backends) + 1.15),
                             squeeze=False, layout="constrained")
    for ax, name in zip(axes[:, 0], backends):
        rr = [v for v in rows if v["backend"] == name]
        ax.plot([r["elapsed_s"]/60 for r in rr], [r["initial_position_ref_m"] for r in rr],
                color="#84929e", lw=1.3, label="共同初值")
        for accepted, marker, c in [(True, "o", PALETTE[name]), (False, "x", "#292e34")]:
            records = [r for r in rr if r["accepted"] == accepted and r["candidate_position_ref_m"] is not None]
            ax.scatter([r["elapsed_s"]/60 for r in records], [r["candidate_position_ref_m"] for r in records],
                       s=15 if accepted else 23, marker=marker, color=c, linewidths=0.9,
                       label="接受候选" if accepted else "拒绝候选，仅评价")
        ax.set(ylabel="位置分离量（m）", title=name.upper(), ylim=(-.1,None))
        ax.grid(axis="y", alpha=.2)
        ax.legend(ncols=3, fontsize=8, loc="upper left")
    axes[-1,0].set_xlabel("第二轮首关键帧以来的测量时间（min）")
    fig.suptitle("先验初值与点云匹配候选相对第二轮结构后验的位置差", fontsize=13)
    fig.savefig(output, dpi=165)
    plt.close(fig)


def case_figure(output, drawings):
    fig, axes = plt.subplots(2, 2, figsize=(11.8, 10.3), layout="constrained")
    legend = [Line2D([], [], marker=".", ls="", markersize=8, color=PALETTE[k], label=v)
              for k, v in [("initial","扫描按共同初值"),("gicp","扫描按 GICP 候选"),("posterior","后验 IMU 位置")]]
    for ax, (title, k, ref, poses, target, clouds, source_rows) in zip(axes.flat, drawings):
        center = ref[:2,3]; half=7.5
        box = [center[0]-half, center[0]+half, center[1]-half, center[1]+half]
        displayed = target[(target[:,2] > -.35) & (target[:,2] < 1.80)]
        map_image(ax, displayed, .07, box)
        for mode, color in [("common_initial","initial"),("gicp","gicp")]:
            s = clouds[mode]
            keep = (s[:,2] > -.35) & (s[:,2] < 1.80)
            ax.scatter(s[keep,0], s[keep,1], s=1.5, c=PALETTE[color], alpha=.58, linewidths=0)
            ax.plot(poses[mode][0,3], poses[mode][1,3], marker="+", c=PALETTE[color], ms=11, mew=1.5)
        ax.plot(*center, marker="*", c=PALETTE["posterior"], ms=10)
        g = source_rows["gicp"]
        ax.set_title(f"关键帧 {k}  ·  {title}\n初值 {g['initial_position_ref_m']:.2f} m，GICP 候选 {g['candidate_position_ref_m']:.2f} m",
                     fontsize=10.6)
    fig.suptitle("扫描与冻结图叠加  ·  图示 G3 高度 −0.35 至 1.80 m，PCD 保留整帧\n蓝、橙加号为各自的 IMU 位置，标题数值均相对同戳结构后验", fontsize=13)
    axes[0,0].legend(handles=legend, fontsize=7.7, loc="upper left", framealpha=.95)
    fig.savefig(output, dpi=170)
    plt.close(fig)


def main(args):
    configure()
    rows, runs, poses, metrics, reference = compare(args)
    names = [n for n in ("icp", "gicp") if n in runs]
    index = read_json(args.map_dir / "map_index.json")
    prior = xyz_memmap(args.map_dir / index["result"]["file"])
    examples = pick_cases(rows)
    paths = trajectories(args, rows, poses, names)
    cases, drawings = export_cases(args, rows, poses, prior, examples, names)
    write_json(args.evidence / "extended_gallery.json", {"trajectory_root": str(args.extended),
               "source": "archived native IMU geometry; samples and trajectories in third C frame",
               "trajectory_note": "Individual accepted and rejected poses; no interpolated observations or state machine",
               "trajectory_files": paths, "case_overlays": cases})
    route_figure(args.evidence / "extended_route.png", rows, prior, reference, names, examples)
    profile_figure(args.evidence / "extended_reference_difference.png", rows, names)
    case_figure(args.evidence / "extended_cases.png", drawings)
    print({"backends": names, "matched_frames_each": len(runs["gicp"]), "cases": [r[2]["frame_id"] for r in examples]})


if __name__ == "__main__":
    main(arguments().parse_args())
