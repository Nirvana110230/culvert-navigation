"""核对完整地图图层、三条独立轨迹、时间积分与本次原始回放结果。"""
import argparse
from pathlib import Path

import numpy as np

from route_data import MAP, matrices, pcd_xyz, read, read_csv, write_json


def packed(path):
    with path.open("rb") as f:
        header={}
        for _ in range(32):
            parts=f.readline().split()
            header[parts[0]]=parts[1:]
            if parts[0]==b"DATA":
                break
        assert header[b"DATA"]==[b"binary"] and header[b"FIELDS"]==[b"x",b"y",b"z",b"rgb"]
        offset=f.tell()
    count=int(header[b"POINTS"][0])
    assert path.stat().st_size==offset+count*16
    return np.memmap(path,mode="r",dtype=[("xyz","<f4",(3,)),("rgb","<u4")],offset=offset,shape=(count,))


def verify(run,out,viewer):
    m=read(out/"metrics.json")
    overlay=packed(viewer/"00_full_map_and_tracks.pcd")
    prior=pcd_xyz(MAP)
    assert np.array_equal(overlay[:len(prior)]["xyz"],prior)
    assert np.all(overlay[:len(prior)]["rgb"]==0x9ca3a8)
    k=len(prior)
    layers={}
    for name,rgb in [("01_entry_only",0x00abbf),("03_structural_reference",0x9b3dca),("02_gicp_trusted",0xf23c39)]:
        cloud=packed(viewer/(name+".pcd"))
        t,pose=matrices(viewer/(name+".tum"))
        assert len(t)==len(cloud) and np.all(cloud["rgb"]==rgb)
        assert np.allclose(cloud["xyz"],pose[:,:3,3],atol=4e-6,rtol=0)
        assert np.array_equal(overlay[k:k+len(t)],cloud)
        k+=len(t)
        layers[name]=len(cloud)
    assert k==len(overlay) and layers["02_gicp_trusted"]==m["valid_updates"]
    regions=read_csv(out/"regions.csv")
    assert abs(sum(float(r["total_s"]) for r in regions)-m["imu_span_s"])<1e-4
    assert abs(sum(float(r["valid_s"]) for r in regions)-m["coverage"]["valid_s"])<1e-4
    c=m["exceedances"]
    for a,b in zip(("0.3","0.5","1.0"),("0.5","1.0","2.0")):
        assert c[a]["samples"]>=c[b]["samples"] and c[a]["duration_s"]>=c[b]["duration_s"]-1e-7
    assert c["0.3"]["duration_s"]<=m["threshold_supported_s"]+1e-7
    full_odom=read_csv(out/"full_odom_threshold_intervals.csv")
    for level,summary in m["full_odom_exceedances"].items():
        seconds=sum(float(row["duration_s"]) for row in full_odom if float(row["threshold_m"])==float(level))
        assert abs(seconds-summary["duration_s"])<1e-6
        assert 0<=seconds<=m["full_odom_threshold_supported_s"]+1e-7
    assert len(read_csv(out/"historical_191.csv"))==191
    probes={r["stamp_ns"]:r for r in read(out/"scan_cases.json") if "postrun_worker" in r}
    if probes:
        original=read(run/"forensic_probes.json")["results"]
        assert set(probes)=={r["stamp_ns"] for r in original}
        for result in original:
            case=probes[result["stamp_ns"]]
            reply=result["reply"]
            assert not case["trusted"] and case["state"]=="LOST"
            assert case["postrun_worker"]["accepted"]==reply["accepted"]
            assert case["postrun_worker"]["reason"]==reply["reason"]
            assert case["xyz_sha256"]==result["xyz_sha256"]
            assert np.allclose(case["poses"]["postrun_candidate"],reply["T_target_source"],atol=1e-8,rtol=0)
    fr=read(run/"frontend_summary.json")
    assert all(fr["validation"].values()) and fr["raw_mapper_input_counts"]=={
        "/livox/imu":366943,"/livox/lidar":18355,"/hik_camera/image_timeshare":18288}
    write_json(out/"verification.json",dict(run=run.name,full_prior_points_identical=len(prior),
               overlay_points=len(overlay),colored_tracks=layers,original_sensor_delivery=fr["raw_mapper_input_counts"],
               accepted_compositions=m["feedback"],regional_and_total_time_integrals_agree=True,
               historical_rows=191,thresholds_nested=True,full_odom_threshold_integration=True,
               postrun_decisions_checked=len(probes)))
    print(len(overlay),layers)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("run","out","viewer"):
        p.add_argument(name,type=Path)
    a=p.parse_args()
    verify(a.run,a.out,a.viewer)
