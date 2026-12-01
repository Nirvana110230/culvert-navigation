"""导出可打印的全程轨迹、分轴差异、状态、质量和性能曲线。"""
import argparse
from itertools import groupby
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from route_data import (MAP, STATE_ORDER, NS, GEOMETRY_SCRIPT, THIRD_TRAJECTORY, definitions, matrices,
                        delta, interpolate, pcd_xyz, poses_and_reference, read, read_csv)
from extended_figures import configure, map_image

COLORS=dict(odom="#008598",gicp="#d53a32",ref="#8436ae")


def values(rows,key):
    return np.array([float(r[key]) if r.get(key) not in (None,"") else np.nan for r in rows])


def gaps(ax,states):
    for valid,intervals in groupby(states,key=lambda row: row["valid"]):
        if valid=="True":
            continue
        consecutive=list(intervals)
        start,end=float(consecutive[0]["start_s"]),float(consecutive[-1]["end_s"])
        if end-start>=2.:
            ax.axvspan(start,end,color="#c6c8ca",alpha=.35,lw=0,zorder=0)


def route_fig(out,raw,reference,online,blocks,points,last_s):
    fig,axes=plt.subplots(1,2,figsize=(13.5,7.0),layout="constrained")
    bounds=[points[:,0].min(),points[:,0].max(),points[:,1].min(),points[:,1].max()]
    for ax in axes:
        map_image(ax,points,.11,bounds)
        ax.plot(*reference[:,:2].T,color=COLORS["ref"],ls="--",lw=1.35,label="第二轮结构后验")
    axes[0].plot(*raw[:,:2].T,color=COLORS["odom"],lw=.8,label="入口对齐的 FAST-LIVO2")
    for idx,b in enumerate(np.unique(blocks)):
        p=online[blocks==b]
        axes[1].plot(*p[:,:2].T,color=COLORS["gicp"],lw=1.,marker=".",ms=1.7,label="GICP 可信位姿" if idx==0 else None)
    axes[1].scatter(*online[-1,:2],marker="X",s=62,color="#b2231c",edgecolor="white",lw=.6,zorder=6,
                    label=f"最后可信更新 {last_s:.1f} s")
    for ax in axes:
        ax.scatter(*raw[0,:2],s=28,c="#192d42",marker="*",label="入口")
        ax.legend(loc="best",fontsize=8,framealpha=.93)
    _,third=matrices(THIRD_TRAJECTORY)
    _,segments,corners=definitions(third,GEOMETRY_SCRIPT)
    for key,offset in [("main",(12,3)),("upper",(8,8)),("lower_mid",(22,-10)),("lower_n",(20,10))]:
        name,paths,_=segments[key]
        axes[1].annotate(name,np.mean(paths[0],axis=0),xytext=offset,textcoords="offset points",fontsize=8,
                         bbox=dict(boxstyle="round,pad=.15",fc="white",ec="none",alpha=.85),
                         arrowprops=dict(arrowstyle="-",lw=.65,color="#58656d"))
    axes[0].set_title("单独使用局部里程计  ·  仅在入口对齐")
    axes[1].set_title("连续地图定位  ·  全局无效区间留空")
    fig.savefig(out/"01_route.png",dpi=175)
    plt.close(fig)


def figures(run,out):
    configure()
    metric=read(out/"metrics.json")
    states=read_csv(out/"states.csv")
    v=read_csv(out/"trusted_comparison.csv")
    matches=read_csv(out/"all_matches.csv")
    n,local,raw,rns,ref,_=poses_and_reference(run)
    import json
    with (run/"localization.jsonl").open(encoding="utf8") as f:
        trusted=[r for l in f if (r:=json.loads(l))["kind"]=="match" and r["accepted"]]
    by_stamp={r["stamp_ns"]:np.asarray(r["T_map_source"])[:3,3] for r in trusted}
    online=np.array([by_stamp[int(r["stamp_ns"])] for r in v])
    bt=values(v,"block").astype(int)
    route_fig(out,raw[:,:3,3],ref[:,:3,3],online,bt,pcd_xyz(MAP),metric["last_trusted_scan_s"])
    origin=metric["origin_ns"]
    tl=(n-origin)/NS
    ref_local,ok=interpolate(rns,ref,n)
    d,raw_dis,raw_yaw,_=delta(raw,ref_local)
    raw_dis[~ok]=np.nan
    t=values(v,"seconds")
    all_local=read_csv(out/"all_odom_comparison.csv")
    raw_time=values(all_local,"seconds")
    fig,ax=plt.subplots(5,1,sharex=True,figsize=(13,10.6),layout="constrained")
    ax[0].plot(tl,raw_dis,color=COLORS["odom"],lw=.8,label="入口对齐里程计")
    ax[0].scatter(t,values(v,"gicp_m"),s=4,c=COLORS["gicp"],label="可信 GICP",linewidths=0)
    for i,(key,rkey,title) in enumerate([("along_m","odom_along_m","纵向差（m）"),
                                ("lateral_m","odom_lateral_m","横向差（m）"),("dz_m","odom_z_m","高程差（m）"),
                                ("yaw_deg","odom_yaw_deg","航向差（°）")],1):
        ax[i].scatter(raw_time,values(all_local,rkey),color=COLORS["odom"],s=2,alpha=.55,linewidths=0)
        ax[i].scatter(t,values(v,key),color=COLORS["gicp"],s=4,linewidths=0)
        ax[i].axhline(0,color="#666",lw=.5)
        ax[i].set_ylabel(title)
    ax[0].set_ylabel("三维位置差（m）")
    ax[0].legend(loc="upper left",ncol=2)
    ax[0].set_title("与第二轮结构后验的差异  ·  纵横向仅在可辨认的直廊中计算")
    for a in ax:
        gaps(a,states)
        a.grid(axis="y",lw=.35,alpha=.5)
    ax[-1].set(xlim=(0,metric["last_source_s"]+2),xlabel="距首个源扫描的测量时间（s）  ·  灰底为全局无效至少 2 s")
    fig.savefig(out/"02_differences.png",dpi=160)
    plt.close(fig)
    fig,ax=plt.subplots(5,1,sharex=True,figsize=(13,10),layout="constrained")
    s=[float(r["start_s"]) for r in states]+[float(states[-1]["end_s"])]
    y=[STATE_ORDER.index(r["state"]) for r in states]
    ax[0].step(s,[*y,y[-1]],where="post",color="#463f78",lw=1.1)
    ax[0].set_yticks(range(6),["未初始化","初始化","跟踪","降级","失锁","恢复"],fontsize=8)
    ax[0].set_title("板端实际发布状态及配准判决  ·  每个点对应一个完成的请求组")
    tx=values(matches,"seconds")
    good=np.array([r["accepted"]=="True" for r in matches])
    for a,key,label in zip(ax[1:],("inlier","rmse_m","innovation_m","end_to_end_ms"),
                           ("内点比例","内点 RMS（m）","预测修正（m）","端到端（ms）")):
        yy=values(matches,key)
        for mask,clr,name in [(good,"#147c7d","正式接受"),(~good,"#d66b36","未发布可信位姿")]:
            a.scatter(tx[mask],yy[mask],s=5,c=clr,alpha=.75,linewidths=0,label=name)
        a.set_ylabel(label)
        gaps(a,states)
    ax[1].legend(loc="lower left",ncol=2,fontsize=8)
    ax[-1].axhline(500,ls="--",lw=.8,color="#8b5151")
    ax[-1].set(xlim=(0,metric["last_source_s"]+2),xlabel="距首个源扫描的测量时间（s）")
    fig.savefig(out/"03_state_and_quality.png",dpi=160)
    plt.close(fig)
    axes=read_csv(out/"wall_axes.csv")
    fig,ax=plt.subplots(1,2,figsize=(12,5.3),layout="constrained")
    names=[metric["route_names"][r["region"]] for r in axes]
    y=np.arange(len(names))
    ax[0].barh(y-.16,values(axes,"fixed_X_wall_offset_deg"),height=.28,color="#946d51",label="R3 固定 X 与墙轴")
    if run.name.startswith("r32_"):
        online=read_csv(out/"online_axes.csv")
        offsets=[]
        for r in axes:
            angles=[abs((float(a["axis_deg"])-float(r["wall_axis_deg"])+90)%180-90)
                    for a in online if a["region"]==r["region"]]
            offsets.append(np.median(angles) if angles else np.nan)
        ax[0].barh(y+.16,offsets,height=.28,color="#318d8b",label="R3.2 实际分解轴与墙轴，中位数")
    else:
        ax[0].barh(y+.16,values(axes,"route_wall_offset_deg"),height=.28,color="#318d8b",label="实测有向路段与墙轴")
    ax[0].set(yticks=y,yticklabels=names,xlabel="不计正反方向的夹角（°）",title="冻结三维地图的墙面切线")
    ax[0].legend(fontsize=8)
    for k,color in [("upper","#dc663e"),("lower_mid","#6c57a2"),("main","#258c92")]:
        group=[r for r in v if r["region"]==k]
        if group:
            ax[1].scatter(values(group,"actual_long_ratio"),np.abs(values(group,"along_m")),s=8,
                          alpha=.52,color=color,linewidths=0,label=metric["route_names"][k])
    ax[1].axvline(.015,ls="--",lw=.8,c="#555")
    ax[1].set(xscale="log",xlabel="按真实路段方向重投影的纵向信息比",ylabel="纵向参考差绝对值（m）",title="弱约束和沿廊方向的参考分歧")
    ax[1].legend(fontsize=8)
    fig.savefig(out/"04_corridor_axes.png",dpi=155)
    plt.close(fig)
    with (run/"system.jsonl").open(encoding="utf8") as stream:
        system=[json.loads(line) for line in stream]
    wall=np.array([r["wall_s"] for r in system])
    cpu=100*(1-np.diff([r["idle_ticks"] for r in system])/np.diff([r["cpu_ticks"] for r in system]))
    fig,ax=plt.subplots(4,1,figsize=(12,8),layout="constrained")
    ax[0].plot(wall[1:],cpu,lw=.65,color="#267a81")
    ax[0].set(ylabel="系统 CPU（%）",title="RK3588 联合运行资源与前端采样  ·  系统 CPU 按八核总量归一化")
    ax[1].plot(wall,[r["temp_c"] for r in system],lw=.75,color="#c55d35")
    ax[1].set_ylabel("最高温区（°C）")
    for role,title,c in [("mapper","FAST-LIVO2","#3c678e"),("localizer","定位状态节点","#b55760")]:
        ax[2].plot(wall,[r["processes"].get(role,{}).get("rss_kib",np.nan)/1024 for r in system],
                   color=c,lw=.85,label=title)
    extra=read_csv(run/"worker_player.csv")
    for role,title,c in [("registration_server","GICP 工作器","#7867a3"),("play_measurement_clock.py","原袋播放器","#308c7b")]:
        x=[r for r in extra if r["role"]==role]
        ax[2].plot(values(x,"elapsed_s"),values(x,"rss_mib"),label=title,lw=.8,color=c)
    ax[2].legend(fontsize=8,ncol=4)
    ax[2].set(ylabel="进程 RSS（MiB）",xlabel="各资源采样器自启动的单调墙钟时间（s）")
    proc=read_csv(run/"Log/processing.csv")
    ax[3].plot(values(proc,"ros_s")-origin/NS,values(proc,"processing_ms"),color="#8f744c",lw=.7)
    ax[3].set(ylabel="前端处理（ms）",xlabel="距首个源扫描的测量时间（s）；前端约每秒记录一次耗时快照")
    fig.savefig(out/"07_resources.png",dpi=155)
    plt.close(fig)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run",type=Path)
    p.add_argument("out",type=Path)
    a=p.parse_args()
    figures(a.run,a.out)
