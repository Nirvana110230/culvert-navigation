"""已发布状态、有效截止时刻及连续观测区间的积分。"""
from collections import Counter
from bisect import bisect_right
from itertools import pairwise

import numpy as np

from route_data import NS, STATE_ORDER, interpolate, read_csv


def health_timeline(run, first, last):
    rows = read_csv(run/"published_states.csv")
    samples, invalid_wall = {}, []
    prior = dict(state="UNINITIALIZED",reason="before_source",valid=False,end=first)
    for r in rows:
        t = int(r["measurement_clock_ns"])
        valid = r["localization_valid"] == "True"
        if r["navigation_permit"] != "False":
            raise ValueError("unexpected navigation permit")
        if not valid:
            invalid_wall.append(int(r["monotonic_ns"]))
        end = min(int(r["valid_until_ns"] or t), t+round(float(r["remaining_validity_s"])*NS))
        item = dict(state=r["state"],reason=r["reason"],valid=valid,end=end)
        if t <= first:
            prior = item
        elif t <= last:
            samples[t] = item
    samples[first] = prior
    times = sorted({*samples,last})
    spans = []
    def add(a,b,state,reason,valid):
        if b <= a:
            return
        if spans and spans[-1]["end_ns"]==a and (spans[-1]["state"],spans[-1]["valid"])==(state,valid):
            spans[-1]["end_ns"] = b
        else:
            spans.append(dict(start_ns=a,end_ns=b,state=state,valid=valid,entry_reason=reason))
    for a,b in pairwise(times):
        s = samples[a]
        boundary = max(a,min(b,s["end"])) if s["valid"] else a
        add(a,boundary,s["state"],s["reason"],True)
        add(boundary,b,s["state"],s["reason"] if not s["valid"] else "validity_expired",False)
    for s in spans:
        s["duration_s"] = (s["end_ns"]-s["start_ns"])/NS
    if sum(x["end_ns"]-x["start_ns"] for x in spans)!= last-first:
        raise ValueError("status time integral does not cover the bag")
    if any(a>b for a,b in pairwise(invalid_wall)):
        raise ValueError("non-monotone state publication order")
    return spans,invalid_wall,rows


def coverage(spans):
    seconds=Counter()
    episodes=Counter()
    last=None
    for s in spans:
        seconds[s["state"]] += s["duration_s"]
        if s["state"] != last:
            episodes[s["state"]]+=1
            last=s["state"]
    valid=sum(s["duration_s"] for s in spans if s["valid"])
    return dict(valid_s=valid,total_s=sum(seconds.values()),ratio=valid/sum(seconds.values()),
                by_state_s={k:seconds[k] for k in STATE_ORDER},entries={k:episodes[k] for k in STATE_ORDER})


def route_coverage(first,last,spans,regions):
    # 路段标签采用半秒时格中点，单格与真实状态区间求交；保留缺参考时间。
    bounds=np.r_[np.arange(first,last,NS//2,dtype=np.int64),last]
    mids=bounds[:-1]+(bounds[1:]-bounds[:-1])//2
    ref,ok=interpolate(regions.ns,regions.ref,mids)
    totals={}
    visits=[]
    idx=0
    for a,b,t,pose,good in zip(bounds,bounds[1:],mids,ref,ok):
        if good:
            _,region,direction,_=regions.label(t,pose)
        else:
            region,direction="outside_reference","unknown"
        counters=totals.setdefault(region,dict(total_s=0.,valid_s=0.))
        counters["total_s"]+=(b-a)/NS
        if not visits or visits[-1]["region"]!=region:
            visits.append(dict(region=region,start_ns=int(a),valid_s=0.,directions=Counter()))
        visit=visits[-1]
        visit["end_ns"]=int(b)
        visit["directions"][direction]+=(b-a)/NS
        while idx<len(spans) and spans[idx]["end_ns"]<=a:
            idx+=1
        k=idx
        while k<len(spans) and spans[k]["start_ns"]<b:
            s=spans[k]
            if s["valid"]:
                duration=(min(b,s["end_ns"])-max(a,s["start_ns"]))/NS
                counters["valid_s"]+=duration
                visit["valid_s"]+=duration
            k+=1
    return totals,visits


def blocks(valid, invalid_wall):
    values=[]
    previous=None
    block=0
    for r in valid:
        faults=bisect_right(invalid_wall,r["monotonic_ns"])
        if previous and (faults != previous[0] or r["stamp_ns"]-previous[1]>1.25*NS):
            block+=1
        values.append(block)
        previous=faults,r["stamp_ns"]
    return values


def exceedances(rows, thresholds=(.3,.5,1.,2.), value_field="gicp_m"):
    """相邻同连续块上对标量分离量线性插值，地点交界以两次测量中点分界。"""
    episodes=[]
    intervals=[]
    for a,b in pairwise(rows):
        if a["block"]!=b["block"] or b["seq"]!=a["seq"]+1:
            continue
        t0,t1=a["seconds"],b["seconds"]
        cuts=[(0.,1.,a["region"])] if a["region"]==b["region"] else [
            (0.,.5,a["region"]),(.5,1.,b["region"])]
        v0,v1=a[value_field],b[value_field]
        for lo,hi,region in cuts:
            intervals.append((a["block"],region,t0+(t1-t0)*lo,t0+(t1-t0)*hi,
                              v0+(v1-v0)*lo,v0+(v1-v0)*hi))
    supported=sum(b-a for _,_,a,b,_,_ in intervals)
    for level in thresholds:
        for block,region,a,b,v,w in intervals:
            if max(v,w)<=level:
                continue
            start=a if v>=level else a+(b-a)*(level-v)/(w-v)
            end=b if w>=level else a+(b-a)*(level-v)/(w-v)
            if end<=start:
                continue
            if episodes and (episodes[-1]["threshold_m"],episodes[-1]["block"],episodes[-1]["region"])==(
                    level,block,region) and abs(episodes[-1]["end_s"]-start)<1e-8:
                episodes[-1]["end_s"]=end
                episodes[-1]["peak_m"]=max(episodes[-1]["peak_m"],v,w)
            else:
                episodes.append(dict(threshold_m=level,block=block,region=region,start_s=start,end_s=end,peak_m=max(v,w)))
    for e in episodes:
        e["duration_s"]=e["end_s"]-e["start_s"]
    summary={}
    for level in thresholds:
        chosen=[r for r in rows if r[value_field]>level]
        events=[e for e in episodes if e["threshold_m"]==level]
        by_place=Counter()
        for e in events:
            by_place[e["region"]]+=e["duration_s"]
        summary[str(level)]=dict(samples=len(chosen),duration_s=sum(by_place.values()),by_region_s=dict(by_place),
                                 samples_by_region=dict(Counter(r["region"] for r in chosen)),
                                 segments=len(events),longest=max(events,key=lambda e:e["duration_s"],default=None))
    return supported,episodes,summary
