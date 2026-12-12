#!/usr/bin/env python3
"""用已导出的实测CSV做静止/运动对照和三边几何检查。"""

import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager


def load(path):
    return np.loadtxt(path, delimiter=",", skiprows=1, encoding="utf-8-sig", ndmin=2)


def stats(values):
    return {"count": int(len(values)), "median": float(np.median(values)), "p05": float(np.quantile(values, .05)), "p95": float(np.quantile(values, .95)), "mean": float(np.mean(values)), "std": float(np.std(values))}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    args = p.parse_args()
    folder = args.folder
    font="/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
    font_manager.fontManager.addfont(font)
    plt.rcParams["font.family"]=font_manager.FontProperties(fname=font).get_name()
    plt.rcParams["axes.unicode_minus"]=False
    overview = json.loads((folder / "总览统计.json").read_text())
    start_s = overview["common_header_start_ns"] / 1e9
    end_s = overview["common_header_end_ns"] / 1e9
    phases = {"起始静止（0～29分钟）": (0, 29), "队形调整（29～35分钟）": (29, 35), "机动（35～82分钟）": (35, 82), "结束静止（83分钟后）": (83, (end_s-start_s)/60)}
    uwb = {(src, dst): load(folder / f"盒{src}到{dst}_UWB.csv") for src, dst in ((201,202),(202,201),(201,203),(203,201),(202,203),(203,202))}
    imu = {box: load(folder / f"盒{box}_车载IMU每秒摘要.csv") for box in (201,202,203)}
    gnss = {box: load(folder / f"盒{box}_GNSS轨迹.csv") for box in (201,202,203)}
    results = {"phase_definition": phases, "uwb_by_phase": {}, "imu_by_phase": {}, "paired_directions": {}, "triangle": {}}
    rows = []
    for (src, dst), a in uwb.items():
        t = (a[:,0]/1e9-start_s)/60
        for label, (lo, hi) in phases.items():
            d = a[(t>=lo)&(t<hi),1]
            positive = d[d>0]
            item = stats(positive)
            item["nonpositive"] = int(len(d)-len(positive))
            results["uwb_by_phase"][f"{src}→{dst} {label}"] = item
            rows.append((label,f"{src}→{dst}",len(d),round(item["median"],3),round(item["std"],3),round(item["p05"],3),round(item["p95"],3),item["nonpositive"]))
    with (folder / "测距分阶段统计.csv").open("w",encoding="utf-8-sig",newline="") as stream:
        writer=csv.writer(stream);writer.writerow(["阶段","测距方向","总条数","正值中位数（米）","正值标准差（米）","正值第5百分位（米）","正值第95百分位（米）","非正值条数"]);writer.writerows(rows)
    for box, a in imu.items():
        t=(a[:,0]-start_s)/60
        for label,(lo,hi) in phases.items():
            mask=(t>=lo)&(t<hi)
            results["imu_by_phase"][f"{box} {label}"]={"acceleration_norm_m_s2":stats(a[mask,1]),"angular_speed_rad_s":stats(a[mask,2])}

    # 同一滚动号的双向测距通常来自同一轮UWB测量；同时限制Header差不超过0.3秒。
    for left,right in (((201,202),(202,201)),((201,203),(203,201)),((202,203),(203,202))):
        a,b=uwb[left],uwb[right]
        _,ia,ib=np.intersect1d(a[:,2].astype(int),b[:,2].astype(int),return_indices=True)
        close=(np.abs(a[ia,0]-b[ib,0])/1e9<=.3)&(a[ia,1]>0)&(b[ib,1]>0)
        delta=np.abs(a[ia[close],1]-b[ib[close],1])
        results["paired_directions"][f"{left[0]}↔{left[1]}"]={"matched":len(delta),"abs_difference_m":stats(delta)}

    # 同滚动号且0.3秒内的三边，检查三角形是否满足几何约束。
    a,b,c=uwb[(201,202)],uwb[(201,203)],uwb[(202,203)]
    common,i,j=np.intersect1d(a[:,2].astype(int),b[:,2].astype(int),return_indices=True)
    common,ij,k=np.intersect1d(common,c[:,2].astype(int),return_indices=True)
    i,j= i[ij],j[ij]
    t=np.vstack((a[i,0],b[j,0],c[k,0]))
    d12,d13,d23=a[i,1],b[j,1],c[k,1]
    within=(t.max(axis=0)-t.min(axis=0))/1e9<=.3
    positive=(d12>0)&(d13>0)&(d23>0)
    geometry=(d12+d13>d23)&(d12+d23>d13)&(d13+d23>d12)
    good=within&positive&geometry
    near_collinear=np.zeros(len(i),dtype=bool)
    margin=np.minimum.reduce((d12+d13-d23,d12+d23-d13,d13+d23-d12))
    near_collinear[good]=margin[good]<.2
    results["triangle"]={"same_rolling_count":len(i),"within_0_3_s":int(within.sum()),"positive_and_time_aligned":int((within&positive).sum()),"valid_triangle":int(good.sum()),"near_collinear_margin_below_0_2_m":int(near_collinear.sum())}
    results["triangle_by_phase"]={}
    time_min=(t[0]/1e9-start_s)/60
    for label,(lo,hi) in phases.items():
        mask=(time_min>=lo)&(time_min<hi)&within&positive
        results["triangle_by_phase"][label]={"positive_aligned":int(mask.sum()),"valid":int((mask&geometry).sum()),"invalid":int((mask&~geometry).sum()),"margin_median_m":float(np.median(margin[mask]))}
    x=np.full(len(i),np.nan);y=np.full(len(i),np.nan)
    x[good]=(d12[good]**2+d13[good]**2-d23[good]**2)/(2*d12[good])
    y[good]=np.sqrt(np.maximum(0,d13[good]**2-x[good]**2))
    with (folder/"同轮三边恢复的队形.csv").open("w",encoding="utf-8-sig",newline="") as stream:
        writer=csv.writer(stream);writer.writerow(["距共同开始分钟","201到202测距米","201到203测距米","202到203测距米","203相对201的x米","203相对201的正y米","最短三角不等式余量米"])
        for index in np.flatnonzero(good)[np.argsort(t[0,good])]:
            writer.writerow(((t[0,index]/1e9-start_s)/60,d12[index],d13[index],d23[index],x[index],y[index],margin[index]))

    # GNSS距离仅作粗略对照：状态0不是RTK固定解，坐标存在量化和天线杆臂。
    gnss_compare={}
    fig,axes=plt.subplots(3,1,figsize=(13,9),sharex=True)
    for ax,(src,dst) in zip(axes,((201,202),(201,203),(202,203))):
        aa,bb=gnss[src],gnss[dst]
        pos=np.searchsorted(bb[:,0],aa[:,0]);pos=np.clip(pos,1,len(bb)-1)
        prev=pos-1
        pick=np.where(np.abs(bb[prev,0]-aa[:,0])<np.abs(bb[pos,0]-aa[:,0]),prev,pos)
        close=np.abs(bb[pick,0]-aa[:,0])<=1/60
        dd=np.hypot(aa[close,1]-bb[pick[close],1],aa[close,2]-bb[pick[close],2])
        gg=aa[close,0]
        link=uwb[(src,dst)]
        # 对每条1Hz GNSS数据，取时间最近的UWB测距；本指标不能解释为定位精度。
        us=(link[:,0]/1e9-start_s)/60
        up=np.searchsorted(us,gg);up=np.clip(up,1,len(us)-1)
        before=up-1
        choose=np.where(np.abs(us[before]-gg)<np.abs(us[up]-gg),before,up)
        same=np.abs(us[choose]-gg)<=.5/60
        residual=link[choose[same],1]-dd[same]
        gnss_compare[f"{src}—{dst}"]={"matched":int(same.sum()),"uwb_minus_gnss_horizontal_m":stats(residual),"abs_difference_m":stats(np.abs(residual))}
        ax.plot(gg,dd,label="GNSS水平间距",linewidth=.8)
        ax.plot(gg[same],link[choose[same],1],label="UWB测距",linewidth=.8,alpha=.8)
        ax.set_ylabel(f"{src}—{dst}\n间距（米）");ax.grid(alpha=.2);ax.legend(loc="upper right")
    axes[-1].set_xlabel("自共同记录开始的时间（分钟）")
    fig.tight_layout();fig.savefig(folder/"GNSS与UWB盒间距离对照.png",dpi=170);plt.close(fig)
    results["gnss_rough_comparison"]=gnss_compare
    fig,axes=plt.subplots(1,2,figsize=(13,4.5))
    for ax,(label,(lo,hi)) in zip(axes,(("起始静止（0～29分钟）",phases["起始静止（0～29分钟）"]),("结束静止（83分钟后）",phases["结束静止（83分钟后）"]))):
        for src,dst,color in ((201,202,"#0072B2"),(201,203,"#D55E00"),(202,203,"#009E73")):
            a=uwb[(src,dst)]
            sec=np.floor(a[:,0]/1e9).astype(np.int64)
            time=(sec-start_s)/60
            mask=(time>=lo)&(time<hi)&(a[:,1]>0)
            ss=sec[mask];dd=a[mask,1]
            uniq,begin=np.unique(ss,return_index=True)
            median=np.array([np.median(dd[i:j]) for i,j in zip(begin,np.r_[begin[1:],len(dd)])])
            ax.plot((uniq-start_s)/60,median,color=color,linewidth=.8,label=f"{src}—{dst}")
        ax.set(xlabel="自共同记录开始的时间（分钟）",ylabel="每秒测距中位数（米）",title=label)
        ax.grid(alpha=.2);ax.legend(loc="upper right")
    fig.tight_layout();fig.savefig(folder/"起止静止段UWB测距.png",dpi=170);plt.close(fig)
    fig,axes=plt.subplots(2,1,figsize=(12,8),sharex=True)
    tm=(t[0,good]/1e9-start_s)/60
    axes[0].scatter(tm,y[good],s=1,label="203在201—202连线一侧的距离")
    axes[0].set_ylabel("203相对连线的距离（米）")
    aligned=within&positive
    axes[1].scatter(time_min[aligned&geometry],margin[aligned&geometry],s=1,label="可成三角形")
    axes[1].scatter(time_min[aligned&~geometry],margin[aligned&~geometry],s=2,color="#D55E00",label="不能成三角形")
    axes[1].axhline(0,color="black",linewidth=.8)
    axes[1].set_ylabel("几何余量（米）")
    axes[1].set_xlabel("自共同记录开始的时间（分钟）")
    for ax in axes:
        ax.grid(alpha=.2)
        ax.legend(loc="upper right")
    fig.tight_layout();fig.savefig(folder/"三边队形几何.png",dpi=170);plt.close(fig)
    (folder/"阶段和几何统计.json").write_text(json.dumps(results,ensure_ascii=False,indent=2)+"\n",encoding="utf-8")
    print(json.dumps({"triangle":results["triangle"],"paired_directions":results["paired_directions"],"gnss_rough_comparison":results["gnss_rough_comparison"]},ensure_ascii=False,indent=2))


if __name__=="__main__":main()
