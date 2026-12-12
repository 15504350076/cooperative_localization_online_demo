#!/usr/bin/env python3
import csv
import json
import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.text import Text
from PIL import Image

O=Path(sys.argv[1]);FINAL='--final' in sys.argv[2:];F=O/'figures';F.mkdir(exist_ok=True)
prior=O.parent/'latest_three_boxes_20261203_184904'
sys.path.insert(0,str(prior/'figure_helpers'))
from setup_style import setup_style
from visual_qa import audit_layout
from profile_data import profile_data
setup_style(journal='general',lang='zh',use_sciplots=False)
plt.rcParams.update({'font.size':10,'axes.labelsize':10,'axes.titlesize':11,'legend.fontsize':10,'pdf.fonttype':42,'figure.constrained_layout.use':False})
font=prior/'figure_helpers/NotoSansCJKSC-Regular.otf'
S=json.loads((O/'evaluation_summary.json').read_text());start=S['common_start_ns'];end=S['common_end_ns'];duration=(end-start)/60e9
colors=['#0072B2','#D55E00','#009E73'];qa={}
def read(name):
    with (O/name).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def save(fig,name):
    for text in fig.findobj(Text):text.set_fontproperties(FontProperties(fname=str(font),size=text.get_fontsize(),weight=text.get_weight()))
    fig.canvas.draw();qa[name]=[list(x) for x in audit_layout(fig)]
    if any(x[0]=='FAIL' for x in qa[name]):raise RuntimeError(qa[name])
    path=F/(name+'.png');fig.savefig(path,dpi=300,facecolor='white')
    Image.open(path).convert('L').save(F/(name+'_gray.png'),dpi=(300,300))
    if FINAL:
        for ext in ['pdf','svg']:fig.savefig(F/(name+'.'+ext),facecolor='white')
    plt.close(fig)

fig,axes=plt.subplots(2,1,figsize=(11.8,6.8),sharex=True)
fig.subplots_adjust(left=.08,right=.98,bottom=.10,top=.85,hspace=.25)
for j,b in enumerate([201,202,203]):
    rows=read(f'gnss_{b}_enu.csv');x=np.array([float(r['time_s'])/60 for r in rows])
    for ax,key in zip(axes,['east_m','north_m']):
        ax.plot(x,np.array([float(r[key]) for r in rows]),color=colors[j],ls=['-','--',':'][j],lw=.9,label=f'盒{b}')
axes[0].set_title('(a) 东向位置随时间变化',loc='left');axes[1].set_title('(b) 北向位置随时间变化',loc='left')
axes[0].set_ylabel('共同ENU东向位置（米）');axes[1].set_ylabel('共同ENU北向位置（米）');axes[1].set_xlabel('自共同记录开始的时间（分钟）')
for ax in axes:ax.grid(alpha=.2);ax.set_xlim(0,duration)
fig.suptitle('12月5日三盒GNSS记录的往返运动',fontsize=14,y=.985)
fig.legend(*axes[0].get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.95),ncol=3,frameon=False)
save(fig,'01_gnss_motion')

fig,axes=plt.subplots(3,2,figsize=(12,9))
fig.subplots_adjust(left=.075,right=.98,bottom=.08,top=.86,hspace=.28,wspace=.22)
gnss=read('gnss_triads.csv');comp=read('uwb_gnss_consistency.csv')
for i,(src,dst) in enumerate([(1,2),(1,3),(2,3)]):
    edge=f'{src}{dst}';a,b=axes[i]
    for k,(fr,to) in enumerate([(src,dst),(dst,src)]):
        own=read(f'uwb_own_{fr+200}.csv');own=[r for r in own if int(r['dst'])==to]
        a.scatter(np.array([(int(r['header_ns'])-start)/60e9 for r in own]),np.array([float(r['distance_m']) for r in own]),s=.6,alpha=.32,color=colors[k],marker=['.','x'][k],linewidths=.35,label=['前向UWB','反向UWB'][k],rasterized=False)
        rows=[r for r in comp if int(r['src'])==fr and int(r['dst'])==to]
        b.scatter(np.array([float(r['time_s'])/60 for r in rows]),np.array([float(r['slant_difference_m']) for r in rows]),s=3,alpha=.5,color=colors[k],marker=['.','x'][k],linewidths=.4,rasterized=False)
    a.plot(np.array([float(r['time_s'])/60 for r in gnss]),np.array([float(r[f'gnss_slant_{edge}_m']) for r in gnss]),color=colors[2],ls='--',lw=.8,label='留出GNSS三维斜距')
    a.set_title(f'({chr(97+2*i)}) {src+200}—{dst+200} · 距离',loc='left');b.set_title(f'({chr(98+2*i)}) {src+200}—{dst+200} · UWB减GNSS',loc='left')
    a.set_ylabel('原始距离（米）');b.set_ylabel('传感器结果差值（米）');b.axhline(0,color='#555555',ls='--',lw=.7)
    for ax in (a,b):ax.grid(alpha=.2);ax.set_xlim(0,duration)
for ax in axes[-1]:ax.set_xlabel('自共同记录开始的时间（分钟）')
fig.suptitle('UWB与GNSS间距的一致性：保留双向测距与全部匹配差值',fontsize=14,y=.985)
fig.legend(*axes[0,0].get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.947),ncol=3,frameon=False,markerscale=5)
save(fig,'02_uwb_gnss_consistency')

fig,axes=plt.subplots(3,1,figsize=(12,8.8),sharex=True)
fig.subplots_adjust(left=.08,right=.98,bottom=.08,top=.82,hspace=.27)
for j,b in enumerate([201,202,203]):
    data=read(f'imu_{b}_seconds.csv');t=np.array([int(x['header_second']) for x in data],np.int64);grid=np.arange(t.min(),t.max()+1)
    n=np.zeros(len(grid));gy=np.full(len(grid),np.nan)
    for row in data:
        idx=int(row['header_second'])-int(grid[0]);n[idx]=int(row['count']);gy[idx]=float(row['gyro_norm_mean'])
    x=(grid-start/1e9)/60
    axes[0].plot(x,n,color=colors[j],ls=['-','--',':'][j],lw=.8,label=f'盒{b}')
    axes[1].plot(x,gy,color=colors[j],ls=['-','--',':'][j],lw=.8)
axes[0].set_title('(a) IMU逐秒记录数：缺记录的Header秒补0计数',loc='left');axes[0].set_ylabel('记录数（条/秒）');axes[0].set_ylim(bottom=0)
axes[1].set_title('(b) 原始角速度模长的逐秒均值',loc='left');axes[1].set_ylabel('角速度模长（弧度/秒）');axes[1].set_ylim(bottom=0)
geom=read('formation_reference201_epochs.csv');bins=np.arange(0,float((end-start)/1e9)+10,10);t=np.array([float(x['time_s']) for x in geom]);good=np.array([int(x['valid']) for x in geom],bool);missing=np.array([int(x['edges_seen'])<3 for x in geom]);bad=~good&~missing
for mask,color,label in [(good,colors[0],'有效几何解'),(missing,colors[1],'缺边'),(bad,'#777777','几何或时差拒绝')]:
    values,_=np.histogram(t[mask],bins=bins)
    bottom=np.zeros(len(values)) if label=='有效几何解' else bottom
    axes[2].bar(bins[:-1]/60,values,width=10/60,bottom=bottom,align='edge',color=color,label=label,linewidth=0)
    bottom=bottom+values
axes[2].set_title('(c) 参考201录包内同轮双向归并的SDK几何结果',loc='left');axes[2].set_ylabel('每10秒轮次簇数');axes[2].set_xlabel('自共同记录开始的时间（分钟）')
for ax in axes:ax.grid(alpha=.18);ax.set_xlim(0,duration)
fig.suptitle('IMU连续性与纯UWB几何输出覆盖',fontsize=14,y=.985)
fig.legend(*axes[0].get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.951),ncol=3,frameon=False)
fig.legend(*axes[2].get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.907),ncol=3,frameon=False,fontsize=9)
save(fig,'03_sampling_and_geometry')
if not (O/'eda_profile.json').exists():(O/'eda_profile.json').write_text(json.dumps(profile_data(str(O/'uwb_gnss_consistency.csv')),ensure_ascii=False,indent=2,default=str))
(F/'figure_layout_audit.json').write_text(json.dumps(qa,ensure_ascii=False,indent=2))
print(json.dumps({'final_vector_export':FINAL,'qa':qa},ensure_ascii=False))
