#!/usr/bin/env python3
import csv
import json
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.text import Text

out=Path(sys.argv[1])
prior=Path('/home/pdq/Code/cooperative_localization_online_demo/cooperative_localization_online_demo/data/offline_checks/latest_three_boxes_20261203_184904')
sys.path.insert(0,str(prior/'figure_helpers'))
from setup_style import setup_style
from visual_qa import audit_layout
from profile_data import profile_data
setup_style(journal='general',lang='zh',use_sciplots=False)
plt.rcParams.update({'font.size':10,'axes.labelsize':10,'axes.titlesize':11,'legend.fontsize':9,'pdf.fonttype':42,'figure.constrained_layout.use':False})
font=prior/'figure_helpers/NotoSansCJKSC-Regular.otf'
figs=out/'figures';figs.mkdir(exist_ok=True)
qa={}
def save(fig,name):
    for text in fig.findobj(Text):text.set_fontproperties(FontProperties(fname=str(font),size=text.get_fontsize(),weight=text.get_weight()))
    qa[name]=[list(x) for x in audit_layout(fig)]
    if any(x[0]=='FAIL' for x in qa[name]):raise RuntimeError(qa[name])
    for fmt in ['png','pdf','svg']:fig.savefig(figs/(name+'.'+fmt),dpi=300,facecolor='white')
    plt.close(fig)
def read(path):
    with path.open(encoding='utf-8-sig') as f:return [{k:float(v) for k,v in r.items()} for r in csv.DictReader(f)]
rows=read(out/'uwb_vs_gnss_matched.csv')
x=np.array([r['time_s'] for r in rows])
colors=['#0072B2','#D55E00','#009E73']
fig,axes=plt.subplots(3,2,figsize=(11.5,8.9),sharex=True)
fig.subplots_adjust(left=.075,right=.98,bottom=.08,top=.88,hspace=.29,wspace=.20)
for i,edge in enumerate(['12','13','23']):
    labels=[('uwb','UWB回放队形边长'),('gnss_horizontal','GNSS水平边长'),('gnss_slant','GNSS三维斜距')]
    for j,(key,label) in enumerate(labels):
        y=np.array([r[f'{key}_{edge}_m'] for r in rows])
        axes[i,0].plot(x,y,color=colors[j],linestyle=['-','--',':'][j],lw=.8,label=label)
    difference=np.array([r[f'uwb_minus_gnss_slant_{edge}_m'] for r in rows])
    axes[i,1].scatter(x,difference,s=7,color=colors[0],alpha=.55)
    axes[i,1].axhline(0,color='#555555',linestyle='--',lw=.8)
    pair={'12':'201—202','13':'201—203','23':'202—203'}[edge]
    axes[i,0].set_title(f'({chr(97+i*2)}) {pair} · 同时刻距离',loc='left')
    axes[i,1].set_title(f'({chr(98+i*2)}) {pair} · UWB减GNSS斜距',loc='left')
    axes[i,0].set_ylabel('距离（米）');axes[i,1].set_ylabel('传感器间差值（米）')
    for ax in axes[i]:ax.grid(alpha=.18);ax.set_xlim(0,600)
for ax in axes[-1]:ax.set_xlabel('自首条本机GNSS消息起的时间（秒）')
fig.suptitle('UWB与GNSS三盒间距的一致性对照（575组时间匹配）',fontsize=14,y=.985)
fig.legend(*axes[0,0].get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.953),frameon=False,ncol=3)
save(fig,'01_uwb_gnss_distance_comparison')

fig,axes=plt.subplots(1,3,figsize=(12,4.6),constrained_layout=False)
fig.subplots_adjust(left=.065,right=.99,bottom=.16,top=.76,wspace=.33)
for i,box in enumerate([201,202,203]):
    points=read(out/f'gnss_box{box}_own_enu.csv')
    xy=np.array([[r['east_m'],r['north_m']] for r in points]);xy-=xy[0]
    xy=np.round(xy,6)
    unique,counts=np.unique(xy,axis=0,return_counts=True)
    axes[i].scatter(unique[:,0],unique[:,1],s=20+np.sqrt(counts)*7,color=colors[i],alpha=.7,edgecolor='white')
    for p,n in zip(unique,counts):axes[i].annotate(str(n),p,xytext=(6,7),textcoords='offset points',fontsize=9)
    axes[i].set_title(f'({chr(97+i)}) 盒{box}：{len(unique)}个水平坐标',loc='left')
    axes[i].set_xlabel('相对本盒首点的东向变化（米）');axes[i].set_ylabel('北向变化（米）')
    axes[i].set_xlim(-1.05,1.05);axes[i].set_ylim(-1.05,1.05);axes[i].set_aspect('equal',adjustable='box',anchor='N');axes[i].grid(alpha=.2)
fig.suptitle('GNSS静止水平输出的量化形态\n标注为各坐标出现次数；显示坐标保留至微米以合并浮点投影舍入差',fontsize=13)
save(fig,'02_gnss_coordinate_quantization')
profile=profile_data(str(out/'uwb_vs_gnss_matched.csv'))
(out/'gnss_eda_profile.json').write_text(json.dumps(profile,ensure_ascii=False,indent=2,default=str))
(figs/'gnss_figure_layout_audit.json').write_text(json.dumps(qa,ensure_ascii=False,indent=2))
print(json.dumps({'figures':list(qa),'layout':qa},ensure_ascii=False,indent=2))
