#!/usr/bin/env python3
"""Display complete failed conditional replays without clipping their divergence."""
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

out=Path(sys.argv[1])
prior=out.parent/'latest_three_boxes_20261203_184904'
sys.path.insert(0,str(prior/'figure_helpers'))
from setup_style import setup_style
from visual_qa import audit_layout
from profile_data import profile_data
setup_style(journal='general',lang='zh',use_sciplots=False)
plt.rcParams.update({'font.size':10,'axes.labelsize':10,'axes.titlesize':11,'legend.fontsize':10,'pdf.fonttype':42,'figure.constrained_layout.use':False})
font=prior/'figure_helpers/NotoSansCJKSC-Regular.otf'

def read(path):
    with path.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))

protocol=json.loads((out/'fusion_input_protocol.json').read_text())
cal=int(protocol['calibration_end_ns'])
base=read(out/'all_methods_gnss_common_epochs.csv')
tx=np.array([(int(x['stamp_ns'])-cal)/1e9 for x in base])
cases={name:read(out/f'fusion_{name}_distances.csv') for name in ['nominal','rotated']}
colors={'uwb':'#0072B2','gnss':'#555555','nominal':'#D55E00','rotated':'#8C56A3'}
fig,axes=plt.subplots(3,2,figsize=(12,9.2))
fig.subplots_adjust(left=.075,right=.98,bottom=.085,top=.865,hspace=.32,wspace=.22)
bins=np.arange(0,601,10)
profile={}
for i,(edge,pair) in enumerate([('12','201—202'),('13','201—203'),('23','202—203')]):
    ax=axes[i,0]
    for name,label in [('nominal','融合：航向全0°'),('rotated','融合：航向0° / +90° / −90°')]:
        data=cases[name]
        t=np.array([float(x['time_s']) for x in data])
        y=np.array([float(x[f'fused_slant_{edge}_m']) for x in data])
        assert np.isfinite(y).all() and (y>0).all()
        ax.plot(t,y,color=colors[name],ls='-' if name=='nominal' else '--',lw=1,label=label)
        profile[name+edge]={'n':len(y),'min_m':float(y.min()),'max_m':float(y.max())}
    for key,name,label,style in [('uwb','uwb','UWB回放队形边长','-'),('gnss_slant','gnss','留出GNSS三维斜距',':')]:
        ax.plot(tx,np.array([float(x[f'{key}_{edge}_m']) for x in base]),color=colors[name],ls=style,lw=.9,label=label)
    ax.set_yscale('log');ax.set_ylim(.5,1e6)
    ax.set_ylabel('三盒间距（米，对数刻度）')
    ax.set_title(f'({chr(97+i*2)}) {pair} · 完整时段',loc='left')
    count_ax=axes[i,1]
    for name in ['nominal','rotated']:
        diag=read(out/f'fusion_aligned200_{name}_full/range_diagnostics.csv')
        accepted=[(int(x['stamp_ns'])-cal)/1e9 for x in diag if tuple(sorted((int(x['src']),int(x['dst']))))==tuple(int(z) for z in edge) and x['filter_updated']=='1' and x['update']=='0']
        hist,_=np.histogram(accepted,bins=bins)
        count_ax.step(bins[:-1],hist,where='post',color=colors[name],ls='-' if name=='nominal' else '--',lw=1.1)
    count_ax.set_title(f'({chr(98+i*2)}) {pair} · 被接受的测距更新',loc='left')
    count_ax.set_ylabel('每10秒接受次数');count_ax.set_ylim(bottom=0)
    for a in axes[i]:a.grid(alpha=.20);a.set_xlim(0,600)
for a in axes[-1]:a.set_xlabel('10秒初始化结束后的时间（秒）')
handles,labels=axes[0,0].get_legend_handles_labels()
fig.suptitle('IMU＋UWB条件试算出现发散；部分测距边随后停止获得更新',fontsize=14,y=.988)
fig.legend(handles,labels,loc='upper center',bbox_to_anchor=(.5,.958),ncol=2,frameon=False)
for text in fig.findobj(Text):text.set_fontproperties(FontProperties(fname=str(font),size=text.get_fontsize(),weight=text.get_weight()))
qa=[list(x) for x in audit_layout(fig)]
if any(x[0]=='FAIL' for x in qa):raise RuntimeError(qa)
for ext in ['png','pdf','svg']:fig.savefig(out/'figures'/('03_imu_uwb_conditional_replay.'+ext),dpi=300,facecolor='white')
plt.close(fig)
(out/'figures/fusion_figure_layout_audit.json').write_text(json.dumps(qa,ensure_ascii=False,indent=2))
(out/'fusion_eda_profile.json').write_text(json.dumps({'plotted_ranges':profile,'nominal_csv_profile':profile_data(str(out/'fusion_nominal_distances.csv'))},ensure_ascii=False,indent=2,default=str))
print(json.dumps({'layout':qa,'profile':profile},ensure_ascii=False))
