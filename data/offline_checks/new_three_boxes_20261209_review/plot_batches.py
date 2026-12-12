import csv,json,pathlib,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.text import Text
from matplotlib.font_manager import FontProperties
from matplotlib.ticker import MaxNLocator
from PIL import Image

O=pathlib.Path(__file__).parent;C=json.loads((O/'config.json').read_text());R=pathlib.Path(C['root']);F=O/'figures';F.mkdir(exist_ok=True)
H=R/'data/offline_checks/latest_three_boxes_20261203_184904/figure_helpers';sys.path.insert(0,str(H))
from setup_style import setup_style
from visual_qa import audit_layout
from profile_data import profile_data
setup_style(journal='general',lang='zh',use_sciplots=False)
plt.rcParams.update({'font.size':10,'axes.labelsize':10,'axes.titlesize':11,'legend.fontsize':10,'pdf.fonttype':42,'figure.constrained_layout.use':False})
font=H/'NotoSansCJKSC-Regular.otf';colors=['#0072B2','#D55E00','#009E73'];styles=['-','--',':'];qa={}
batches=list(C['batches']);labels=['A · 上午10:51','B · 下午14:39','C · 下午16:12']
def read(p):
    with p.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def save(fig,name):
    for t in fig.findobj(Text):t.set_fontproperties(FontProperties(fname=str(font),size=t.get_fontsize(),weight=t.get_weight()))
    fig.canvas.draw();qa[name]=[list(x) for x in audit_layout(fig)]
    if any(x[0]=='FAIL' for x in qa[name]):raise RuntimeError(qa[name])
    fig.savefig(F/(name+'.png'),dpi=300,facecolor='white');Image.open(F/(name+'.png')).convert('L').save(F/(name+'_gray.png'),dpi=(300,300))
    for ext in ['pdf','svg']:fig.savefig(F/(name+'.'+ext),facecolor='white')
    plt.close(fig)
data={}
for batch in batches:
    b=O/batch;S=json.loads((b/'evaluation_summary.json').read_text());P=json.loads((b/'phase_summary.json').read_text());data[batch]=(b,S,P)
    (b/'eda_profile.json').write_text(json.dumps(profile_data(str(b/'uwb_gnss_consistency.csv')),ensure_ascii=False,indent=2,default=str))

fig,axes=plt.subplots(2,3,figsize=(12,8.4));fig.subplots_adjust(left=.07,right=.985,bottom=.09,top=.84,hspace=.38,wspace=.33)
for j,batch in enumerate(batches):
    b,S,P=data[batch];start,end=S['common_start_ns'],S['common_end_ns']
    for k,box in enumerate([201,202,203]):
        rows=[x for x in read(b/f'gnss_{box}_enu.csv') if start<=int(x['header_ns'])<=end];xy=np.array([[float(x['east_m']),float(x['north_m'])] for x in rows]);t=np.array([float(x['time_s'])/60 for x in rows]);d=np.linalg.norm(xy-xy[0],axis=1)
        axes[0,j].plot(xy[:,0],xy[:,1],color=colors[k],ls=styles[k],lw=.85,label=f'盒{box}')
        axes[1,j].plot(t,d,color=colors[k],ls=styles[k],lw=.85)
    axes[0,j].set_title(f'({chr(97+j)}) {labels[j]} · 共同{S["common_span_s"]/60:.2f}分',loc='left');axes[0,j].set_xlabel('东向位置（米）');axes[0,j].set_ylabel('北向位置（米）');axes[0,j].set_aspect('equal',adjustable='datalim')
    axes[1,j].set_title(f'({chr(100+j)}) 离本盒起点的水平距离',loc='left');axes[1,j].set_xlabel('共同区间内时间（分钟）');axes[1,j].set_ylabel('水平距离（米）');axes[1,j].set_ylim(0,550);axes[1,j].set_xlim(0,S['common_span_s']/60)
    for ax in axes[:,j]:ax.grid(alpha=.2);ax.xaxis.set_major_locator(MaxNLocator(5))
fig.suptitle('2026年12月9日三轮三盒GNSS轨迹',fontsize=15,y=.985);fig.legend(*axes[0,0].get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.95),ncol=3,frameon=False)
save(fig,'01_gnss_tracks')

fig,axes=plt.subplots(3,3,figsize=(12,9.6));fig.subplots_adjust(left=.075,right=.985,bottom=.075,top=.89,hspace=.38,wspace=.30)
for i,batch in enumerate(batches):
    b,S,P=data[batch];rows=read(b/'uwb_gnss_consistency.csv')
    for j,edge in enumerate(['12','13','23']):
        ax=axes[i,j];rr=[x for x in rows if x['src']+x['dst']==edge];x=np.array([float(r['time_s'])/60 for r in rr]);y=np.array([float(r['slant_difference_m']) for r in rr])
        ax.scatter(x,y,s=2.5,alpha=.55,color=colors[j],linewidths=0,rasterized=False);ax.axhline(0,color='#555555',ls='--',lw=.6)
        ax.set_yscale('symlog',linthresh=3,linscale=1);ax.set_ylim(-12,800);ax.set_yticks([-10,-3,0,3,10,100,700]);ax.set_yticklabels(['−10','−3','0','3','10','100','700']);ax.set_xlim(0,S['common_span_s']/60)
        ax.set_title(f'({chr(97+3*i+j)}) {labels[i]} · {200+int(edge[0])}→{200+int(edge[1])}',loc='left');ax.set_ylabel('UWB减GNSS斜距（米）');ax.grid(alpha=.2);ax.xaxis.set_major_locator(MaxNLocator(5))
        ax.text(.03,.96,f'n={len(rr):,}，RMS={S["directional_consistency"][edge]["difference"]["rms"]:.2f}米',transform=ax.transAxes,va='top',fontsize=9)
        if i==2:ax.set_xlabel('共同区间内时间（分钟）')
fig.suptitle('距离一致性：保留极端值，纵轴在±3米内线性、外侧对数',fontsize=14,y=.975)
save(fig,'02_range_consistency')

fig,axes=plt.subplots(3,2,figsize=(12,9.2));fig.subplots_adjust(left=.075,right=.985,bottom=.08,top=.86,hspace=.40,wspace=.22)
for i,batch in enumerate(batches):
    b,S,P=data[batch];start,end=S['common_start_ns'],S['common_end_ns'];duration=(end-start)/1e9
    for k,box in enumerate([201,202,203]):
        rows=read(b/f'imu_{box}_seconds.csv');rr=[x for x in rows if start//10**9+1<=int(x['header_second'])<end//10**9];t=np.array([(int(x['header_second'])-start/1e9)/60 for x in rr]);n=np.array([int(x['count']) for x in rr])
        axes[i,0].plot(t,n,color=colors[k],ls=styles[k],lw=.7,label=f'盒{box}')
    rows=[x for x in read(b/'formation_reference201_epochs.csv') if start<=int(x['header_ns'])<=end];t=np.array([float(x['time_s']) for x in rows]);good=np.array([x['valid']=='1' for x in rows]);bins=np.arange(0,duration+10,10);total=np.histogram(t,bins)[0];valid=np.histogram(t[good],bins)[0];p=np.divide(valid*100,total,out=np.full(len(total),np.nan),where=total>0)
    axes[i,1].plot((bins[:-1]+5)/60,p,color='#0072B2',lw=.8)
    for phase in P['phases']:
        if phase['name']=='motion_envelope':
            for ax in axes[i]:ax.axvspan((phase['start_ns']-start)/60e9,(phase['end_ns']-start)/60e9,color='#777777',alpha=.10)
    axes[i,0].set_ylim(0,1100);axes[i,1].set_ylim(0,100);axes[i,0].set_ylabel('IMU记录数（条/秒）');axes[i,1].set_ylabel('有效几何 / 已观测轮次簇（%）')
    axes[i,0].set_title(f'({chr(97+2*i)}) {labels[i]} · IMU逐秒数量',loc='left');axes[i,1].set_title(f'({chr(98+2*i)}) 同轮10毫秒三边几何覆盖',loc='left')
    for ax in axes[i]:ax.grid(alpha=.2);ax.set_xlim(0,duration/60);ax.xaxis.set_major_locator(MaxNLocator(6))
    if i==2:
        for ax in axes[i]:ax.set_xlabel('共同区间内时间（分钟）')
fig.suptitle('IMU记录连续性与参考201三边几何覆盖',fontsize=15,y=.98);fig.legend(*axes[0,0].get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.944),ncol=3,frameon=False)
save(fig,'03_sampling_geometry')
(F/'figure_layout_audit.json').write_text(json.dumps(qa,ensure_ascii=False,indent=2));print(json.dumps(qa,ensure_ascii=False))
