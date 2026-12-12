import csv,json,pathlib,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.text import Text
from matplotlib.font_manager import FontProperties
from PIL import Image
O=pathlib.Path(__file__).parent;R=pathlib.Path(json.loads((O/'config.json').read_text())['root']);H=R/'data/offline_checks/latest_three_boxes_20261203_184904/figure_helpers';sys.path.insert(0,str(H))
from setup_style import setup_style
from visual_qa import audit_layout
setup_style(journal='general',lang='zh',use_sciplots=False);plt.rcParams.update({'font.size':10,'axes.labelsize':10,'axes.titlesize':11,'legend.fontsize':10,'pdf.fonttype':42,'figure.constrained_layout.use':False})
S=json.loads((O/'rte_variant_summary.json').read_text());F=O/'figures';font=H/'NotoSansCJKSC-Regular.otf';colors=['#0072B2','#D55E00','#009E73'];markers=['o','x','+']
fig,axes=plt.subplots(2,2,figsize=(12,7.7));fig.subplots_adjust(left=.075,right=.985,bottom=.09,top=.84,hspace=.38,wspace=.24)
for j,b in enumerate(['A_1051','B_1439']):
    name=b+'_transition_600s_gate1';v=S['cases'][name];rows=list(csv.DictReader((O/(name+'_output.csv')).open()))[:-1];t=np.array([float(x['elapsed_s'])/60 for x in rows]);ready=np.array([x['status']=='1' for x in rows],int)
    axes[0,j].step(t,ready,where='post',color='#0072B2',lw=.8);axes[0,j].set_yticks([0,1]);axes[0,j].set_yticklabels(['非READY','READY']);axes[0,j].set_ylim(-.15,1.35);axes[0,j].set_title(f'({chr(97+j)}) {"A 上午" if j==0 else "B 下午第一轮"} · READY覆盖{v["ready_fraction"]*100:.1f}%',loc='left')
    rows=list(csv.DictReader((O/(name+'_gnss_comparison.csv')).open(encoding='utf-8-sig')))
    for k,edge in enumerate(['12','13','23']):axes[1,j].scatter(np.array([float(x['elapsed_s'])/60 for x in rows]),np.array([float(x[f'horizontal_difference_{edge}_m']) for x in rows]),s=10,color=colors[k],marker=markers[k],lw=.6,alpha=.8,label=f'{200+int(edge[0])}—{200+int(edge[1])}')
    axes[1,j].axhline(0,color='#555555',ls='--',lw=.6);axes[1,j].set_title(f'({chr(99+j)}) 有效RTE与GNSS水平边长差',loc='left');axes[1,j].set_ylabel('RTE减GNSS水平距离（米）')
    for ax in axes[:,j]:ax.set_xlim(0,10);ax.set_xlabel('自本片段开始的时间（分钟）');ax.grid(alpha=.2)
fig.suptitle('RTE的10分钟条件回放：有效状态覆盖与留出卫导对照',fontsize=14,y=.98);fig.legend(*axes[1,0].get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.945),ncol=3,frameon=False)
for t in fig.findobj(Text):t.set_fontproperties(FontProperties(fname=str(font),size=t.get_fontsize(),weight=t.get_weight()))
fig.canvas.draw();qa=[list(x) for x in audit_layout(fig)];assert not any(x[0]=='FAIL' for x in qa),qa
name='04_rte_persistence';fig.savefig(F/(name+'.png'),dpi=300,facecolor='white');Image.open(F/(name+'.png')).convert('L').save(F/(name+'_gray.png'),dpi=(300,300))
for ext in ['pdf','svg']:fig.savefig(F/(name+'.'+ext),facecolor='white')
allqa=json.loads((F/'figure_layout_audit.json').read_text());allqa[name]=qa;(F/'figure_layout_audit.json').write_text(json.dumps(allqa,ensure_ascii=False,indent=2));print(json.dumps(qa))
