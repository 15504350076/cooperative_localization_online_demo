import csv,json,pathlib,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.text import Text
from matplotlib.font_manager import FontProperties
from PIL import Image
O=pathlib.Path(__file__).parent;R=pathlib.Path(json.loads((O/'config.json').read_text())['root']);B=R/'data/offline_checks/new_three_boxes_20261209_review';H=R/'data/offline_checks/latest_three_boxes_20261203_184904/figure_helpers';sys.path.insert(0,str(H))
from setup_style import setup_style
from visual_qa import audit_layout
setup_style(journal='general',lang='zh',use_sciplots=False);plt.rcParams.update({'font.size':10,'axes.labelsize':10,'axes.titlesize':11,'pdf.fonttype':42,'figure.constrained_layout.use':False})
event=1796799532094133203;F=O/'figures';F.mkdir(exist_ok=True);fig,axes=plt.subplots(2,1,figsize=(9,6.7),sharex=True);fig.subplots_adjust(left=.11,right=.97,bottom=.11,top=.87,hspace=.3)
for ax,root,title in [(axes[0],B,'(a) 原包：655.35米事件及前后2秒全部测距'),(axes[1],O,'(b) 清理副本：保留其他消息的原始时间和值')]:
    with (root/'B_1439/uwb_shared_201.csv').open(encoding='utf-8-sig') as f:rows=[x for x in csv.DictReader(f) if x['src']=='2' and x['dst']=='3' and abs(int(x['header_ns'])-event)<=2_000_000_000]
    t=np.array([(int(x['header_ns'])-event)/1e9 for x in rows]);d=np.array([float(x['distance_m']) for x in rows]);ax.scatter(t,d,color='#0072B2',s=18,marker='o');ax.set_title(title,loc='left');ax.set_ylabel('UWB距离（米）');ax.grid(alpha=.2);ax.set_xlim(-2.1,2.1)
axes[0].set_ylim(0,700);axes[0].annotate('剔除已核实事件',xy=(0,655.3499755859375),xytext=(.35,560),arrowprops={'arrowstyle':'->','color':'#D55E00'},color='#A34300')
axes[1].set_xlabel('相对异常事件Header时间（秒）');fig.suptitle('明确异常事件的原包与副本对照：消息保留原序与时间戳',fontsize=13,y=.975)
font=H/'NotoSansCJKSC-Regular.otf'
for t in fig.findobj(Text):t.set_fontproperties(FontProperties(fname=str(font),size=t.get_fontsize(),weight=t.get_weight()))
fig.canvas.draw();qa=[list(x) for x in audit_layout(fig)];assert not any(x[0]=='FAIL' for x in qa),qa
fig.savefig(F/'confirmed_event.png',dpi=300);Image.open(F/'confirmed_event.png').convert('L').save(F/'confirmed_event_gray.png',dpi=(300,300))
for ext in ['pdf','svg']:fig.savefig(F/('confirmed_event.'+ext))
(F/'layout_audit.json').write_text(json.dumps(qa))
