#!/usr/bin/env python3
"""生成本地可直接打开的采集检查HTML；只处理这几份手册使用的Markdown格式。"""
from html import escape
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
SOURCES = [
    ROOT/'docs/34_正式采集前短包检查.md',
    ROOT/'docs/测试记录/三盒GNSS_UWB_IMU运动录包_手动停止_20261204.md',
    ROOT/'docs/35_短包检查后的正式录包步骤.md',
    ROOT/'docs/36_三盒GNSS_UWB_IMU独立采集步骤.md',
    ROOT/'docs/测试记录/正式录包前实测与排查记录_20261130.md',
    ROOT/'docs/测试记录/201_MIPI重复日志临时过滤与清理_20261130.md',
    ROOT/'docs/21_上交盒端传感器节点启动与可用性检查_精简执行版.md',
    ROOT/'docs/26_自有电脑现场三盒采集与测试步骤.md',
    ROOT/'docs/测试记录/三盒全传感器复测与处理说明_20261130_1403.md',
    ROOT/'docs/测试记录/GNSS有效时切换pps_source0实测_20261130.md',
    ROOT/'docs/测试记录/三盒冷启动与自动选源复测_20261130_1503.md',
    ROOT/'docs/测试记录/203有效GNSS与三盒授时差异核查_20261130.md',
    ROOT/'docs/测试记录/三盒全传感器复查与现场处理记录_20261130_1628.md',
    ROOT/'docs/测试记录/201_UWB通信修正与复现_20261130.md',
    ROOT/'docs/测试记录/202联合采集缺来源_处理与复测_20261130.md',
    ROOT/'docs/24_三盒精简录包与回退对照_20261107.md',
    ROOT/'docs/测试记录/202测距联合采集通信修正与相机自启核对_20261201.md',
    ROOT/'docs/测试记录/202相机自启动部署与24_34手册更新_20261201.md',
    ROOT/'docs/测试记录/202测距并发缺流_发送阻塞定位与修正_20261201.md',
]


def build(source):
    def inline(value):
        result, offset = [], 0
        for m in re.finditer(r'\x60([^\x60]+)\x60|\[([^\]]+)\]\(([^)]+)\)|\*\*([^*]+)\*\*', value):
            result.append(escape(value[offset:m.start()]))
            if m[1] is not None:
                result.append('<code>'+escape(m[1])+'</code>')
            elif m[2] is not None:
                href = m[3]
                target, sep, fragment = href.partition('#')
                if target.endswith('.md') and (source.parent/target).resolve() in SOURCES:
                    href = target[:-3]+'.html'+(sep+fragment if sep else '')
                result.append('<a href="'+escape(href, quote=True)+'">'+escape(m[2])+'</a>')
            else:
                result.append('<strong>'+escape(m[4])+'</strong>')
            offset = m.end()
        rendered = ''.join(result)+escape(value[offset:])
        for word, style in [('有问题', 'bad'), ('正常', 'good'), ('需人工确认', 'pending'),
                            ('尚未结束', 'pending'), ('录制已结束', 'done')]:
            rendered = rendered.replace('【'+word+'】', '<span class="status '+style+'">【'+word+'】</span>')
        return rendered

    lines = source.read_text().splitlines()
    out, nav, i, title = [], [], 0, source.stem
    while i < len(lines):
        line = lines[i]
        if line.startswith(('~~~', chr(96)*3)):
            fence, code = line[:3], []
            i += 1
            while i < len(lines) and not lines[i].startswith(fence):
                code.append(lines[i]); i += 1
            assert i < len(lines), f'{source}:未闭合代码块'
            out.append('<pre><code>'+escape('\n'.join(code))+'</code></pre>')
        elif line.startswith('#'):
            m = re.match(r'^(#{1,6})\s+(.*)', line)
            if m:
                level, text = len(m[1]), m[2]
                anchor = re.sub(r'[^\w -]', '', text).replace(' ', '-').lower()
                if level == 1: title = text
                if level == 2: nav.append('<a href="#'+anchor+'">'+inline(text)+'</a>')
                out.append(f'<h{level} id="{anchor}">'+inline(text)+f'</h{level}>')
            else:
                out.append('<p>'+inline(line)+'</p>')
        elif line.startswith('|'):
            rows = []
            while i < len(lines) and lines[i].startswith('|'):
                rows.append(lines[i].strip().strip('|').split('|')); i += 1
            i -= 1
            out.append('<div class="table"><table>')
            for n, row in enumerate(rows):
                if all(re.fullmatch(r'\s*:?-+:?\s*', v) for v in row): continue
                tag = 'th' if n == 0 else 'td'
                out.append('<tr>'+''.join('<'+tag+'>'+inline(v.strip())+'</'+tag+'>' for v in row)+'</tr>')
            out.append('</table></div>')
        elif line in ('<details>', '</details>'):
            out.append(line)
        elif line.startswith('<summary>') and line.endswith('</summary>'):
            out.append('<summary>'+inline(line[9:-10])+'</summary>')
        elif re.match(r'^(?:- |\d+\. )', line):
            ordered = not line.startswith('- ')
            tag = 'ol' if ordered else 'ul'
            out.append('<'+tag+'>')
            while i < len(lines) and re.match(r'^\d+\. ' if ordered else r'^- ', lines[i]):
                out.append('<li>'+inline(re.sub(r'^(?:- |\d+\. )', '', lines[i]))+'</li>'); i += 1
            i -= 1
            out.append('</'+tag+'>')
        elif line:
            out.append('<p>'+inline(line)+'</p>')
        i += 1
    return '''<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>'''+escape(title)+'''</title>
<style>
*{box-sizing:border-box}html{scroll-behavior:smooth}body{margin:0;color:#202c36;background:#f2f5f7;font:17px/1.8 "Microsoft YaHei",sans-serif}header{padding:24px 5%;background:#214964;color:white}header h1{margin:0;font-size:28px}header p{margin:8px 0 0}.layout{max-width:1500px;margin:auto;display:grid;grid-template-columns:245px minmax(0,1fr);gap:28px;padding:24px}nav{align-self:start;position:sticky;top:16px;background:white;padding:16px;border:1px solid #d5dfe6;border-radius:8px;max-height:94vh;overflow:auto}nav a{display:block;font-size:15px;padding:7px 0;line-height:1.5}main{min-width:0;background:white;padding:20px 30px;border:1px solid #d5dfe6;border-radius:8px}main>h1{display:none}h2{font-size:24px;border-bottom:2px solid #99b8ca;padding:12px 0 8px;margin:32px 0 16px;scroll-margin-top:20px}h3{font-size:20px;margin-top:24px;color:#214964}h4{font-size:18px}a{color:#126080}p{margin:12px 0}code{font:15px/1.65 Consolas,monospace;background:#edf2f5;padding:1px 4px}pre{overflow:auto;background:#172d3b;color:#f2f6f9;padding:18px;border-radius:6px}pre code{background:none;color:inherit;padding:0}table{border-collapse:collapse;width:100%;font-size:15px}th,td{border:1px solid #b7c7d1;padding:10px;vertical-align:middle}th{font-weight:bold;background:#f4f7f9}.table{overflow:auto;margin:16px 0}details{border:1px solid #b7c7d1;border-radius:6px;margin:14px 0;padding:0 18px}summary{font-weight:bold;cursor:pointer;padding:13px 0;color:#214964}button{font:inherit;padding:7px 13px;margin:8px 8px 8px 0;border:1px solid #8ba5b6;border-radius:4px;background:#fff;color:#214964;cursor:pointer}
@media(max-width:850px){.layout{display:block;padding:12px}nav{position:static;margin-bottom:14px;max-height:none}main{padding:12px 16px}header h1{font-size:24px}}
strong{color:#9e1b14;background:#fff1a8;padding:2px 4px;border-radius:3px}.status{font-weight:800;padding:3px 6px;border-radius:4px;white-space:nowrap}.status.bad{color:#a40000;background:#ffe3e3}.status.good,.status.done{color:#12552a;background:#dcf4df}.status.pending{color:#6d4400;background:#ffe69a}
@media print{body{background:white;font-size:11pt}.layout{display:block;padding:0}nav,button{display:none}main{border:0;padding:0}header{background:white;color:black;padding:0}pre{white-space:pre-wrap;color:black;background:white;border:1px solid #999}td,th{font-size:10pt}}
</style></head><body><header><h1>'''+escape(title)+'''</h1><p>离线可用 · 按章节操作 · 问题点击展开</p></header><div class="layout"><nav>'''+''.join(nav)+'''</nav><main><button onclick="document.querySelectorAll('details').forEach(x=>x.open=true)">展开全部排查</button><button onclick="document.querySelectorAll('details').forEach(x=>x.open=false)">收起全部排查</button>'''+''.join(out)+'''</main></div><script>
let before=[];window.addEventListener('beforeprint',()=>{before=[...document.querySelectorAll('details')].map(x=>x.open);document.querySelectorAll('details').forEach(x=>x.open=true)});window.addEventListener('afterprint',()=>document.querySelectorAll('details').forEach((x,i)=>x.open=before[i]||false));
</script></body></html>'''


if __name__ == '__main__':
    for path in SOURCES:
        path.with_suffix('.html').write_text(build(path))
        print(path.with_suffix('.html').relative_to(ROOT))
