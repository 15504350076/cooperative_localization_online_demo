#!/usr/bin/env python3
"""检查手册生成器使用到的标题、命令、表格、折叠内容及离线链接。"""
from pathlib import Path
from tempfile import TemporaryDirectory
from html.parser import HTMLParser
import re
from build_startup_check_guide_20261130 import build, SOURCES


class Check(HTMLParser):
    def __init__(self):
        super().__init__()
        self.details = 0
        self.ids = set()
        self.hrefs = []

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if tag == 'details': self.details += 1
        if 'id' in attrs: self.ids.add(attrs['id'])
        if tag == 'a': self.hrefs.append(attrs.get('href', ''))
        assert tag not in ('img', 'iframe'), '手册不依赖远程图片或嵌入页面'
        assert tag != 'link', '样式直接内嵌'

    def handle_endtag(self, tag):
        if tag == 'details':
            self.details -= 1
            assert self.details >= 0


def main():
    with TemporaryDirectory() as folder:
        source = Path(folder)/'guide.md'
        source.write_text('# 检查\n\n## 1. 登录\n\n**重点**\n\n~~~bash\nprintf "<test>"\n~~~\n\n| 项目 | 结果 |\n| --- | --- |\n| A | B |\n\n<details>\n<summary>故障</summary>\n\n- 操作\n\n</details>\n')
        result = build(source)
        assert '<strong>重点</strong>' in result
        assert 'printf &quot;&lt;test&gt;&quot;' in result
        assert '<th>项目</th>' in result and '<td>B</td>' in result
        assert '<summary>故障</summary>' in result
        assert '<li>操作</li>' in result
    for source in SOURCES:
        result = build(source)
        parser = Check()
        parser.feed(result)
        assert parser.details == 0, source
        assert all(href[1:] in parser.ids for href in parser.hrefs if href.startswith('#')), source
        assert not re.search(r'src=["\x27]https?://', result)
        assert source.with_suffix('.html').read_text() == result
    issues = re.findall(r'<details>\s*<summary>(.*?)</summary>(.*?)</details>', SOURCES[0].read_text(), re.S)
    assert len(issues) >= 16, '保留已有排查项和系统正确但设备时间旧的排查项'
    for title, body in issues:
        for label in ['执行位置', '排查命令', '正常结果', '处理方法', '处理后复测']:
            assert '**'+label+'：**' in body, (title, '缺少'+label)
        assert '~~~bash' in body or '~~~powershell' in body, (title, '缺少可执行排查命令')
    assert any('7.16' in title for title, body in issues)
    main_parser, portal_parser = Check(), Check()
    main_parser.feed(build(SOURCES[0]))
    portal_parser.feed(build(SOURCES[1]))
    for href in portal_parser.hrefs:
        if href.startswith('34_正式采集前短包检查.html#'):
            assert href.split('#', 1)[1] in main_parser.ids, href
    assert 'nohup python3' not in SOURCES[1].read_text(), '35只保留入口，避免重复执行'
    merged = SOURCES[0].read_text()
    for action in ['prepare', 'check', 'start -d 600', 'stop', 'status', 'wait', 'collect']:
        assert 'collect_box_20261130.py ' + action in merged, action
    assert '【正常】' in merged and '【有问题】' in merged and '【需人工确认】' in merged
    assert '原生录包' in merged and '录包接收时间' in merged
    assert '实际包名.tar.gz' not in merged and '收包清单.json' in merged
    assert '【录制已结束】' in merged and '5.4 结束时到底长什么样' in merged
    result = build(SOURCES[0])
    assert 'class="status bad"' in result and 'class="status pending"' in result
    assert 'background:#fff1a8' in result, '重点使用黄色底色'
    print(f'PASS：{len(SOURCES)}份HTML、快捷操作、{len(issues)}项完整排查、35跳转、目录、命令、表格及内嵌样式。')



if __name__ == '__main__':
    main()
