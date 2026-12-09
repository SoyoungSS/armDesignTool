"""Atomically prepare and cache a verified scene archive; keep raw records untouched."""
import argparse
import hashlib
import json
from html import escape
from html.parser import HTMLParser
from urllib.parse import unquote, urlsplit
import os
import re
from pathlib import Path
import tempfile
import time
import zipfile


def inventory(root):
    items=[]
    for folder,dirs,files in os.walk(root,followlinks=False):
        dirs[:]=sorted(d for d in dirs if d!='__pycache__' and not d.startswith('.joint-export-') and not (Path(folder)/d).is_symlink())
        for name in sorted(files):
            path=Path(folder)/name
            if not path.is_symlink() and path.is_file() and path.resolve().is_relative_to(root):
                info=path.stat()
                items.append((path.relative_to(root).as_posix(),info.st_size,info.st_mtime_ns))
    return items


def signature(items):
    return hashlib.sha256(json.dumps(items,ensure_ascii=False,separators=(',',':')).encode()).hexdigest()


def plot_files(run):
    # One raw table per measured signal family, without duplicate module/wide CSVs.
    result={}
    for name in ['joints.csv','joint_loads.csv','events.jsonl','metadata.json',
                 'joint_summary.csv','load_statistics.csv','load_spectrum.csv',
                 'effort_speed_spectrum.csv','load_spectrum.json','result.json',
                 'data_dictionary.json','limit_exceedances.csv']:
        for folder in ['data','reports']:
            file=run/folder/name
            if file.is_file() and not file.is_symlink() and file.resolve().is_relative_to(run):
                result['data/'+name]=file.resolve();break
    for relative in ['input/joint_limits_resolved.json','input/assets/joint_limits.json']:
        file=run/relative
        if file.is_file() and not file.is_symlink() and file.resolve().is_relative_to(run):
            result['data/chart_limits.json']=file.resolve();break
    return result


class DisplayReport(HTMLParser):
    """Keep the self-contained report and only assets required to display it."""
    VOID={'area','base','br','col','embed','hr','img','input','link','meta','param','source','track','wbr'}
    MEDIA={'.png','.jpg','.jpeg','.svg','.gif','.webp','.mp4','.webm','.css','.woff','.woff2','.ttf'}
    def __init__(self, report, run, data):
        super().__init__(convert_charrefs=False)
        self.report,self.run=report,run
        self.output=[];self.assets=dict(data);self.data_names={str(file):name for name,file in data.items()};self.skip=0;self.in_data=False

    def asset(self, value):
        if value.startswith(('data:','#')):return value
        url=urlsplit(value)
        if url.scheme or url.netloc:raise ValueError('离线报告存在外部展示资源，不能打包为完整离线报告：'+value)
        file=(self.report.parent/unquote(url.path)).resolve()
        if str(file) in self.data_names:return self.data_names[str(file)]
        if not file.is_relative_to(self.run) or not file.is_file() or file.suffix.lower() not in self.MEDIA:
            raise ValueError('离线报告展示资源缺失或超出当前运行目录：'+value)
        relative=file.relative_to(self.run).as_posix();self.assets[relative]=file
        return relative+('#'+url.fragment if url.fragment else '')

    def handle_starttag(self,tag,attrs):
        if self.skip:
            if tag not in self.VOID:self.skip+=1
            return
        values=dict(attrs)
        if tag=='h2' and values.get('id')=='data':self.in_data=True
        if tag=='a':
            href=values.get('href','')
            file=(self.report.parent/unquote(urlsplit(href).path)).resolve()
            if not href.startswith('#') and Path(urlsplit(href).path).suffix.lower() not in self.MEDIA and str(file) not in self.data_names:
                self.skip=1;return
        out=[]
        for key,value in attrs:
            if value is not None and (key in ['src','poster'] or (tag=='a' and key=='href' and not value.startswith('#'))):value=self.asset(value)
            out.append(key if value is None else key+'="'+escape(value,quote=True)+'"')
        self.output.append('<'+tag+(' '+' '.join(out) if out else '')+'>')
    def handle_endtag(self,tag):
        if self.skip:
            if tag not in self.VOID:self.skip-=1
            return
        self.output.append('</'+tag+'>')
    def handle_startendtag(self,tag,attrs):
        self.handle_starttag(tag,attrs)
        if tag not in self.VOID:self.handle_endtag(tag)
    def handle_data(self,data):
        if not self.skip:self.output.append(data)
    def handle_entityref(self,name):
        if not self.skip:self.output.append('&'+name+';')
    def handle_charref(self,name):
        if not self.skip:self.output.append('&#'+name+';')
    def handle_decl(self,decl):self.output.append('<!'+decl+'>')
    def handle_comment(self,data):
        if not self.skip:self.output.append('<!--'+data+'-->')


def display_files(root,run_path):
    run=(root/run_path).resolve()
    if not run.is_relative_to(root) or not run.is_dir():raise ValueError('Invalid report run')
    report=run/'index.html'
    if not report.is_file():report=run/'reports/report.html'
    if not report.is_file() or not report.resolve().is_relative_to(run):raise ValueError('当前任务尚无可下载的 HTML 报告。')
    data=plot_files(run)
    parser=DisplayReport(report,run,data);parser.feed(report.read_text(encoding='utf-8'));parser.close()
    html=''.join(parser.output)
    html=html.replace('本 HTML 的曲线已嵌入，可单文件离线查看。完整 CSV、视频和截图链接需保留目录并解压后使用。CSV 保留全部样本，缺测留空。','本压缩包包含离线 HTML、绘图原始数据和统计、单位与限值说明、仿真视频；解压后打开 index.html。原始 CSV 保留完整采样，未重复打包每关节派生表、模型和日志。')
    # Include an explicit index for plot sources even when the original HTML had no link.
    html=re.sub(r'<li>\s*</li>','',html)
    missing=[name for name in data if 'href="'+escape(name,quote=True)+'"' not in html]
    links=('<details><summary>其他绘图来源文件</summary><ul>'+''.join('<li><a href="'+escape(name,quote=True)+'">'+escape(name)+'</a></li>' for name in missing)+'</ul></details>') if missing else ''
    html=html.replace('</body>',links+'</body>') if '</body>' in html else html+links
    items=[]
    for file in [report,*parser.assets.values()]:
        info=file.stat();items.append((file.relative_to(root).as_posix(),info.st_size,info.st_mtime_ns))
    return html,parser.assets,items


def build(root,output,run_path=None):
    root=Path(root).resolve();output=Path(output).resolve()
    if not root.is_dir() or output.is_relative_to(root):raise ValueError('Archive must be outside the source project')
    manifest=output.with_suffix('.json')
    if run_path is None:
        items=inventory(root);html=None;assets={}
    else:
        html,assets,items=display_files(root,run_path)
    profile='report-data-v2' if run_path is not None else 'full-v1'
    fingerprint=signature([profile,items,hashlib.sha256(html.encode()).hexdigest() if html else None])
    old={}
    try:old=json.loads(manifest.read_text(encoding='utf-8'))
    except (FileNotFoundError,ValueError):pass
    if output.is_file() and old.get('source_signature')==fingerprint:
        stat=output.stat()
        if old.get('archive_size')==stat.st_size and old.get('archive_mtime_ns')==stat.st_mtime_ns and zipfile.is_zipfile(output):
            return {**old,'cached':True}
    # An interrupted legacy ZIP has no usable central directory and can be rebuilt.
    if output.is_file() and not zipfile.is_zipfile(output):output.unlink()
    output.parent.mkdir(parents=True,exist_ok=True)
    partial=None
    try:
        with tempfile.NamedTemporaryFile(prefix='.scene-records-',suffix='.partial',dir=output.parent,delete=False) as f:partial=Path(f.name)
        with zipfile.ZipFile(partial,'w',zipfile.ZIP_DEFLATED,compresslevel=6 if html is not None else 1,allowZip64=True) as archive:
            if html is None:
                for name,_,_ in items:archive.write(root/name,name)
            else:
                archive.writestr('index.html',html.encode('utf-8'))
                for name,file in sorted(assets.items()):archive.write(file,name)
        with zipfile.ZipFile(partial) as archive:
            bad=archive.testzip()
            if bad:raise ValueError('ZIP CRC check failed: '+bad)
        current=inventory(root) if run_path is None else display_files(root,run_path)[2]
        if current!=items:raise ValueError('记录在打包期间发生变化，请等数据导出完成后重试。')
        os.replace(partial,output)
        stat=output.stat()
        result={'version':2,'profile':profile,'source_signature':fingerprint,'file_count':len(items),
                'source_bytes':sum(row[1] for row in items),'archive_size':stat.st_size,
                'archive_mtime_ns':stat.st_mtime_ns,'compression_level':6 if html is not None else 1,'crc_verified':True,
                'prepared_at':time.time(),'cached':False}
        temp=manifest.with_suffix('.json.partial')
        temp.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8');os.replace(temp,manifest)
        return result
    finally:
        if partial and partial.exists():partial.unlink()


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('project',type=Path);parser.add_argument('output',type=Path);parser.add_argument('--report-run');args=parser.parse_args()
    try:print(json.dumps(build(args.project,args.output,args.report_run),ensure_ascii=False))
    except OSError as exc:
        if exc.errno==28:raise SystemExit('压缩包准备失败：服务器磁盘空间不足，请释放空间后重试；原始仿真记录未删除。')
        raise
