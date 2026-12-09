"""Build the portable load-review layout from measured data, never from example values."""
from array import array
import base64
import csv
from html import escape
import importlib.util
import json
from pathlib import Path
import re
import shutil
from urllib.parse import quote

import numpy as np

VERSION = '1.2'
COLORS = ['#14758a', '#cc5932', '#27856c', '#7760a5', '#a67818', '#3789ae', '#a14d79']
PHASES = {'approach_capture': '接近与抓取', 'lift_transfer': '抬升与转运',
          'place_release': '落位与释放', 'settle_evaluate': '退让与稳定', 'initial': '初始'}


def rows(path):
    if path.is_file():
        with path.open(encoding='utf-8-sig', newline='') as stream:
            yield from csv.DictReader(stream)


def read_json(path, default=None):
    return json.loads(path.read_text(encoding='utf-8')) if path.is_file() else default


def write_csv(path, fields, values):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fields, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(values)


def channels(path, identity, signals):
    """Read full-precision columns; retain only transitions for phase annotations."""
    groups, phases = {}, []
    for row in rows(path):
        name = row[identity]
        if name not in groups:
            groups[name] = {s: array('d') for s in ['time_s', 'cycle', *signals]}
        for signal, values in groups[name].items():
            values.append(float(row.get(signal) or 'nan'))
        phase = (float(row['time_s']), row['cycle'], row.get('phase', ''))
        if name == next(iter(groups)) and (not phases or phase[1:] != phases[-1][1:]):
            phases.append(phase)
    return {name: {s: np.asarray(v) for s, v in group.items()} for name, group in groups.items()}, phases


def event_rows(run):
    path = run/'data/events.jsonl'
    if not path.is_file():
        return []
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines() if line.strip()]


def peak_context(time, cycle, phases, events):
    phase = next((p for t, c, p in reversed(phases) if t <= time and str(c) == str(int(cycle))), '')
    held = ''
    # Only assign a workpiece if actual capture/release events prove it was held.
    for row in events:
        if row.get('time_s', 0) > time:
            break
        event = row.get('event', {})
        if event.get('type') == 'capture':
            held = event.get('item', '')
        elif event.get('type') == 'release':
            held = ''
    return phase, held


def summaries(groups, phases, events, statistics, meta):
    result = []
    kinds = {j['name']: j for j in meta.get('joints', [])}
    for name, group in groups.items():
        y, t = group['effort'], group['time_s']
        if not len(y) or not np.isfinite(y).any():
            continue
        peak = int(np.nanargmax(np.abs(y)))
        stat = next((s for s in statistics if s.get('kind') == 'generalized' and s.get('joint') == name
                     and s.get('signal') == 'effort' and s.get('scope') == 'all'), {})
        dt = np.diff(t)
        valid = (dt > 0) & (group['cycle'][1:] == group['cycle'][:-1]) & np.isfinite(y[1:]) & np.isfinite(y[:-1])
        duration = dt[valid].sum()
        rms = float(np.sqrt(np.sum((y[:-1][valid]**2+y[1:][valid]**2)*dt[valid]/2)/duration)) if duration else None
        phase, held = peak_context(t[peak], group['cycle'][peak], phases, events)
        result.append(dict(joint=name, effort_unit=kinds.get(name, {}).get('effort_unit', ''),
                           peak_signed=float(y[peak]), peak_abs=float(abs(y[peak])),
                           time_rms=float(stat['time_rms']) if stat.get('time_rms') else rms,
                           peak_time_s=float(t[peak]), cycle=int(group['cycle'][peak]), phase=phase, held_item=held))
    return result


def selected(t, y, budget=900):
    """Preserve per-bin extrema and break curves at clock resets/nonfinite data."""
    edges = np.linspace(0, len(y), min(len(y), budget)+1, dtype=int)
    result = set()
    for a, b in zip(edges[:-1], edges[1:]):
        if b > a and np.isfinite(y[a:b]).any():
            result.update([a+int(np.nanargmin(y[a:b])), a+int(np.nanargmax(y[a:b]))])
    if len(y):
        result.update([0, len(y)-1])
    return np.array(sorted(result), dtype=int)


class Plotter:
    def __init__(self, directory):
        import matplotlib
        matplotlib.use('Agg')
        from matplotlib import font_manager
        available = {f.name for f in font_manager.fontManager.ttflist}
        font = next((f for f in ['Noto Sans CJK JP', 'Noto Sans CJK SC', 'Microsoft YaHei', 'SimHei', 'WenQuanYi Micro Hei'] if f in available), 'DejaVu Sans')
        matplotlib.rcParams.update({'font.family': font, 'axes.unicode_minus': False,
                                    'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False,
                                    'axes.edgecolor': '#bbc9ca', 'text.color': '#203f46',
                                    'axes.labelcolor': '#36565b', 'xtick.color': '#496365', 'ytick.color': '#496365'})
        import matplotlib.pyplot as plt
        self.plt, self.directory = plt, directory
        directory.mkdir(parents=True, exist_ok=True)

    def grid(self, count, columns=2):
        count = max(1, count)
        fig, axes = self.plt.subplots(int(np.ceil(count/columns)), columns,
                                     figsize=(11.2, max(3.1, 2.65*np.ceil(count/columns))), squeeze=False,
                                     layout='constrained')
        for ax in axes.flat[count:]:
            ax.set_visible(False)
        return fig, list(axes.flat[:count])

    def save(self, fig, stem, title):
        fig.suptitle(title, x=.02, ha='left', fontsize=17, fontweight='bold')
        fig.savefig(self.directory/(stem+'.png'), dpi=145, facecolor='white')
        self.plt.close(fig)
        return {'file': 'figures/'+stem+'.png', 'title': title}


def plot_all(run, stage, groups, sections, phases, events, stats, meta):
    if importlib.util.find_spec('matplotlib') is None:
        return {}, ['未安装 matplotlib，汇总图未生成；完整 CSV 和已有独立曲线仍可查看。']
    p = Plotter(stage/'figures')
    plots = {}
    kinds = {j['name']: j.get('type') for j in meta.get('joints', [])}
    limits = read_json(run/'input/joint_limits_resolved.json') or read_json(run/'input/assets/joint_limits.json', {})
    limits = limits.get('joints', {})
    markers = [r['time_s'] for r in events if r.get('event', {}).get('type') == 'capture']
    for signal, stem, title in [('effort', 'effort', '各关节驱动输出时序'), ('position', 'angle', '各关节位置'),
                                 ('velocity', 'speed', '各关节速度'), ('acceleration', 'acceleration', '各关节加速度'),
                                 ('power_W', 'power', '各关节瞬时机械功率')]:
        if not groups:
            continue
        fig, axes = p.grid(len(groups))
        for i, (name, g) in enumerate(groups.items()):
            ax = axes[i]; t, y = g['time_s'], g[signal]
            hinge = kinds.get(name) == 'hinge'
            unit = {'effort': 'N·m' if hinge else 'N', 'position': 'deg' if hinge else 'm',
                    'velocity': 'deg/s' if hinge else 'm/s', 'acceleration': 'deg/s²' if hinge else 'm/s²', 'power_W': 'W'}[signal]
            factor = 180/np.pi if hinge and signal in ['position', 'velocity', 'acceleration'] else 1
            cuts = np.r_[0, np.flatnonzero((np.diff(t) <= 0) | (np.diff(g['cycle']) != 0))+1, len(t)]
            for a, b in zip(cuts[:-1], cuts[1:]):
                ix = a+selected(t[a:b], y[a:b]);ax.plot(t[ix], y[ix]*factor, color=COLORS[i % len(COLORS)], linewidth=.9)
            for time in markers:
                ax.axvline(time, color='#a2b5b7', linestyle=':', linewidth=.6)
            spec = limits.get(name, {}).get(signal, {})
            for value in [spec.get('lower'), spec.get('upper')]:
                if value is not None:
                    ax.axhline(value*factor, color='#b07d24', linestyle='--', linewidth=.8)
            finite = y[np.isfinite(y)]*factor
            if len(finite):
                low, high = float(finite.min()), float(finite.max())
                pad = max((high-low)*.12, max(abs(low),abs(high))*1e-3, 1e-6)
                ax.set_ylim(low-pad,high+pad)
            if spec:
                # A high capability limit must not flatten a small wrist-axis signal.
                bounds = ['—' if spec.get(k) is None else f'{spec[k]*factor:.5g}' for k in ['lower','upper']]
                ax.text(.99,.98,'限值 '+ ' … '.join(bounds)+' '+unit,
                        transform=ax.transAxes,ha='right',va='top',fontsize=7,color='#926419',
                        bbox={'facecolor':'white','edgecolor':'none','alpha':.8})
            ax.set(title=name, xlabel='仿真时间 / s', ylabel=unit);ax.grid(alpha=.17)
        plots[stem] = p.save(fig, stem, title)
    spectrum = list(rows(run/'reports/load_spectrum.csv'))
    generalized = [r for r in spectrum if r['kind'] == 'generalized' and r['signal'] == 'effort' and r['scope'] == 'all']
    if generalized:
        fig, axes = p.grid(len(groups))
        for ax, name in zip(axes, groups):
            data = [r for r in generalized if r['joint'] == name]
            x = [(float(r['lower'])+float(r['upper']))/2 for r in data]
            ax.bar(x, [float(r['time_fraction'])*100 for r in data],
                   width=[max(1e-12, float(r['upper'])-float(r['lower']))*.92 for r in data], color=COLORS[0])
            ax.set(title=name, xlabel='驱动输出 / '+('N·m' if kinds.get(name)=='hinge' else 'N'), ylabel='驻留时间 / %');ax.grid(axis='y', alpha=.17)
        plots['effort_spectrum'] = p.save(fig, 'effort_spectrum', '各关节驱动载荷驻留谱')
    joint_spectrum = list(rows(run/'reports/effort_speed_spectrum.csv'))
    if joint_spectrum:
        fig, axes = p.grid(len(groups))
        for ax, name in zip(axes, groups):
            data = [r for r in joint_spectrum if r['joint']==name and r['scope']=='all']
            if data:
                xe = sorted({float(r[k]) for r in data for k in ['effort_lower','effort_upper']})
                ye = sorted({float(r[k]) for r in data for k in ['speed_lower','speed_upper']})
                z = np.zeros((len(ye)-1,len(xe)-1))
                for row in data:
                    z[ye.index(float(row['speed_lower'])), xe.index(float(row['effort_lower']))] += float(row['time_fraction'])*100
                from matplotlib.colors import LinearSegmentedColormap, PowerNorm
                cmap=LinearSegmentedColormap.from_list('white_blue',['#ffffff','#d8eaf2','#4b9fc4','#07527b'])
                cmap.set_bad('white')
                ax.set_facecolor('white')
                im = ax.pcolormesh(xe,ye,np.ma.masked_less_equal(z,0),cmap=cmap,norm=PowerNorm(gamma=.5,vmin=0,vmax=max(float(z.max()),1e-12)),shading='auto');fig.colorbar(im,ax=ax,label='驻留时间 / %')
            ax.set(title=name,xlabel='驱动输出 / '+('N·m' if kinds.get(name)=='hinge' else 'N'),ylabel='速度 / '+('rad/s' if kinds.get(name)=='hinge' else 'm/s'))
        plots['effort_speed'] = p.save(fig,'effort_speed','驱动输出—速度联合驻留谱')
    phase_names = list(dict.fromkeys(r['scope_id'] for r in stats if r.get('scope')=='phase' and r.get('signal')=='effort' and r.get('kind')=='generalized'))
    if phase_names and groups:
        fig, axes = p.grid(len(groups))
        for ax, name in zip(axes, groups):
            values = [next((float(r['time_rms']) for r in stats if r.get('joint')==name and r.get('scope')=='phase' and r.get('signal')=='effort' and r.get('kind')=='generalized' and r['scope_id']==phase), np.nan) for phase in phase_names]
            ax.bar(range(len(values)),values,color=COLORS[2]);ax.set_xticks(range(len(values)),[PHASES.get(x,x) for x in phase_names],rotation=20,ha='right')
            ax.set(title=name,ylabel='时间加权 RMS / '+('N·m' if kinds.get(name)=='hinge' else 'N'));ax.grid(axis='y',alpha=.17)
        plots['phase_rms'] = p.save(fig,'phase_rms','各动作阶段驱动输出 RMS')
    for number,(name,g) in enumerate(sections.items(),1):
        stem=f'{number:03d}-'+re.sub(r'[^A-Za-z0-9_-]','_',name)
        signals=['force_'+a+'_N' for a in 'xyz']+['torque_'+a+'_Nm' for a in 'xyz']
        for mode in ['wrench','spectrum']:
            fig,axes=p.grid(6)
            for ax,signal in zip(axes,signals):
                unit='N' if signal.startswith('force') else 'N·m'
                if mode=='wrench':
                    t,y=g['time_s'],g[signal];cuts=np.r_[0,np.flatnonzero((np.diff(t)<=0)|(np.diff(g['cycle'])!=0))+1,len(t)]
                    for a,b in zip(cuts[:-1],cuts[1:]):
                        ix=a+selected(t[a:b],y[a:b]);ax.plot(t[ix],y[ix],color=COLORS[0],linewidth=.8)
                    ax.set(xlabel='仿真时间 / s')
                else:
                    data=[r for r in spectrum if r['kind']=='section' and r['joint']==name and r['signal']==signal and r['scope']=='all']
                    if data:
                        ax.bar([(float(r['lower'])+float(r['upper']))/2 for r in data],[float(r['time_fraction'])*100 for r in data],width=[max(1e-12,float(r['upper'])-float(r['lower']))*.92 for r in data],color=COLORS[2])
                    else:ax.text(.5,.5,'未记录驻留谱',ha='center',transform=ax.transAxes)
                    ax.set(xlabel=signal+' / '+unit)
                ax.set(title=signal,ylabel=unit if mode=='wrench' else '驻留时间 / %');ax.grid(alpha=.17)
            plots[name+'_'+mode]=p.save(fig,stem+'_'+mode,name+(' 接口六维时序' if mode=='wrench' else ' 接口六维驻留谱'))
    return plots,[]


def build(run, stage, index, meta, charts):
    """Stage index.html + the existing single-file HTML entry, sharing raw CSVs."""
    statistics=list(rows(run/'reports/load_statistics.csv'))
    groups,phases=channels(run/'data/joints.csv','joint',['position','velocity','acceleration','effort','power_W'])
    signals=['force_'+a+'_N' for a in 'xyz']+['torque_'+a+'_Nm' for a in 'xyz']
    sections,_=channels(run/'data/joint_loads.csv','joint',signals)
    events=event_rows(run)
    summary=summaries(groups,phases,events,statistics,meta)
    write_csv(stage/'data/joint_summary.csv',['joint','effort_unit','peak_signed','peak_abs','time_rms','peak_time_s','cycle','phase','held_item'],summary)
    for name in ['load_statistics.csv','load_spectrum.csv','effort_speed_spectrum.csv','load_spectrum.json','result.json','limit_exceedances.csv','data_dictionary.json']:
        source=stage/'reports'/name if (stage/'reports'/name).is_file() else run/'reports'/name
        if source.is_file():shutil.copy2(source,stage/'data'/name)
    plots,limitations=plot_all(run,stage,groups,sections,phases,events,statistics,meta)
    task=read_json(run/'input/task_contract.json',{})
    result=read_json(run/'reports/result.json',{})
    acceptance=result.get('task_acceptance',{})
    intervals = np.concatenate([np.diff(g['time_s']) for g in groups.values()]) if groups else np.array([])
    positive = intervals[intervals > 0]
    sample_note = ('记录时间间隔中位数 '+f'{np.median(positive):.6g}'+' s。') if len(positive) else '采样间隔不可确定。'
    def text(v):return escape('—' if v is None or v=='' else f'{v:.6g}' if isinstance(v,(float,int)) else str(v))
    def img(key):
        if key not in plots:return '<p class="muted">本次没有该项已记录数据或汇总图。</p>'
        entry=plots[key];data=base64.b64encode((stage/entry['file']).read_bytes()).decode()
        return '<figure><h3>'+escape(entry['title'])+'</h3><img loading="lazy" alt="'+escape(entry['title'],quote=True)+'" src="data:image/png;base64,'+data+'"></figure>'
    files=['data/joints.csv','data/joint_loads.csv','data/joint_summary.csv','data/load_statistics.csv','data/load_spectrum.csv','data/effort_speed_spectrum.csv','data/metadata.json','data/result.json','data/load_spectrum.json','data/data_dictionary.json','data/limit_exceedances.csv','reports/video.json',index['wide_csv']]
    files += [m[k] for m in index['modules'] for k in ['state_csv','actuator_csv'] if m.get(k)]
    # Link only existing, local artifacts. Report image contents are embedded for offline use.
    def link(file,label=None,prefix=''):
        return '<a href="'+escape(prefix+quote(file,safe='/'),quote=True)+'">'+escape(label or file)+'</a>'
    def html(prefix):
        head='''<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><meta http-equiv="Content-Security-Policy" content="default-src 'none'; img-src data: 'self'; media-src 'self'; style-src 'unsafe-inline'; base-uri 'none'; form-action 'none'"><title>机械臂载荷谱与仿真评审</title><style>body{margin:0 auto;max-width:1120px;padding:36px 5%;font:16px/1.65 "Noto Sans CJK SC","Microsoft YaHei",sans-serif;color:#20373b;background:#f8faf9}a{color:#125d70}h1{font-size:32px;line-height:1.3}h2{border-top:1px solid #c8d6d5;padding-top:24px;margin-top:35px}h3{margin:0;padding:13px 15px 0;font-size:17px}nav{display:flex;flex-wrap:wrap;gap:14px}figure,details,.status{margin:14px 0;background:white;border:1px solid #d6e0df;border-radius:8px}figure img,video{width:100%;height:auto;display:block}details,.status{padding:12px 16px}summary{cursor:pointer;font-weight:bold}.scroll{overflow:auto}table{border-collapse:collapse;font-size:14px;width:100%;background:white}th,td{text-align:right;padding:8px;border-bottom:1px solid #dce5e4}th{background:#e5efee}video{max-width:800px}.photos{display:flex;gap:10px}.photos img{width:100%}.photos a{width:50%}li{margin:5px 0}.muted{color:#496365}pre{white-space:pre-wrap;overflow-wrap:anywhere}.fail{border-color:#b44b46;background:#fff3ef}.metrics{display:flex;gap:16px;flex-wrap:wrap}.metric{background:#e5efee;border-radius:8px;padding:10px 18px}.metric strong{display:block;font-size:23px}@media(max-width:600px){body{padding:20px 4%}h1{font-size:25px}}</style></head><body>'''
        passed=result.get('status')=='passed'
        out=[head,'<h1>机械臂载荷谱与场景仿真</h1><p>'+escape(task.get('task_description','未记录任务描述'))+'</p>',
             '<p class="muted">运行编号 '+escape(run.name)+'。'+sample_note+'完整数据保留全部记录样本；图形按分桶极值抽样，峰值来自全采样，RMS 来自时间加权统计。</p>',
             '<div class="status'+('' if passed else ' fail')+'"><strong>任务：'+text(result.get('status','未记录'))+'</strong> · 独立物品验收：'+text(acceptance.get('status','不适用/未记录'))+' · 机械臂碰撞检查：'+text(result.get('collision',{}).get('status','未记录'))+' · 默认夹爪检查：'+text(result.get('gripper_collision',{}).get('status','未记录'))+'<br>结束原因：'+text(result.get('reason'))+'。导出状态：'+text(index['status'])+'；导出成功不等于任务成功。</div>',
             '<div class="metrics">'+''.join('<div class="metric">'+label+'<strong>'+text(value)+'</strong></div>' for label,value in [('实际时长 / s',result.get('duration_s')),('关节/接口',len(index['modules'])),('状态帧',index['frames']),('动态物品',acceptance.get('object_count'))])+'</div>',
             '<nav>'+''.join('<a href="#'+key+'">'+label+'</a>' for key,label in [('summary','载荷总览'),('spectra','载荷谱'),('time','运动曲线'),('interfaces','接口六维载荷'),('replay','仿真回放'),('data','原始数据')])+'</nav>',
             '<h2 id="summary">全关节载荷总览</h2><div class="scroll"><table><tr><th>关节</th><th>单位</th><th>峰值处有符号输出</th><th>绝对峰值</th><th>时间 RMS</th><th>峰值时刻 / s</th><th>物品（夹持中）</th><th>阶段</th></tr>']
        for row in summary:
            out.append('<tr>'+''.join('<td>'+text(row[k])+'</td>' for k in ['joint','effort_unit','peak_signed','peak_abs','time_rms','peak_time_s','held_item','phase'])+'</tr>')
        out+=['</table></div><p>旋转轴为 N·m，移动轴为 N。峰值保留方向；“物品”仅依据实际夹持事件关联，未夹持时留空。固定接口不伪造驱动输出。上游覆盖：'+text(index['source_coverage'].get('status','未核验'))+'。</p>',
              '<h2 id="spectra">驱动载荷谱</h2><p>驻留谱按实际采样间隔累计，表示本次工况的时间分布，不等同于雨流循环谱或寿命验收。</p>',img('effort_spectrum'),img('effort_speed'),img('phase_rms'),
              '<h2 id="time">关节运动与动力学曲线</h2><p>每轴独立纵坐标；竖虚线为已记录的抓取事件。琥珀文字注明已提供的限值，限值落在当前纵轴范围内时绘虚线，避免小载荷曲线被压平；未提供的限值不推测。越限判定见完整采样的 limit_exceedances.csv。</p>']
        out += [img(k) for k in ['effort','angle','speed','acceleration','power']]
        out+=['<h2 id="interfaces">关节接口六维载荷</h2><p>力 N、力矩 N·m；瞬时测点坐标系、测点原点和符号约定见 metadata.json。接口载荷与驱动输出分别记录，不代表轴承内部载荷分配。</p>']
        for m in index['modules']:
            name=m['joint'];out.append('<details data-joint="'+escape(name,quote=True)+'"><summary>'+escape(name)+' · 接口时序、驻留谱与完整状态</summary>'+link(m['state_csv'],'本关节完整状态 CSV',prefix))
            out += [img(name+'_wrench'),img(name+'_spectrum')]
            out.append('<details><summary>独立运动/接口曲线与限值</summary>')
            for c in m['charts']:
                data=base64.b64encode((run/c['svg']).read_bytes()).decode()
                out.append('<figure><img loading="lazy" alt="'+escape(name+' '+c['signal'],quote=True)+'" src="data:image/svg+xml;base64,'+data+'"></figure>')
            out.append('</details></details>')
        out+=['<h2 id="replay">仿真回放</h2>']
        media=[]
        for f in sorted((run/'media').glob('*')) if (run/'media').is_dir() else []:
            if f.name in ['simulation.mp4','initial.png','transfer.png','final.png'] and index.get('video',{}).get('status')!='exported':
                continue
            if f.suffix.lower() in ['.mp4','.webm'] and f.is_file() and f.resolve().is_relative_to(run):
                media.append('media/'+f.name)
                out.append('<video controls preload="metadata" src="'+escape(prefix+quote(media[-1],safe='/'),quote=True)+'"></video>' if f.suffix.lower() in ['.mp4','.webm'] else '<figure><img loading="lazy" src="'+escape(prefix+quote(media[-1],safe='/'),quote=True)+'" alt="实际运行回放截图"></figure>')
        video=index.get('video',{})
        if video.get('status')=='exported':
            out.append('<p>'+link(video['path'],'下载仿真 MP4 视频',prefix)+' · 基于实测姿态记录，正常速度回放；包含默认夹爪，不重新计算物理。</p>')
        else:
            out.append('<p class="muted">视频未生成：'+text(video.get('reason','没有实测姿态记录'))+'。网页三维回放仍可查看；补齐渲染/编码依赖后可重新整理已有记录。</p>')
        out+=['<h2 id="data">原始数据与统计</h2><ul>']
        out+=['<li>'+link(f,prefix=prefix)+'</li>' for f in files if (stage/f).is_file() or (run/f).is_file()]
        out.append('</ul><p>本 HTML 的曲线已嵌入，可单文件离线查看。完整 CSV、视频和截图链接需保留目录并解压后使用。CSV 保留全部样本，缺测留空。</p>')
        for title,value in [('实际采用的假设',task.get('assumptions',[])),('任务与独立验收证据',result),('单位、坐标与采样语义',meta),('来源 SHA-256',index['sources_sha256']),('报告范围与缺项',limitations)]:
            out.append('<details><summary>'+title+'</summary><pre>'+escape(json.dumps(value,ensure_ascii=False,indent=2))+'</pre></details>')
        return '\n'.join(out+['</body></html>'])
    (stage/'index.html').write_text(html(''),encoding='utf-8')
    (stage/'reports/report.html').write_text(html('../'),encoding='utf-8')
    return dict(format='load_review',version=VERSION,entry='index.html',html='reports/report.html',
                summary_csv='data/joint_summary.csv',figures=[v['file'] for v in plots.values()],
                status='partial' if limitations else 'exported',limitations=limitations)
