"""Make a standalone Chinese HTML report from analyze_joint_sweep.py output."""
from argparse import ArgumentParser
from datetime import datetime, timedelta, timezone
from html import escape
import json
import math
from pathlib import Path

LEGS = {'FR': '右前', 'FL': '左前', 'RR': '右后', 'RL': '左后'}
JOINTS = {'hip': '髋', 'thigh': '大腿', 'calf': '小腿'}


def num(v):
    return type(v) in (float, int) and math.isfinite(v)


def val(v):
    return f'{v:.2f}°' if num(v) else '—'


def pair(a, b):
    return f'{val(a)} ～ {val(b)}' if num(a) and num(b) else '—'


def text(value):
    return escape(str(value), quote=True)


def clock(value):
    if not value:
        return '—'
    try:
        dt = datetime.fromisoformat(value.replace('Z', '+00:00'))
        if dt.tzinfo:
            return dt.astimezone(timezone(timedelta(hours=8))).strftime('%Y-%m-%d %H:%M:%S')
    except (TypeError, ValueError):
        pass
    return text(value)


def chart_scale(angles):
    vals = [v for v in angles if num(v)] + [0]
    lo, hi = min(vals), max(vals)
    desired = max(1., (hi-lo)/6.)
    power = 10. ** math.floor(math.log10(desired))
    step = power * next(k for k in (1, 2, 3, 5, 10) if desired <= k*power)
    a, b = math.floor(lo/step), math.ceil(hi/step)
    return a*step, max(a+1,b)*step, step


def chart(limit_lo, limit_hi, seen_lo, seen_hi, bounds, label, issues):
    w, pad = 310, 20
    a, b, step = bounds
    x = lambda v: pad+(w-2*pad)*(v-a)/(b-a)
    parts = [f'<svg viewBox="0 0 {w} 65" role="img" aria-label="{text(label)}。模型 {pair(limit_lo,limit_hi)}。观测 {pair(seen_lo,seen_hi)}">',
             '<title>上轨为 URDF 关节范围，下轨为本次观测估算的端点</title>']
    for i in range(round((b-a)/step)+1):
        v = a + i*step
        parts.append(f'<path class="tick" d="M{x(v):.2f} 3v38"/><text class="axis" x="{x(v):.2f}" y="57">{v:g}°</text>')
    def line(l, h, y, style):
        parts.append(f'<line x1="{x(l):.2f}" x2="{x(h):.2f}" y1="{y}" y2="{y}" class="{style}"/>')
    if num(limit_lo) and num(limit_hi):
        line(limit_lo, limit_hi, 12, 'lim')
    if num(seen_lo) and num(seen_hi):
        line(seen_lo, seen_hi, 31, 'uncertain' if issues else 'obs')
        if num(limit_lo) and seen_lo < limit_lo:
            line(seen_lo, min(limit_lo, seen_hi), 31, 'out')
        if num(limit_hi) and seen_hi > limit_hi:
            line(max(limit_hi,seen_lo), seen_hi, 31, 'out')
        for v in {seen_lo, seen_hi}:
            out = (num(limit_lo) and v < limit_lo) or (num(limit_hi) and v > limit_hi)
            c = '#ab4a1c' if out else '#694e80' if issues else '#0d7966'
            parts.append(f'<circle cx="{x(v):.2f}" cy="31" r="3" fill="{c}"/>')
    parts.append('</svg>')
    return ''.join(parts)


CSS = """
:root{color-scheme:light;font:15px/1.5 system-ui,"Microsoft YaHei",sans-serif;color:#203d38;background:#f2f5f1}
*{box-sizing:border-box}body{margin:0}header{background:#173c37;color:#fff}header>div,main{max-width:1240px;margin:auto;padding:26px clamp(14px,3vw,40px)}h1{font-size:clamp(25px,3vw,38px);line-height:1.15;margin:8px 0 10px}header small{letter-spacing:.1em;color:#abe0cf}header p{color:#d2e4dc;margin:2px 0}h2{font-size:21px;margin:0}p{margin:8px 0}.stats{display:flex;flex-wrap:wrap;gap:10px}.stats div,.panel{background:white;border:1px solid #cfdbd3;border-radius:12px}.stats div{padding:14px 18px;min-width:135px;flex:1}.stats small{color:#46655d}.stats strong{display:block;font-size:26px}.panel{margin-top:16px;padding:18px}.guide{background:#e9f1ed}.panel h2 span{font-size:14px;color:#526c62;font-weight:normal}.key{display:inline-block;margin-right:14px;font-size:13px}.key i{display:inline-block;width:18px;border-top:5px solid;vertical-align:middle;margin-right:5px}.scroller{overflow:auto}table{border-collapse:collapse;width:100%;margin-top:10px;text-align:left;font-size:14px}td,th{padding:9px 8px;border-top:1px solid #deebe2;vertical-align:middle}thead th{font-size:12px;font-weight:650;color:#47655d;background:#f0f5f0}.leg{white-space:nowrap}.leg small,.sub{display:block;color:#536d63;font-size:12px}.range{font-variant-numeric:tabular-nums;white-space:nowrap}.plot{min-width:235px;width:30%}.plot svg{display:block;width:100%;min-width:230px;max-width:390px}.tick{stroke:#d9e4dc;stroke-width:.8}.axis{text-anchor:middle;fill:#587266;font:10px Arial,sans-serif}.lim,.obs,.out,.uncertain{stroke-linecap:round}.lim{stroke:#b5c2b8;stroke-width:7}.obs{stroke:#0d7966;stroke-width:4}.out{stroke:#ad4a1a;stroke-width:4}.uncertain{stroke:#695280;stroke-width:4}.caution{color:#934115}.bad{color:#694e80}.reason{font-size:13px}.notes{padding-left:20px}a{color:#176654}.scope{margin:9px 0;color:#546e65;font-size:13px}
@media print{body{background:white}.stats,.panel,header{break-inside:avoid}header{background:white;color:#173c37}header small,header p{color:#465d54}.panel{padding:9px}.plot{min-width:0}.plot svg{min-width:155px}main,header>div{padding:9px}td,th{padding:3px;font-size:10px}.panel{border-radius:0}}
"""


def page(title, start, end, axes, notes, stamp, snapshot_count, links=''):
    """Render already-normalised values (all angles in degrees)."""
    def count(test):
        return sum(test(r) for r in axes)
    def outside(r):
        return num(r['low_by']) and r['low_by'] > 0 or num(r['high_by']) and r['high_by'] > 0
    n_raw = count(lambda r: r['n'] > 0)
    n_out = count(outside)
    n_span = count(lambda r: num(r['wide_by']) and r['wide_by'] > 0)
    bounds = chart_scale([r[key] for r in axes for key in ('ll','ul','lo','hi')])
    parts = ['<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">',
             '<title>V67 关节手动扫动记录</title><style>',CSS,'</style></head><body><header><div>',
             '<small>V67 &nbsp;/&nbsp; RK3588 &nbsp;/&nbsp; 只读观测</small><h1>关节扫动范围与 URDF 对照</h1>',
             f'<p>{text(title)}</p><p>北京时间　{clock(start)} ～ {clock(end)}</p>',
             '</div></header><main><section class="stats">']
    for k,v in (('获得独立角度帧的关节',f'{n_raw} / 12'),('可比较且端点越界',str(n_out)),
                ('连续片段跨度超出（含仅片段）',str(n_span)),('快照数',str(snapshot_count))):
        parts.append(f'<div><small>{text(k)}</small><strong>{text(v)}</strong></div>')
    naming = lambda r: LEGS[r['leg']]+JOINTS[r['joint']]
    priority = '、'.join(naming(r)+'（+'+val(r['wide_by'])+('，仅连续片段' if r['partial'] else '')+'）'
                        for r in axes if num(r['wide_by']) and r['wide_by']>0)
    offset = '、'.join(naming(r) for r in axes if r['evidence']=='fits_width_but_shifted')
    parts.extend(['</section><section class="panel guide"><h2>本次复核顺序</h2>',
         '<p><strong>连续跨度超出：</strong>'+text(priority or '尚无此项证据')+'。同一连续片段内，翻转方向或平移零点都不能消除跨度差额。优先核对传动比和编码器连续性，再复核模型限位。</p>',
         '<p><strong>跨度能放入模型，但观测端点越界：</strong>'+text(offset or '尚无此项证据')+'。先核对正方向和参考零位。</p>',
         '<p>原始角来自电机输出轴。下方的关节范围由原始角、参考摆位、方向假设和传动比换算。比较时保留编码器圈数。每轴的最小和最大值可以出现在不同时刻。</p>',
         '<p>手动扫动没有覆盖的角度仍可能可达，范围较窄不能用来缩小限位。仅连续片段可用时会标出片段时间；没有可比较片段时下轨留空。</p>',
         '<p><span class="key"><i style="color:#b5c2b8"></i>URDF</span><span class="key"><i style="color:#0d7966"></i>观测</span>',
         '<span class="key"><i style="color:#ad4a1a"></i>超出 URDF</span><span class="key"><i style="color:#695280"></i>质量提示</span></p></section>'])
    for leg,legname in LEGS.items():
        group = [r for r in axes if r['leg']==leg]
        parts.append(f'<section class="panel"><h2>{legname} {leg} <span>　{text(group[0]["port"])}</span></h2>')
        parts.append('<div class="scroller"><table><thead><tr><th>关节</th><th>关节角度分布</th><th>观测关节角 / URDF</th><th>原始输出轴角</th><th>与模型比较</th><th>独立帧</th></tr></thead><tbody>')
        for r in group:
            label = JOINTS[r['joint']]
            comparison=[]
            if num(r['low_by']) and r['low_by']>0:
                comparison.append('低于下限 '+val(r['low_by']))
            if num(r['high_by']) and r['high_by']>0:
                comparison.append('高于上限 '+val(r['high_by']))
            wording='，'.join(comparison) if comparison else '未观察到越界' if num(r['lo']) and num(r['hi']) else '不足以比较'
            parts.append(f'<tr><th class="leg">{label}<small>ID {text(r["id"])}</small></th><td class="plot">')
            parts.append(chart(r['ll'],r['ul'],r['lo'],r['hi'],bounds,legname+label,bool(r['issues'])))
            subset=('<small class="sub bad">仅连续片段，跨度 '+val(r['hi']-r['lo'])+'</small>') if r['partial'] else ''
            parts.extend(['</td>',f'<td class="range">{pair(r["lo"],r["hi"])}{subset}<small class="sub">URDF　{pair(r["ll"],r["ul"])}</small></td>',
                    f'<td class="range">{pair(r["raw_lo"],r["raw_hi"])}<small class="sub">方向 {text(r["sign"])}　外传动比 {text(r["ratio"])}</small></td>',
                    '<td class="reason"><span class="'+('caution' if comparison else '')+'">'+text(wording)+'</span>'])
            if r['issues']:
                parts.append('<small class="sub bad">'+text(' · '.join(r['issues']))+'</small>')
            if num(r['wide_by']) and r['wide_by']>0:
                parts.append('<strong class="sub caution">同段跨度超出 '+val(r['wide_by'])+'</strong>')
            elif r['evidence']=='width_exceeds_only_across_segments':
                parts.append('<small class="sub bad">仅跨连续片段拼接后的跨度超出，需复测</small>')
            elif comparison:
                parts.append('<small class="sub">跨度未超出，先核对零位和方向</small>')
            parts.append(f'</td><td>{r["n"]}</td></tr>')
            if r['partial']:
                parts.append(f'<tr><td colspan="6" class="reason bad">仅使用 {clock(r["seg_start"])} ～ {clock(r["seg_end"])} 的 {text(r["seg_n"])} 帧估算关节范围。'
                             '整程原始角保留在原始数据和表格中，跨断线的两端不合并成可用行程。</td></tr>')
        parts.append('</tbody></table></div></section>')
    if notes or links:
        parts.append('<section class="panel"><h2>记录说明</h2><ul class="notes">'+
                     ''.join('<li>'+text(n)+'</li>' for n in notes)+'</ul>'+links+'</section>')
    parts.append(f'<p class="scope">离线分析文件 · {text(stamp)} · 不连接实机，不更改 URDF 或电机参数。</p></main></body></html>')
    return ''.join(parts)


QUALITY = {'sequence_reset':'序号回退', 'jump_180deg':'相邻角差至少 180°', 'ambiguous_reference_turn':'参考圈数待核',
           'duplicate_identity':'接线记录重复', 'conflicting_same_frame':'同帧数据冲突', 'bad_identity':'接线不匹配',
           'gap_over_1s':'帧间断超过 1 秒', 'missing':'缺少记录', 'malformed_snapshot':'快照无效',
           'expired':'过期样本已跳过', 'invalid':'无效样本已跳过', 'no_new_data':'有快照无新读数'}


def capture_state(status, interim=False):
    prefix='阶段报告 · ' if interim else ''
    if not status: return prefix+'记录状态未知，未确认各关节摆动是否完成。'
    if status.get('status')=='recording':
        return prefix+'生成本文件时仍在采集。下方只包含所列时间内已有的读数。'
    stop=status.get('stop_reason')
    if stop=='operator_stop':
        if status.get('operator_confirmed_four_legs_finished') is True:
            return prefix+'操作者已确认四条腿摆动结束。此确认不等于各关节已到达机械止挡。'
        return prefix+'采集已手动结束。各关节是否覆盖两端仍需实物核对。'
    if stop=='duration_limit': return prefix+'达到记录时长后已结束，未确认各关节是否摆动完成。'
    return prefix+'采集已中断或状态待核，未确认各关节是否摆动完成。'


def render(data, links='', status=None, interim=False):
    if data.get('schema') != 'v67-manual-sweep-analysis/v1':
        raise ValueError('Unrecognised sweep summary schema')
    axes, found = [], set()
    for row in data['joints']:
        key = (row['leg'], row['joint'])
        if key in found or key[0] not in LEGS or key[1] not in JOINTS:
            raise ValueError(f'Unexpected axis {key!r}')
        found.add(key)
        n = int(row['fresh_frames'])
        if n<0: raise ValueError('Negative frame count')
        obs = row['assumed_model'] or {}
        usable = row['eligible_for_provisional_comparison'] is True and num(obs.get('min_deg')) and num(obs.get('max_deg'))
        partial=False
        seg=row.get('best_clean_segment') or {}
        alt=row.get('best_clean_segment_model') or {}
        if (not usable and row.get('evidence_class')=='clean_segment_width_exceeds_urdf_full_run_uncertain'
                and alt.get('geometry_branch_valid') is True and num(alt.get('min_deg')) and num(alt.get('max_deg'))):
            obs,usable,partial=alt,True,True
        lo, hi = (obs['min_deg'], obs['max_deg']) if usable else (None,None)
        ll,ul = (row['urdf_min_deg'],row['urdf_max_deg'])
        if not num(ll) or not num(ul) or ul < ll:
            raise ValueError(f'Invalid URDF interval for {key!r}')
        by = [max(0., ll-lo),max(0., hi-ul)] if usable else [None,None]
        by = [0. if num(x) and x<1e-6 else x for x in by]
        segspan = row.get('largest_contiguous_joint_span_deg')
        diff = (segspan-(ul-ll)) if row.get('continuous_width_exceeds_urdf') is True and num(segspan) else None
        q = row.get('quality_counts') or {}
        issues = [name for k,name in QUALITY.items() if q.get(k,0)>0]
        if n>=2 and num(row.get('observed_joint_span_deg')) and row['observed_joint_span_deg']<1:
            issues.append('观测跨度小于 1°，未见明显摆动')
        if not usable and not n: issues.insert(0,'无有效新帧')
        elif not usable and n==1: issues.insert(0,'只有一帧')
        elif not usable: issues.insert(0,'角度连续性或几何分支待核')
        raw = row['raw_deg'] or {}
        axes.append(dict(leg=key[0],joint=key[1],port=row['port'],id=row['id'],n=n,sign=f'{row["sign"]:+d}',ratio=f'{row["ratio"]:g}',
                         raw_lo=raw.get('min'),raw_hi=raw.get('max'),ll=ll,ul=ul,lo=lo,hi=hi,
                         low_by=by[0],high_by=by[1],wide_by=diff,issues=issues,evidence=row.get('evidence_class',''),
                         partial=partial,seg_start=seg.get('first_utc'),seg_end=seg.get('last_utc'),seg_n=seg.get('n')))
    if len(found)!=12: raise ValueError('Expected 12 distinct axes')
    axes.sort(key=lambda r:(tuple(LEGS).index(r['leg']),tuple(JOINTS).index(r['joint'])))
    notes = [data['method'], data['limitations'], '原始角保留圈数。方向符号和外传动比在每行列明。']
    return page(capture_state(status,interim), data.get('first_snapshot_utc'),data.get('last_snapshot_utc'),
                axes,notes,'V67',data['counts'].get('snapshots',0),links)


def main():
    ap = ArgumentParser(description=__doc__)
    ap.add_argument('summary',type=Path)
    ap.add_argument('-o','--output',type=Path)
    a=ap.parse_args()
    dest = a.output or a.summary.with_name('joint_sweep_report.html')
    links=''
    if dest.parent.absolute()==a.summary.parent.absolute():
        links='<p><a href="'+text(a.summary.name)+'">分析 JSON</a>'
        if a.summary.with_name('joint_sweep_ranges.csv').is_file():
            links+='　<a href="joint_sweep_ranges.csv">下载完整数据表 CSV</a>'
        links+='</p>'
    status=None
    for folder in (a.summary.parent,a.summary.parent.parent):
        path=folder/'status.json'
        if path.is_file():
            status=json.loads(path.read_bytes())
            confirmed=folder/'operator_confirmation.json'
            if confirmed.is_file():
                status['operator_confirmed_four_legs_finished']=json.loads(confirmed.read_bytes()).get('operator_confirmed_four_legs_finished') is True
            break
    html=render(json.loads(a.summary.read_bytes()),links,status,a.summary.parent.name=='interim')
    tmp=dest.with_suffix(dest.suffix+'.tmp')
    tmp.write_bytes(html.encode('utf-8'))
    tmp.replace(dest)
    print(dest)


if __name__=='__main__':
    main()
