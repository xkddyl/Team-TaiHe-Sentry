"""Render local, read-only evidence pages; never connects to a robot or Isaac."""
import argparse
import html
import hashlib
import math
import json
import os
from pathlib import Path
import subprocess
from urllib.parse import quote

ROOT = Path(__file__).resolve().parents[1]


def render(output):
    output = output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    sha = subprocess.check_output(['git', '-C', str(ROOT), 'rev-parse', 'HEAD'], text=True).strip()
    parts = ['<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>V016 实证与整改</title>',
             '<style>body{max-width:1100px;margin:2em auto;font:16px sans-serif;line-height:1.6}img{max-width:100%}table{border-collapse:collapse;width:100%;font-size:14px;overflow-wrap:anywhere}th:nth-child(3),th:nth-child(5){min-width:75px}td,th{border:1px solid #aaa;padding:.4em}.missing{color:#a00}</style>',
             '<h1>V016 实证与整改</h1><p>当前源码 '+sha+'</p><p>历史结果不代表当前系统验收。PB控制器 NOT_TESTED；无运动、无自动播放。</p>']
    resources = [
        ('PHYSICS_EXPERIMENT · 力、摩擦、接触、转动与重复性', 'runs/dynamics_04/comparison.png'),
        ('PHYSICS_EXPERIMENT · 60 Hz 转动超限及完整结果', 'runs/dynamics_04/analysis.json'),
        ('物理协议', 'runs/dynamics_04/protocol.json'),
        ('原始 PhysX 数据', 'runs/dynamics_04/samples.jsonl'),
        ('首次力模式错误的失败记录', 'runs/dynamics_03/analysis.json'),
        ('强制中断恢复回执', 'runs/dynamics_03/restore.xml'),
        ('PHYSICS_EXPERIMENT · 独立刚体自由落体', 'runs/accel_review_02/physics_comparison.png'),
        ('物理实验协议及预定门限', 'runs/accel_review_02/protocol.json'),
        ('物理原始反馈', 'runs/accel_review_02/physical.json'),
        ('当前场景保护回执', 'runs/accel_review_02/protection.json'),
        ('LIVE_STATIC · RMUL 最近一次现场截图', 'runs/skill_usage_20261207/viewport.png'),
        ('静态工程评审及 Skill 使用记录', 'runs/skill_usage_20261207/RESULT.md'),
        ('加速度推导和复现', 'reports/ACCELERATION_REVIEW.md'),
        ('解析和数值加速度', 'runs/accel_review_01/math/sampling.png'),
        ('HISTORICAL_REPLAY · 物理速度积分复算', 'runs/accel_review_01/integration.json'),
        ('历史切场阻塞回执（已由独立内存 Stage 方案解除）', 'runs/accel_review_01/live.json'),
        ('PhysX 轨迹与误差', 'runs/physx_path_20261206/physical_01/analysis/physical_tracking.png'),
        ('连续轨迹对照', 'runs/continuous_trajectory_20261206/comparison/feedback_comparison.png'),
        ('历史静止截图', 'runs/physx_path_20261206/physical_01/trial_0_stopped.png'),
        ('本轮原记录复算', 'runs/audit_remediation_20261206/resumed/feedback_recalculation/feedback_comparison.png'),
        ('PB 标准组件 Action 回执', 'runs/pb_checkpoint_20261206/action_results.log'),
        ('历史插件失败', 'runs/nav_contract_01/exits.txt'),
        ('证据清查', 'runs/audit_remediation_20261206/resumed/inventory/inventory.json'),
        ('停车局部回归，不代表物理停车', 'runs/audit_remediation_20261206/stop_regression.xml')]
    def resource(title, name):
        path = ROOT / name
        parts.append('<h2>'+html.escape(title)+'</h2>')
        if not path.is_file():
            parts.append('<p class="missing">MISSING: '+html.escape(name)+'</p>');return
        url = quote(os.path.relpath(path, output.parent), safe='/')
        parts.append('<p><a href="'+url+'">'+html.escape(name)+'</a></p>')
        if path.suffix == '.png':parts.append('<img alt="'+html.escape(title)+'" src="'+url+'">')
    for title, name in resources:resource(title,name)
    parts.append('<h2>独立通用四舵轮底盘 Isaac 展示入口</h2><p>下列既有独立场景可供人工在 Isaac 中查看。先确认当前场景已保存；本页不打开场景、不启动 timeline、不启动新实例。</p>')
    resource('通用底盘独立实验场景', 'runs/physx_path_20261206/physical_01/course.usda')
    resource('哨兵整车静态场景（外部资产依赖）', 'scenes/Sentry_V015_3_RMUL2027_3V3.usda')
    matrix=json.loads((ROOT/'manifests/V016_INDEPENDENT_REMEDIATION.json').read_text())
    parts.append(replay_panel(ROOT / 'runs/physx_path_20261206/physical_01/samples.jsonl'))
    parts.append('<p>Isaac 静态入口：<code>python3 -m tools.preview_static_model chassis</code> 或 <code>sentry</code>。默认只显示路径；<code>--open</code>要求已有已保存、停止的GUI，拒绝自动播放，不启动新实例。实时静态检查见上方现场回执。</p>')
    for key,title in [('defects','N01—N53 整改'),('acceptance','C01—C13 验收')]:
        parts.append('<h2>'+title+'</h2><table><tr><th>编号</th><th>原始结论</th><th>原证据</th><th>本轮状态</th><th>新增证据</th><th>未满足条件</th></tr>')
        for row in matrix[key]:
            values=[row['id'],row['original_defect_status'],','.join(row['original_evidence_levels']) or '未单列',row['remediation_status'],row['new_evidence_level'] or '无新增', '; '.join(row['unmet_conditions'])]
            parts.append('<tr>'+''.join('<td>'+html.escape(str(v))+'</td>' for v in values)+'</tr>')
        parts.append('</table>')
    parts.append('</html>');output.write_text('\n'.join(parts),encoding='utf-8');print(output)
    return output

def replay_panel(path):
    if not path.is_file():
        return '<h2>历史记录回放</h2><p class="missing">MISSING: samples.jsonl</p>'
    raw=path.read_bytes()
    selected=[r for r in (json.loads(line) for line in raw.splitlines() if line) if r['trial']==0]
    records=[]
    for r in selected[::6]:
        values=[r['sim_s'],*r['position'][:2],*r['reference_position'][:2]]
        if not all(math.isfinite(float(x)) for x in values):raise ValueError('Invalid replay record')
        records.append(values)
    if not records:raise ValueError('No trial 0 records')
    header='<h2 id="replay">历史 PhysX 数据回放 · 独立通用四舵轮底盘</h2><p>来源：'+html.escape(str(path.relative_to(ROOT)))+'；trial 0，每6条显示1条。只在浏览器绘制历史数据，不驱动Isaac，不产生新物理证据。蓝线为实际轨迹，灰线为参考。</p><p>输入SHA256：<code>'+hashlib.sha256(raw).hexdigest()+'</code></p>'
    controls='<canvas id="trajectory" width="900" height="420" style="width:100%;max-width:900px;border:1px solid #aaa"></canvas><p><button id="play" type="button">播放历史记录</button> <button id="pause" type="button">暂停</button> <input aria-label="历史采样位置" id="sample" type="range" min="0" max="'+str(len(records)-1)+'" value="0" style="width:50%"></p><p id="sample_value"></p>'
    script=''';
const canvas=document.getElementById('trajectory'),ctx=canvas.getContext('2d'),slider=document.getElementById('sample');
const xs=recorded.flatMap(r=>[r[1],r[3]]),ys=recorded.flatMap(r=>[r[2],r[4]]);
const minx=Math.min(...xs),maxx=Math.max(...xs),miny=Math.min(...ys),maxy=Math.max(...ys);
const scale=Math.min(800/Math.max(maxx-minx,.1),320/Math.max(maxy-miny,.1));
const xy=(x,y)=>[50+(x-minx)*scale,370-(y-miny)*scale];
function draw(){ctx.clearRect(0,0,900,420);for(const [offset,color] of [[3,'#aaa'],[1,'#1670bc']]){ctx.beginPath();recorded.forEach((r,i)=>{const p=xy(r[offset],r[offset+1]);if(i)ctx.lineTo(...p);else ctx.moveTo(...p)});ctx.strokeStyle=color;ctx.lineWidth=2;ctx.stroke()}
const r=recorded[Number(slider.value)],p=xy(r[1],r[2]);ctx.fillStyle='#c33';ctx.beginPath();ctx.arc(...p,6,0,Math.PI*2);ctx.fill();document.getElementById('sample_value').textContent='记录仿真时刻 '+r[0].toFixed(3)+' s；位置 ('+r[1].toFixed(3)+', '+r[2].toFixed(3)+') m；参考误差 '+Math.hypot(r[1]-r[3],r[2]-r[4]).toFixed(4)+' m';}
let timer=null;slider.oninput=draw;document.getElementById('pause').onclick=()=>{clearInterval(timer);timer=null};document.getElementById('play').onclick=()=>{if(timer)return;timer=setInterval(()=>{if(+slider.value>=recorded.length-1){clearInterval(timer);timer=null;return}slider.value=+slider.value+1;draw()},100)};draw();</script>'''
    return header+controls+'<script>const recorded='+json.dumps(records,allow_nan=False)+script

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'runs/current_results/index.html')
    render(parser.parse_args().output)
