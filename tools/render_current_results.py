"""Render local, read-only evidence pages; never connects to a robot or Isaac."""
import argparse
import html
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
             '<style>body{max-width:1100px;margin:2em auto;font:16px sans-serif;line-height:1.6}img{max-width:100%}table{border-collapse:collapse}td,th{border:1px solid #aaa;padding:.4em}.missing{color:#a00}</style>',
             '<h1>V016 实证与整改</h1><p>当前源码 '+sha+'</p><p>历史结果不代表当前系统验收。PB控制器 NOT_TESTED；无运动、无自动播放。</p>']
    resources = [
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
    for key,title in [('defects','N01—N53 整改'),('acceptance','C01—C13 验收')]:
        parts.append('<h2>'+title+'</h2><table><tr><th>编号</th><th>原始结论</th><th>原证据</th><th>本轮状态</th><th>新增证据</th><th>未满足条件</th></tr>')
        for row in matrix[key]:
            values=[row['id'],row['original_defect_status'],','.join(row['original_evidence_levels']) or '未单列',row['remediation_status'],row['new_evidence_level'] or '无新增', '; '.join(row['unmet_conditions'])]
            parts.append('<tr>'+''.join('<td>'+html.escape(str(v))+'</td>' for v in values)+'</tr>')
        parts.append('</table>')
    parts.append('</html>');output.write_text('\n'.join(parts),encoding='utf-8');print(output)
    return output

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'runs/current_results/index.html')
    render(parser.parse_args().output)
