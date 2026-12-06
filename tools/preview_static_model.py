"""Explicit static-stage entry for an existing authenticated Isaac session.

Default prints a path. --open changes only a stopped, saved scene and never
starts timeline. It cannot start an Isaac process or a robot control chain.
"""
import argparse
import json
from pathlib import Path
from tools.gui_link import load_token, remote
ROOT=Path(__file__).resolve().parents[1]
SCENES={
    'chassis': 'runs/physx_path_20261206/physical_01/course.usda',
    'sentry': 'runs/usd_session_20261206/assets/fusion_portable_tf_fixed/assets/1b3a7f2516f131ff890a04b5d2230fe50ce67f0909d12020df2df4b02d9d3e75/Sentry_V015_3_RMUL2027_3V3.usda',
}


def code_for(path):
    return f'''import omni.usd, omni.timeline, carb.settings, os, json
ctx=omni.usd.get_context()
tl=omni.timeline.get_timeline_interface()
if not tl.is_stopped():
    raise RuntimeError("Static preview requires a stopped timeline")
stage=ctx.get_stage()
if stage and (stage.GetRootLayer().dirty or stage.GetSessionLayer().dirty):
    raise RuntimeError("Current stage has unsaved edits; save manually first")
settings=carb.settings.get_settings()
if settings.get("/app/player/playSimulations"):
    raise RuntimeError("Automatic playback is enabled; disable it manually before static preview")
result=await ctx.open_stage_async({str(path)!r})
if not result[0]:
    raise RuntimeError("Stage open failed: " + str(result))
if not tl.is_stopped():
    tl.stop()
    raise RuntimeError("Unexpected playback stopped; static-only contract failed")
print(json.dumps({{"pid":os.getpid(),"stage":ctx.get_stage_url(),"timeline":"STOPPED","scope":"static preview, not a physical experiment"}}))
'''

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model',choices=SCENES)
    parser.add_argument('--open',action='store_true',help='Explicitly switch a stopped saved GUI stage; never launches Isaac')
    args=parser.parse_args();path=ROOT/SCENES[args.model]
    if not path.is_file():parser.exit(2,'MISSING static scene: '+str(path)+'\n')
    if not args.open:print(json.dumps({'model':args.model,'scene':str(path),'action':'No GUI change; use --open only for an existing saved/stopped instance'},ensure_ascii=False))
    else:
        token,_=load_token();print(json.dumps(remote({'code':code_for(path)},token,timeout=60),ensure_ascii=False))
