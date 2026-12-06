import json, os
import omni.usd, omni.timeline
from pxr import Usd, UsdUtils, Sdf
ctx = omni.usd.get_context()
active = ctx.get_stage()
timeline = omni.timeline.get_timeline_interface()
def snapshot():
    return {'root': active.GetRootLayer().identifier, 'root_text': active.GetRootLayer().ExportToString(), 'session_text': active.GetSessionLayer().ExportToString(), 'playing': timeline.is_playing(), 'stopped': timeline.is_stopped(), 'time': timeline.get_current_time()}
before = snapshot()
entry = '/home/xkddyl/RoboMaster/Taihe-sentry/sentry/runs/usd_session_20261206/assets/fusion_portable/assets/1b3a7f2516f131ff890a04b5d2230fe50ce67f0909d12020df2df4b02d9d3e75/Sentry_V015_3_RMUL2027_3V3.usda'
secondary = Usd.Stage.Open(entry, load=Usd.Stage.LoadAll)
layers, assets, unresolved = UsdUtils.ComputeAllDependencies(Sdf.AssetPath(entry))
result = {'pid': os.getpid(), 'entry': entry, 'usd_version': Usd.GetVersion(), 'stage_loaded': bool(secondary), 'composition_errors': [str(x) for x in secondary.GetCompositionErrors()], 'layer_count': len(layers), 'asset_count':len(assets), 'unresolved': list(unresolved), 'prim_count': len(list(secondary.TraverseAll())), 'prims': [{'path':str(p.GetPath()),'type':p.GetTypeName()} for p in secondary.TraverseAll()], 'active_context_unchanged': ctx.get_stage() is active and before == snapshot(), 'scope':'Secondary Usd.Stage composition inside existing Kit process; no GUI stage replacement, rendering, timeline advancement or sensor execution.'}
print(json.dumps(result))
