import json,os
import omni.kit.app,omni.usd,omni.timeline
assert os.getpid()==30940
ctx=omni.usd.get_context()
assert '/fusion_portable_final/' in ctx.get_stage().GetRootLayer().identifier
assert omni.timeline.get_timeline_interface().is_stopped()
closed=await ctx.close_stage_async()
print(json.dumps({'pid':os.getpid(),'derived_stage_closed':closed,'action':'authorized_restart_no_asset_save'}))
omni.kit.app.get_app().post_quit()
