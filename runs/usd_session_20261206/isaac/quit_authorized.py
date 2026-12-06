import json,os
import omni.kit.app,omni.usd,omni.timeline
assert os.getpid()==30940
assert '/fusion_portable_final/' in omni.usd.get_context().get_stage().GetRootLayer().identifier
assert omni.timeline.get_timeline_interface().is_stopped()
print(json.dumps({'pid':os.getpid(),'action':'user_authorized_normal_exit','scene':'reproducible_derived_Sentry'}))
omni.kit.app.get_app().post_quit()
