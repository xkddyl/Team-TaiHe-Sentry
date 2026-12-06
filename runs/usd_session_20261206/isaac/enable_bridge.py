import json, os
import omni.kit.app, omni.timeline
assert os.getpid()==30940 and omni.timeline.get_timeline_interface().is_stopped()
m=omni.kit.app.get_app().get_extension_manager()
before=m.is_extension_enabled('isaacsim.ros2.bridge')
m.set_extension_enabled_immediate('isaacsim.ros2.bridge',True)
print(json.dumps({'pid':os.getpid(),'bridge_before':before,'bridge_after':m.is_extension_enabled('isaacsim.ros2.bridge'),'timeline_stopped':omni.timeline.get_timeline_interface().is_stopped()}))
