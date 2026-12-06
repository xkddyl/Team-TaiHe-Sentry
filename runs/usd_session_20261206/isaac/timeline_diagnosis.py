import json, os
import omni.usd,omni.timeline,omni.kit.app
s=omni.usd.get_context().get_stage();t=omni.timeline.get_timeline_interface()
t.stop()
for _ in range(3): await omni.kit.app.get_app().next_update_async()
print(json.dumps({'pid':os.getpid(),'stopped':t.is_stopped(),'playing':t.is_playing(),'current':t.get_current_time(),'start':t.get_start_time(),'end':t.get_end_time(),'looping':t.is_looping(),'stage_start':s.GetStartTimeCode(),'stage_end':s.GetEndTimeCode(),'tcps':s.GetTimeCodesPerSecond(),'authored_time_range':s.HasAuthoredTimeCodeRange()}))
