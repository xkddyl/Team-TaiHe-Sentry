"""Stop the current V014 timeline."""

import isaacsim.core.experimental.utils.app as app_utils
import omni.timeline


timeline = omni.timeline.get_timeline_interface()
timeline.stop()
await app_utils.update_app_async(steps=8)
print(f"TIMELINE_PLAYING={timeline.is_playing()}")
