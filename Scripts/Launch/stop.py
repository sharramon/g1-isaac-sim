"""Stop scene input, robot control, and physics from the Script Editor."""

import sys
import carb
import omni.timeline

main = sys.modules.get("main")
if main is not None and hasattr(main, "stop_main"):
    main.stop_main()
else:
    omni.timeline.get_timeline_interface().stop()

carb.log_warn("G1 stopped")
