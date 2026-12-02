# Out-of-tree uORB messages in this repo.
# PX4 includes this file when built with EXTERNAL_MODULES_LOCATION=<repo root>
# (see PX4-Autopilot/msg/CMakeLists.txt). Names must not clash with PX4's messages.
set(config_msg_list_external
	GnssSpoofStatus.msg
	PARENT_SCOPE
	)
