# Out-of-tree PX4 modules in this repo.
# PX4 includes this file when built with EXTERNAL_MODULES_LOCATION=<repo root>
# (see PX4-Autopilot/CMakeLists.txt); paths are relative to this src/ folder.
set(config_module_list_external
	modules/hello_integrity
	PARENT_SCOPE
	)
