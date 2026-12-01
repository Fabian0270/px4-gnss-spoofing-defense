/**
 * @file hello_integrity.cpp
 *
 * Minimal out-of-tree PX4 module. It only proves that a module living outside
 * the PX4-Autopilot tree builds into SITL and can be run from the pxh> shell.
 * The real detector (gnss_integrity) replaces it in Session 4.
 */

#include <px4_platform_common/log.h>

// PX4 finds a module's entry point by the name <MAIN>_main, where MAIN is set
// in CMakeLists.txt. __EXPORT keeps the symbol visible in the final binary.
extern "C" __EXPORT int hello_integrity_main(int argc, char *argv[]);

int hello_integrity_main(int argc, char *argv[])
{
	PX4_INFO("hello_integrity: out-of-tree module is alive");
	return 0;
}
