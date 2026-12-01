# Minimal external module: proves the out-of-tree build pipeline (Session 0).
px4_add_module(
	MODULE modules__hello_integrity
	MAIN hello_integrity
	SRCS
		hello_integrity.cpp
	DEPENDS
	EXTERNAL
	)
