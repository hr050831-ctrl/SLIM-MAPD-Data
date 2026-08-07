# SLIM

`slim_mapd` is the cleaned experimental implementation of SLIM. It retains the
algorithmic path used in the reported experiments and removes internal debug and
module-profiling instrumentation.

The implementation includes sparse FSH-A* reservations, Hungarian task
assignment, asynchronous pre-assignment and pre-planning, path locking,
conflict-driven LNS, conflict repair, local escape recovery, and optional
long-run state compaction.

The unit test in `tests/test_service_time.cpp` fixes the metric convention:
Service Time starts at task release, not assignment or pickup.
