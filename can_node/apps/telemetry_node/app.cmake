# Settings for this app. Plain CMake: only set() lines. Details in can_node/GUIDE.md.

set(APP_NODE_ID 0)              # 0..15, must be different on every node of the bus
set(APP_LOOP_MS 1)              # the schedule is checked every millisecond: GPS frames follow the receiver without delay
set(APP_DRIVERS gps bno086)     # the GPS receiver and the IMU: ready-made drivers from can_node/drivers
