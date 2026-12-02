# Settings for this app. Plain CMake: only set() lines. Details in can_node/GUIDE.md.

set(APP_NODE_ID 0)      # 0..15, must be different on every node of the bus
set(APP_LOOP_MS 10)     # user_loop() is called every this many milliseconds (1..1000)
# set(APP_DRIVERS gps bno086)   # ready-made sensor drivers from can_node/drivers, built into your app
