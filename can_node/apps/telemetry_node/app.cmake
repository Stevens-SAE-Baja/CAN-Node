# Settings for this app. Plain CMake: only set() lines. Details in can_node/GUIDE.md.

set(APP_NODE_ID 0)      # 0..15, must be different on every node of the bus
set(APP_USE_GPS ON)     # OFF: no GPS frames (and the pins PIN_CS0 and PIN_CS1 are free)
set(APP_USE_IMU ON)     # OFF: no IMU frames (and PIN_MISO, PIN_MOSI and I2C header J5 are free)
set(APP_LOOP_MS 1)      # the schedule is checked every millisecond: GPS frames follow the receiver without delay
