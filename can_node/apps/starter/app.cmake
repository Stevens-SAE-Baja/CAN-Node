# Settings for this app. Plain CMake: only set() lines. Details in can_node/GUIDE.md.

set(APP_NODE_ID 0)      # 0..15, must be different on every node of the bus
set(APP_USE_GPS ON)     # OFF frees pins PIN_CS0 and PIN_CS1
set(APP_USE_IMU ON)     # OFF frees PIN_MISO, PIN_MOSI and the I2C header J5 (needed for node_i2c_* and node_spi_*)
set(APP_LOOP_MS 10)     # user_loop() is called every this many milliseconds (1..1000)
