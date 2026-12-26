# Vehicle supervisor firmware

This MCU project builds separately from colcon and Docker. The MCU will run
RTOS drivers for attached sensors and send telemetry to the Jetson over CAN.
The board, toolchain, CAN configuration, message formats, actuator commands,
limits, watchdog duration, braking and independent stop design remain open.
No firmware is implemented. See the [physical kart](../../docs/physical-kart.md).

Select those before adding board files or a build system. Use the MCU's monotonic
clock for freshness supervision; repeated stale commands must not refresh its
watchdog. Boot/reconnect/reset must invalidate prior sessions and remain disarmed.
Define feedback validity and clock conversion without treating uptime as ROS time.
