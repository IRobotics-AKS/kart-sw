# hardware_bringup

The live hardware service uses this package to install launch files and
configuration. It depends on `mcu_bridge` for planned MCU telemetry over CAN.
Devices connected directly to the Jetson can use separate vendor drivers.
The launch file exposes arguments
through `ros2 launch hardware_bringup hardware.launch.py --show-args`.
Execution currently raises an explicit scaffold error before starting any process.

Implement the runtime nodes and validated configuration before replacing that
guard. Keep the simulation-time rejection. Physical startup and recovery must remain disarmed.
