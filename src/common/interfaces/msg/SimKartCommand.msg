# Simulation-only Dreamer inputs. Never publish on vehicle/command.
# Model controls, not a physical actuator/MCU contract. No speed loop.
builtin_interfaces/Time stamp
string session_id
uint64 sequence
builtin_interfaces/Duration valid_for
# Front steering servo target, radians; positive left.
float64 steering_angle_rad
# Rear axle torque, Nm; positive forward, negative model regen.
float64 axle_torque_nm
# Model axle damper input [0,1]; not a validated physical brake model.
float64 brake
