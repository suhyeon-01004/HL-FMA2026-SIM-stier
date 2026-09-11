# Command creation stamp; frame_id="base_link".
std_msgs/Header header

# Target road-wheel steering angle in radians.
float32 steering

# Target linear speed in m/s. The speed filter may only lower this value.
float32 speed

# Feed-forward longitudinal acceleration in m/s^2.
float32 target_accel

# Simulator API turnSignal code, forwarded without remapping.
uint8 turn_signal
