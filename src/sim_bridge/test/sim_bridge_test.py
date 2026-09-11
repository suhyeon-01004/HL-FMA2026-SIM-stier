import importlib.util
import struct
import sys


spec = importlib.util.spec_from_file_location('sim_bridge_node', sys.argv[1])
bridge = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge)


def accel(speed, measured, feedforward=0.0):
    return bridge.speed_command_acceleration(
        speed, measured, feedforward, 1.0, -3.0, 2.0)


assert accel(8.0, 4.0) == 2.0
assert accel(5.0, 5.0, 0.25) == 0.25
assert accel(2.0, 5.0) == -3.0
assert accel(0.0, 1.5, 1.0) == -1.5
assert accel(0.0, 4.0, 1.0) == -3.0
assert struct.unpack('<ffB', bridge.encode_control(.1, -2.0, 2)) == (
    struct.unpack('<f', struct.pack('<f', .1))[0], -2.0, 2)
print('sim_bridge_test: all checks passed')
