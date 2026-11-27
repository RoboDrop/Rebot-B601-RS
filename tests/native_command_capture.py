"""Subprocess helper: installed Python -> C ABI -> Rust -> inert CAN sink."""
import ctypes
import json
import sys
from pathlib import Path

# Refuse before constructing any controller unless loader resolves our sink.
sink = ctypes.CDLL('libPCBUSB.dylib')
if sink.rebot_offline_capture_marker() != 0x52425431:
    raise RuntimeError('Offline CAN sink missing; refusing to construct controller')

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from motorbridge import Controller


class Message(ctypes.Structure):
    _fields_ = [('id', ctypes.c_uint32), ('type', ctypes.c_uint8),
                ('length', ctypes.c_uint8), ('data', ctypes.c_uint8 * 8)]


sink.rebot_capture_last.argtypes = [ctypes.POINTER(Message)]
# An invalid real adapter handle provides a second guard if loading regresses.
controller = Controller('0xfffe')
motors = [controller.add_robstride_motor(j+1, 253, 'rs-06' if j < 3 else 'rs-00') for j in range(7)]
try:
    for line in sys.stdin:
        joint, command = json.loads(line)
        count = sink.rebot_capture_count()
        motors[joint].send_mit(*command)
        if sink.rebot_capture_count() != count + 1:
            raise RuntimeError('Native send did not reach the verified offline sink')
        msg = Message(); sink.rebot_capture_last(ctypes.byref(msg))
        print(json.dumps({'arbitration_id': msg.id, 'data_hex': bytes(msg.data).hex(),
                          'dlc': msg.length, 'extended': bool(msg.type & 2)}))
finally:
    for motor in motors: motor.close()
    controller.close()
