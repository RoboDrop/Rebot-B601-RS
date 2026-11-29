"""On-demand Switch 2 Pro USB input. Never imports or connects robot hardware.

Protocol facts: RoboDrop/Switch2Controller_PF400 (ns2_init.py, ns2_pf400.py),
whose initializer credits dannydarvish/Switch2ProMac. Only Nintendo 057e:2069
is opened. The optional HID/USB packages run in their own interpreter.
"""
import json
from pathlib import Path
import secrets
import subprocess
import threading
import time

VID, PID = 0x057E, 0x2069
BUTTON_BITS = {
    'B': (3, 1), 'A': (3, 2), 'Y': (3, 4), 'X': (3, 8),
    'R': (3, 16), 'ZR': (3, 32), 'plus': (3, 64), 'RS': (3, 128),
    'down': (4, 1), 'right': (4, 2), 'left': (4, 4), 'up': (4, 8),
    'L': (4, 16), 'ZL': (4, 32), 'minus': (4, 64), 'LS': (4, 128),
    'home': (5, 1), 'capture': (5, 2), 'GR': (5, 4), 'GL': (5, 8),
}
# USB interface 1 protocol packets; not robot commands.
INIT_PACKETS = (
    '0391000d000800000100ffffffffffff', '0791000100000000',
    '1691000100000000', '15910001000e00000002ffffffffffffffffffffffff',
    '159100020011000000ffffffffffffffffffffffffffffffff',
    '159100030001000000', '09910007000800000000000000000000',
    '0c9100020004000027000000', '1191000300000000',
    '0a9100080014000001ffffffffffffffff3500460000000000000000',
    '0c9100040004000027000000', '0391000a0004000009000000',
    '1091000100000000', '0191000c00000000', '03910001000000',
    '0a91000200040000030000', '09910007000800000100000000000000',
)


def decode_report(report):
    if len(report) < 12 or report[0] != 9:
        return None
    raw = [report[6] | ((report[7] & 15) << 8), (report[7] >> 4) | (report[8] << 4),
           report[9] | ((report[10] & 15) << 8), (report[10] >> 4) | (report[11] << 4)]
    # Match browser convention: up is negative Y.
    axes = {key: max(-1., min(1., (value - 2048) / 2048)) * sign
            for key, value, sign in zip(('lx', 'ly', 'rx', 'ry'), raw, (1, -1, 1, -1))}
    return {'axes': axes, 'buttons': [name for name, (byte, mask) in BUTTON_BITS.items() if report[byte] & mask]}


def initialize_usb():
    import usb.core
    import usb.util
    import usb.backend.libusb1
    backend = usb.backend.libusb1.get_backend()
    if backend is None:
        for path in ('/opt/homebrew/lib/libusb-1.0.dylib', '/usr/local/lib/libusb-1.0.dylib'):
            if Path(path).exists():
                backend = usb.backend.libusb1.get_backend(find_library=lambda _: path)
                break
    devices = list(usb.core.find(find_all=True, idVendor=VID, idProduct=PID, backend=backend))
    if len(devices) != 1:
        raise ValueError('Connect exactly one Switch 2 Pro Controller by USB.')
    device = devices[0]
    try:
        # Some units expose descriptors before interface 1 is configured.
        try:
            device.set_configuration()
        except usb.core.USBError:
            pass
        interface = device.get_active_configuration()[(1, 0)]
        output = next(ep for ep in interface if usb.util.endpoint_direction(ep.bEndpointAddress) == usb.util.ENDPOINT_OUT)
        incoming = next(ep for ep in interface if usb.util.endpoint_direction(ep.bEndpointAddress) == usb.util.ENDPOINT_IN)
        for packet in INIT_PACKETS:
            output.write(bytes.fromhex(packet), timeout=1000)
            try:
                incoming.read(64, timeout=100)
            except usb.core.USBTimeoutError:
                pass
            time.sleep(.05)
    finally:
        usb.util.dispose_resources(device)


def reader():
    import hid
    device = None
    def open_hid():
        entries = [e for e in hid.enumerate(VID, PID) if e.get('usage_page') == 1 and e.get('usage') == 5]
        paths = list(dict.fromkeys(e['path'] for e in entries))
        if len(paths) != 1:
            raise ValueError('Connect exactly one Switch 2 Pro Controller by USB.')
        handle = hid.device()
        handle.open_path(paths[0])
        return handle
    try:
        try:
            device = open_hid()
            valid = any(decode_report(device.read(64, timeout_ms=100)) for _ in range(5))
        except (OSError, ValueError):
            valid = False
        if not valid:
            if device:
                device.close()
                device = None
            initialize_usb()
            time.sleep(1)
            device = open_hid()
        last_emit, last_valid = 0., time.monotonic()
        while True:
            sample = decode_report(device.read(64, timeout_ms=100))
            now = time.monotonic()
            if sample:
                last_valid = now
            if now - last_valid > 3:
                raise ValueError('No controller reports. Reconnect USB and choose Reconnect USB in the dialog.')
            if now - last_emit >= .025:
                print(json.dumps({'sample': sample}), flush=True)
                last_emit = now
    except Exception as exc:
        print(json.dumps({'error': str(exc)}), flush=True)
    finally:
        if device:
            device.close()


class SwitchController:
    def __init__(self):
        self.lock = threading.RLock()
        self.process = None
        self.token = None
        self.sample = None
        self.sample_at = 0.
        self.polled_at = 0.
        self.error = ''

    def connect(self):
        with self.lock:
            if self.process and self.process.poll() is None:
                raise ValueError('Controller is in use by another dialog; close it or wait five seconds.')
            root = Path(__file__).resolve().parents[1]
            python = root / '.runtime/controller-venv/bin/python'
            if not python.exists():
                raise ValueError('USB support needs setup: run sh scripts/controller-setup.sh, then reconnect.')
            self.sample, self.sample_at, self.error = None, 0., ''
            self.token = secrets.token_urlsafe(24)
            self.polled_at = time.monotonic()
            process = subprocess.Popen([str(python), '-u', str(Path(__file__).resolve())],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
            self.process = process
            threading.Thread(target=self._consume, args=(process,), daemon=True, name='switch2-input').start()
            threading.Thread(target=self._expire, args=(process,), daemon=True, name='switch2-expiry').start()
            return {'token': self.token, **self.snapshot(self.token)}

    def _consume(self, process):
        try:
            for line in process.stdout:
                item = json.loads(line)
                with self.lock:
                    if self.process is not process:
                        return
                    if item.get('error'):
                        self.error = item['error']
                    if item.get('sample'):
                        self.sample, self.sample_at = item['sample'], time.monotonic()
        finally:
            process.stdout.close()
            process.wait()
            with self.lock:
                if self.process is process and not self.error:
                    self.error = 'USB reader stopped. Reconnect the controller.'

    def _expire(self, process):
        while process.poll() is None:
            time.sleep(.25)
            with self.lock:
                if self.process is not process or time.monotonic() - self.polled_at > 5:
                    process.terminate()
                    return

    def snapshot(self, token):
        with self.lock:
            if not self.token or not secrets.compare_digest(token or '', self.token):
                raise ValueError('Controller belongs to a different dialog.')
            self.polled_at = time.monotonic()
            age = time.monotonic() - self.sample_at
            fresh = bool(self.process and self.process.poll() is None and self.sample and age < .25)
            return {'connected': fresh, 'name': 'Nintendo Switch 2 Pro · USB', 'error': self.error,
                    'age_ms': round(age * 1000) if self.sample_at else None,
                    'axes': self.sample['axes'] if fresh else {},
                    'buttons': self.sample['buttons'] if fresh else []}

    def close(self, token=None):
        with self.lock:
            if token is not None and token != self.token:
                raise ValueError('Controller belongs to a different dialog.')
            if self.process and self.process.poll() is None:
                self.process.terminate()
            self.process = None
            self.token = self.sample = None
            return {'connected': False}


if __name__ == '__main__':
    reader()
