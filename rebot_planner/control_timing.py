"""Session-scoped scheduling protection and bounded pause evidence; no CAN I/O.

Apple's NSProcessInfo activity and pthread QoS APIs are hints, not hard real-time
guarantees. No native libraries, assertions or GC callbacks are opened on import.

The CAN loop is a Python thread. Each time it waits on CAN or the clock it gives
up the interpreter lock, and it gets it back only when the thread holding it
reaches the switch interval (5 ms by default). A request handler or planner
thread computing in Python can therefore hold every tick back by up to 5 ms,
repeatedly. While a powered session runs, the interval is lowered to
FAST_SWITCH_S and the previous value is restored afterwards. The same change
took the MakerMods arm SDK (makermods-robotics/maker-arm-sdk, realtime.py) from
20 Hz back to ~199 Hz with IK running in the same process. It only makes other
Python threads hand the lock over sooner; it never changes motor commands.
"""
from collections import deque
import ctypes
import gc
import sys
import threading
from time import monotonic, process_time, thread_time, time as wall_time, sleep

FAST_SWITCH_S = 0.0005  # GIL switch interval while a powered session runs (CPython default 0.005)


class _MachTimebase(ctypes.Structure):
    _fields_ = [('numer', ctypes.c_uint32), ('denom', ctypes.c_uint32)]


class _DarwinActivity:
    # Foundation NSProcessInfo.h / pthread sys/qos.h (public SDK constants).
    OPTIONS = 0x00FFFFFF | 0xFF00000000  # UserInitiated | LatencyCritical
    QOS = 0x21  # USER_INTERACTIVE; only the short CAN worker gets this class.

    def __init__(self):
        self.token = None
        self.previous_qos = None
        self.changed_qos = False

    def _selector(self, name):
        return self.objc.sel_registerName(name)

    def _object(self, receiver, selector):
        return self.send_object(receiver, self._selector(selector))

    def start(self):
        self.foundation = ctypes.CDLL('/System/Library/Frameworks/Foundation.framework/Foundation')
        self.objc = ctypes.CDLL('/usr/lib/libobjc.A.dylib')
        self.system = ctypes.CDLL('/usr/lib/libSystem.B.dylib')
        self.system.mach_timebase_info.argtypes = [ctypes.POINTER(_MachTimebase)]
        self.system.mach_timebase_info.restype = ctypes.c_int
        self.system.mach_absolute_time.argtypes = []
        self.system.mach_absolute_time.restype = ctypes.c_uint64
        self.system.mach_wait_until.argtypes = [ctypes.c_uint64]
        self.system.mach_wait_until.restype = ctypes.c_int
        base = _MachTimebase()
        if self.system.mach_timebase_info(ctypes.byref(base)) or not base.numer or not base.denom:
            raise RuntimeError('macOS monotonic wait timebase unavailable')
        self.ticks_per_second = 1e9 * base.denom / base.numer
        self.objc.objc_getClass.argtypes = [ctypes.c_char_p]
        self.objc.objc_getClass.restype = ctypes.c_void_p
        self.objc.sel_registerName.argtypes = [ctypes.c_char_p]
        self.objc.sel_registerName.restype = ctypes.c_void_p
        def message(result, *arguments):
            return ctypes.CFUNCTYPE(result, ctypes.c_void_p, ctypes.c_void_p, *arguments)(('objc_msgSend', self.objc))
        self.send_object = message(ctypes.c_void_p)
        self.send_void = message(None)
        self.send_end = message(None, ctypes.c_void_p)
        string = message(ctypes.c_void_p, ctypes.c_char_p)
        begin = message(ctypes.c_void_p, ctypes.c_uint64, ctypes.c_void_p)
        self.system.qos_class_self.argtypes = []
        self.system.qos_class_self.restype = ctypes.c_uint
        self.system.pthread_set_qos_class_self_np.argtypes = [ctypes.c_uint, ctypes.c_int]
        self.system.pthread_set_qos_class_self_np.restype = ctypes.c_int
        self.previous_qos = self.system.qos_class_self()
        self.pool_class = self.objc.objc_getClass(b'NSAutoreleasePool')
        pool = self._object(self.pool_class, b'new')
        try:
            self.process = self._object(self.objc.objc_getClass(b'NSProcessInfo'), b'processInfo')
            reason = string(self.objc.objc_getClass(b'NSString'), self._selector(b'stringWithUTF8String:'),
                            b'Rebot supervised motor control and powered hold')
            token = begin(self.process, self._selector(b'beginActivityWithOptions:reason:'), self.OPTIONS, reason)
            if not token:
                raise RuntimeError('macOS refused the control latency activity')
            self.token = self._object(token, b'retain')
            error = self.system.pthread_set_qos_class_self_np(self.QOS, 0)
            if error:
                raise RuntimeError(f'macOS control-thread QoS failed ({error})')
            self.changed_qos = True
            if self.system.qos_class_self() != self.QOS:
                raise RuntimeError('macOS control-thread QoS verification failed')
            return {'platform': 'darwin', 'activity_options': self.OPTIONS,
                    'qos_class': self.QOS, 'previous_qos_class': self.previous_qos,
                    'wait_backend': 'mach_wait_until', 'release_poll_s': .001}
        except BaseException:
            self.close()
            raise
        finally:
            self.send_void(pool, self._selector(b'drain'))

    def sleep(self, seconds):
        # CDLL releases the GIL. Use the kernel's absolute monotonic wait,
        # avoiding CPython's nanosleep/clock-service path on macOS. Each call
        # is capped by wait_control_deadline; no spinning or catch-up sends.
        deadline = self.system.mach_absolute_time() + max(1, int(seconds * self.ticks_per_second))
        result = self.system.mach_wait_until(deadline)
        if result not in (0, 14):  # KERN_SUCCESS / KERN_ABORTED (recheck deadline/release)
            raise RuntimeError(f'macOS monotonic wait failed ({result})')

    def close(self):
        if self.token:
            pool = self._object(self.pool_class, b'new')
            try:
                token, self.token = self.token, None
                self.send_end(self.process, self._selector(b'endActivity:'), token)
                self.send_void(token, self._selector(b'release'))
            finally:
                self.send_void(pool, self._selector(b'drain'))
        if self.changed_qos:
            self.changed_qos = False
            # UNSPECIFIED cannot be set. This dedicated worker exits after cleanup.
            self.system.pthread_set_qos_class_self_np(self.previous_qos or 0x15, 0)


class ControlTiming:
    def __init__(self):
        self.native = None
        self.active = False
        self.gc_started = None
        self.gc_pauses = deque(maxlen=16)
        self.metadata = {'platform': sys.platform, 'active': False, 'wait_backend': 'relative_sleep'}
        self.last_wait = None
        self.saved_switch = self.applied_switch = None

    def start(self):
        if self.active:
            raise RuntimeError('Control timing activity already started')
        try:
            if sys.platform == 'darwin':
                self.native = _DarwinActivity()
                self.metadata.update(self.native.start())
            gc.callbacks.append(self._gc_event)
            self._lower_switch_interval()
            self.active = True
            self.metadata['active'] = True
            return self.metadata
        except BaseException:
            self.close()
            raise

    def _lower_switch_interval(self):
        # Never raise it: someone may already have chosen a shorter interval.
        current = sys.getswitchinterval()
        if current > FAST_SWITCH_S:
            sys.setswitchinterval(FAST_SWITCH_S)
            self.saved_switch, self.applied_switch = current, sys.getswitchinterval()
        self.metadata['gil_switch_interval_s'] = sys.getswitchinterval()
        self.metadata['previous_gil_switch_interval_s'] = current

    def _restore_switch_interval(self):
        saved, applied = self.saved_switch, self.applied_switch
        self.saved_switch = self.applied_switch = None
        # Leave a value another caller set meanwhile alone.
        if saved is not None and sys.getswitchinterval() == applied:
            sys.setswitchinterval(saved)

    def _gc_event(self, phase, info):
        # Never collect, disable GC, format stacks, write files or serialize here.
        if phase == 'start':
            self.gc_started = (monotonic(), info['generation'], threading.get_ident())
        elif self.gc_started is not None:
            self.gc_pauses.append((*self.gc_started, monotonic()))
            self.gc_started = None

    def begin_wait(self, deadline, clock):
        # Record the exact region absent from the incident trace. This separates
        # a late Event.wait return from a stall after it, without a new thread.
        self.last_wait = {'started': clock(), 'deadline': deadline,
                          'cpu_started': thread_time(), 'process_cpu_started': process_time(),
                          'wall_clock_started': wall_time(), 'sleep_count': 0,
                          'longest_sleep': None}

    def sleep(self, seconds):
        started = monotonic()
        try:
            if self.active and self.native is not None:
                self.native.sleep(seconds)
            else:
                sleep(seconds)
        finally:
            returned = monotonic()
            wait = self.last_wait
            if wait is not None:
                wait['sleep_count'] += 1
                longest = wait['longest_sleep']
                if longest is None or returned - started > longest['elapsed_s']:
                    wait['longest_sleep'] = {'requested_s': seconds, 'started': started,
                                             'returned': returned, 'elapsed_s': returned - started}

    def end_wait(self, clock):
        if self.last_wait is not None:
            self.last_wait.update(returned=clock(), cpu_returned=thread_time(),
                                  process_cpu_returned=process_time(), wall_clock_returned=wall_time())

    def pause_evidence(self, origin):
        wait = dict(self.last_wait) if self.last_wait else None
        if wait:
            for key in ('started', 'deadline', 'returned'):
                if key in wait: wait[key] -= origin
            if wait.get('longest_sleep'):
                wait['longest_sleep'] = dict(wait['longest_sleep'])
                for key in ('started', 'returned'):
                    wait['longest_sleep'][key] -= origin
        return {'process_cpu_s': process_time(), 'deadline_wait': wait,
                'gc_pauses': [{'start': start - origin, 'end': end - origin,
                               'generation': generation, 'thread_id': thread}
                              for start, generation, thread, end in list(self.gc_pauses)]}

    def close(self):
        if self._gc_event in gc.callbacks:
            gc.callbacks.remove(self._gc_event)
        self._restore_switch_interval()
        try:
            if self.native is not None:
                self.native.close()
        finally:
            self.active = False
            self.metadata['active'] = False
