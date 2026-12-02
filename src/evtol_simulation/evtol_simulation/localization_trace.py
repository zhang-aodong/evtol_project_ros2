"""Optional same-host diagnostics keyed by the original sensor/state epoch."""
from functools import lru_cache
import hashlib
import json
import os
from pathlib import Path
import socket
import time


RUN_ENV = 'EVTOL_LOCALIZATION_ACCEPTANCE_RUN'


def trace_topic(root):
    return root + '/localization/latency_trace'


def trace_qos():
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

    return QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.VOLATILE)


@lru_cache(maxsize=1)
def clock_domain():
    system_id = ''
    if os.name == 'nt':
        import winreg
        try:
            with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r'SOFTWARE\Microsoft\Cryptography',
                                0, winreg.KEY_READ | winreg.KEY_WOW64_64KEY) as key:
                system_id = winreg.QueryValueEx(key, 'MachineGuid')[0]
        except OSError:
            pass
        clock_type = 'windows_qpc'
    else:
        try:
            system_id = Path('/proc/sys/kernel/random/boot_id').read_text(encoding='ascii').strip()
        except OSError:
            pass
        clock_type = time.get_clock_info('perf_counter').implementation
    descriptor = '|'.join((clock_type, socket.gethostname(), system_id))
    return hashlib.sha256(descriptor.encode()).hexdigest()


@lru_cache(maxsize=1)
def windows_clock():
    import ctypes

    library = ctypes.WinDLL('kernel32', use_last_error=True)
    frequency = ctypes.c_longlong()
    if not library.QueryPerformanceFrequency(ctypes.byref(frequency)):
        raise RuntimeError('QueryPerformanceFrequency is unavailable')
    return library.QueryPerformanceCounter, frequency.value


def wall_now_ns():
    if os.name != 'nt':
        return time.perf_counter_ns()
    # Match the UE native producer's raw QPC clock and origin, including when
    # ROS and UE are launched with different Python environments.
    import ctypes

    counter, frequency = windows_clock()
    sampled = ctypes.c_longlong()
    if not counter(ctypes.byref(sampled)):
        raise RuntimeError('QueryPerformanceCounter failed')
    return sampled.value * 1_000_000_000 // frequency


class LocalizationTrace:
    def __init__(self, node, root):
        self.run_id = os.environ.get(RUN_ENV, '').strip()
        self.enabled = bool(self.run_id)
        if self.enabled:
            from std_msgs.msg import String

            self.node = node
            self.message = String
            self.publisher = node.create_publisher(String, trace_topic(root), trace_qos())
            self.clock_domain = clock_domain()
            self.warned = False

    now_ns = staticmethod(wall_now_ns)

    def emit(self, stage, stamp_ns, session_id='', *, observed_ns=None, **metadata):
        if not self.enabled:
            return
        wall_ns = self.now_ns() if observed_ns is None else observed_ns
        event = dict(stage=stage, stamp_ns=int(stamp_ns), session_id=session_id, wall_ns=int(wall_ns),
                     clock_domain=self.clock_domain, run_id=self.run_id, **metadata)
        try:
            self.publisher.publish(self.message(data=json.dumps(event, separators=(',', ':'))))
        except Exception as exc:
            if not self.warned:
                self.warned = True
                self.node.get_logger().warning(f'Latency trace unavailable: {exc}')
