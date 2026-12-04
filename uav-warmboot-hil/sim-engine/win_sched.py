"""Windows scheduling hints for the real-board loop. No-ops on other platforms.

The MCU re-seeds its estimator after >= 25 ms without a usable sample. On the bench, ordinary Windows scheduling
paused the Python process for 18-31 ms now and then, and one 31 ms pause caused an unplanned re-seed. These
hints make such pauses rarer; they cannot guarantee real-time behaviour:
  - process priority class HIGH (above normal desktop apps, below REALTIME which can starve the OS)
  - Windows 11 power throttling (EcoQoS) disabled, which otherwise slows a process whose window is in the background
  - the physics thread at THREAD_PRIORITY_HIGHEST
"""
import ctypes
import sys

HIGH_PRIORITY_CLASS = 0x80
THREAD_PRIORITY_HIGHEST = 2
PROCESS_POWER_THROTTLING = 4                    # PROCESS_INFORMATION_CLASS ProcessPowerThrottling
POWER_THROTTLING_EXECUTION_SPEED = 0x1


class _PowerThrottlingState(ctypes.Structure):
    _fields_ = [("Version", ctypes.c_ulong), ("ControlMask", ctypes.c_ulong), ("StateMask", ctypes.c_ulong)]


def _kernel32():
    from ctypes import wintypes
    k = ctypes.WinDLL("kernel32", use_last_error=True)
    k.GetCurrentProcess.restype = k.GetCurrentThread.restype = wintypes.HANDLE
    k.SetPriorityClass.argtypes = [wintypes.HANDLE, wintypes.DWORD]
    k.GetPriorityClass.argtypes = [wintypes.HANDLE]
    k.GetPriorityClass.restype = wintypes.DWORD
    k.SetProcessInformation.argtypes = [wintypes.HANDLE, ctypes.c_int, ctypes.c_void_p, wintypes.DWORD]
    k.SetThreadPriority.argtypes = [wintypes.HANDLE, ctypes.c_int]
    k.GetThreadPriority.argtypes = [wintypes.HANDLE]
    return k


def boost_process():
    """Returns a one-line status for the startup banner."""
    if sys.platform != "win32":
        return "priority unchanged (not Windows)"
    k = _kernel32()
    h = k.GetCurrentProcess()
    prio = k.SetPriorityClass(h, HIGH_PRIORITY_CLASS) and k.GetPriorityClass(h) == HIGH_PRIORITY_CLASS
    state = _PowerThrottlingState(1, POWER_THROTTLING_EXECUTION_SPEED, 0)     # control speed, state 0 = never throttle
    eco = k.SetProcessInformation(h, PROCESS_POWER_THROTTLING, ctypes.byref(state), ctypes.sizeof(state))
    return (f"process priority HIGH {'ok' if prio else 'FAILED'}, "
            f"power throttling off {'ok' if eco else 'FAILED (err %d)' % ctypes.get_last_error()}")


def boost_current_thread():
    """Call from the physics thread. Returns True if the priority was applied."""
    if sys.platform != "win32":
        return False
    k = _kernel32()
    h = k.GetCurrentThread()
    return bool(k.SetThreadPriority(h, THREAD_PRIORITY_HIGHEST)) and k.GetThreadPriority(h) == THREAD_PRIORITY_HIGHEST
