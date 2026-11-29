"""Single-key E-stop at the ground station (R6). Works without pressing Enter.

    SPACE or L   land all drones
    K            kill: cut all motors now (use only if landing looks wrong)
    Ctrl+C       first press lands all, second press cuts all motors

Runs in a background thread and only sets flags; the mission loop reads them
every cycle.
"""
import os
import select
import sys
import threading
import time


class KeyWatcher:
    def __init__(self):
        self.land = threading.Event()
        self.kill = threading.Event()
        self._stop = threading.Event()
        self._paused = threading.Event()
        self._thread = None
        self._old = None
        self.enabled = sys.stdin.isatty()

    def __enter__(self):
        if not self.enabled:
            return self
        import termios
        import tty
        fd = sys.stdin.fileno()
        self._old = termios.tcgetattr(fd)
        tty.setcbreak(fd)                         # keys arrive at once, Ctrl+C still works
        self._thread = threading.Thread(target=self._run, args=(fd,), daemon=True)
        self._thread.start()
        return self

    def _run(self, fd):
        while not self._stop.is_set():
            if self._paused.is_set():
                time.sleep(0.02)
                continue
            ready, _, _ = select.select([fd], [], [], 0.05)
            if not ready:
                continue
            ch = os.read(fd, 1).decode(errors='ignore').lower()
            if ch in (' ', 'l'):
                self.land.set()
            elif ch == 'k':
                self.kill.set()

    def pause(self):
        """Stop reading keys and give the terminal back, so input() gets every character."""
        self._paused.set()
        time.sleep(0.1)                           # let a select() in progress finish
        if self.enabled and self._old is not None:
            import termios
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, self._old)

    def resume(self):
        if self.enabled and self._old is not None:
            import tty
            tty.setcbreak(sys.stdin.fileno())
        self._paused.clear()

    def __exit__(self, *exc):
        self._stop.set()
        if self._thread:
            self._thread.join(0.5)
        if self._old is not None:
            import termios
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, self._old)
        return False
