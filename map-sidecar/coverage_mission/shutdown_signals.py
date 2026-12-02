"""One Ctrl+C stops work; subsequent interrupts cannot abort aircraft cleanup."""
import signal
import threading


class ShutdownSignals:
    def __init__(self):
        self.phase='running'
        self.requested=False
        self.previous=None
        self.installed=False

    def __enter__(self):
        if threading.current_thread() is threading.main_thread():
            self.previous=signal.getsignal(signal.SIGINT)
            signal.signal(signal.SIGINT,self._interrupt)
            self.installed=True
        return self

    def _interrupt(self,signum,frame):
        self.requested=True
        if self.phase in ('running','retry_wait'):
            # Switch before raising: another keypress during exception handling
            # must not interrupt finish(), hover, landing, or release verification.
            self.phase='cleanup'
            raise KeyboardInterrupt
        # Do not print in a signal handler (stdout may already be writing).

    def cleanup(self):
        self.phase='cleanup'

    def retry_wait(self):
        self.phase='retry_wait'

    def __exit__(self,*exc):
        if self.installed:signal.signal(signal.SIGINT,self.previous)
