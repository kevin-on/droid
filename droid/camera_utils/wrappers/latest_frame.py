"""A bounded latest-frame slot. The sole producer owns camera SDK access."""
import threading
import time


class LatestFrame:
    def __init__(self, read, *, fps=30, max_age_ms=250, timeout=10):
        if fps <= 0 or max_age_ms <= 0 or timeout <= 0:
            raise ValueError('Positive camera buffer FPS, age and timeout required')
        self.read, self.period = read, 1/fps
        self.max_age_ms, self.timeout = max_age_ms, timeout
        self.condition = threading.Condition()
        self.stop_event = threading.Event()
        self.thread = None
        self.value = self.error = None
        self.sequence = 0
        self.after_ms = None

    def require_fresh(self, after_ms):
        with self.condition:
            self.after_ms = after_ms

    def _run(self):
        try:
            while not self.stop_event.is_set():
                started = time.monotonic()
                value = self.read()
                with self.condition:
                    self.value = value
                    self.sequence += 1
                    self.condition.notify_all()
                self.stop_event.wait(max(0, self.period - (time.monotonic()-started)))
        except BaseException as error:
            with self.condition:
                self.error = error
                self.condition.notify_all()

    def get(self):
        deadline = time.monotonic() + self.timeout
        with self.condition:
            if self.stop_event.is_set():
                raise RuntimeError('Camera buffer stopped')
            if self.thread is None:
                self.thread = threading.Thread(target=self._run, name='camera-latest', daemon=True)
                self.thread.start()
            while True:
                if self.error is not None:
                    raise RuntimeError('Background camera read failed') from self.error
                if self.stop_event.is_set():
                    raise RuntimeError('Camera buffer stopped')
                if self.value is not None:
                    data, stamps = self.value
                    received = [v for k,v in stamps.items() if k.endswith('_frame_received')]
                    now = time.time_ns()/1e6
                    if not received:
                        raise RuntimeError('Camera buffer requires SDK image timestamps')
                    if any(v > now + 5 for v in received):
                        raise RuntimeError('Camera image timestamp is ahead of the WS clock')
                    if (self.after_ms is None or min(received) > self.after_ms) and now-min(received) <= self.max_age_ms:
                        return data, dict(stamps, buffer_sequence=self.sequence, buffer_selected_ms=now)
                remaining = deadline-time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('No fresh camera frame before timeout')
                self.condition.wait(remaining)

    def close(self):
        self.stop_event.set()
        with self.condition:
            self.condition.notify_all()
        if self.thread is not None:
            self.thread.join(self.timeout)
            if self.thread.is_alive():
                # Never close an SDK camera while its worker is still inside grab().
                raise TimeoutError('Camera reader has not stopped; camera was not closed')
