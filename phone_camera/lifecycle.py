"""Coalesced AURA state -> phone face modes, without network work on agent threads."""
import threading


class FaceLifecycle:
    def __init__(self, phone, enabled):
        self.phone, self.enabled = phone, enabled
        self._condition = threading.Condition()
        self._pending = None
        self._closed = False
        self._worker = threading.Thread(target=self._run, name='phone-face-mode', daemon=True)
        self._worker.start()

    def transition(self, transition):
        state = transition.current.value
        mode = ('listening' if state == 'LISTENING' else 'thinking'
                if state in {'TRANSCRIBING','INTERPRETING','CAPTURING','PERCEIVING','GENERATING'} else 'idle')
        with self._condition:
            if self._closed: return
            self._pending = mode if self.enabled() else None
            if state == 'SHUTDOWN': self._closed = True
            self._condition.notify()

    def _run(self):
        previous = None
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._pending is not None or self._closed)
                mode, self._pending = self._pending, None
                closed = self._closed
            if mode is not None and mode != previous:
                try:
                    self.phone.face_command({'mode': mode})
                    previous = mode
                except Exception:
                    # Optional mode display cannot break camera/speech on older apps.
                    previous = None
            if closed: return
