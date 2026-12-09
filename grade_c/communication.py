"""Bounded non-blocking newline receiver for the existing USB bridge."""


class LineReceiver:
    def __init__(self, stream, poll_module):
        self.stream = stream
        self.poller = poll_module.poll()
        self.poller.register(stream, poll_module.POLLIN)
        self.buffer = ''
        self.overflow = False

    def read_lines(self):
        result = []
        for _ in range(128):
            if not self.poller.poll(0):
                break
            char = self.stream.read(1)
            if not char:
                break
            if char in '\r\n':
                if self.buffer and not self.overflow:
                    result.append(self.buffer.strip())
                self.buffer = ''
                self.overflow = False
            elif not self.overflow:
                if len(self.buffer) >= 100:
                    self.buffer = ''
                    self.overflow = True
                else:
                    self.buffer += char
        return result
