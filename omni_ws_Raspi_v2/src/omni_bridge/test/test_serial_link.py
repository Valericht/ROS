import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from omni_bridge.serial_link import SerialLink  # noqa: E402


class FakePort:
    def __init__(self, chunks):
        self.chunks = list(chunks)
        self.written = []
        self.closed = False
        self.in_waiting = 0

    def reset_input_buffer(self):
        pass

    def read(self, n):
        if self.chunks:
            c = self.chunks.pop(0)
            if isinstance(c, Exception):
                raise c
            return c
        time.sleep(0.005)
        return b''

    def write(self, d):
        self.written.append(d)

    def close(self):
        self.closed = True


def _wait(pred, t=2.0):
    t0 = time.time()
    while time.time() - t0 < t:
        if pred():
            return True
        time.sleep(0.01)
    return False


def test_reads_lines_and_ignores_logs_downstream():
    lines, states = [], []
    port = FakePort([b'{"o":[1', b',2]}\n[NAV] log\n{"s":{}}\n'])
    link = SerialLink('x', 1, lines.append, states.append, opener=lambda p, b: port, reconnect_s=0.01)
    link.start()
    assert _wait(lambda: len(lines) == 3)
    link.stop()
    assert lines[0] == b'{"o":[1,2]}' and lines[1].startswith(b'[NAV]')   # filter JSON ada di protocol.parse_line
    assert states[0] is True


def test_unplug_replug_reconnects_without_crash():
    ports = [FakePort([b'{"a":1}\n', OSError('device disconnected')]), FakePort([b'{"b":2}\n'])]
    opened = []

    def opener(p, b):
        if len(opened) >= len(ports):
            raise OSError('no more')
        opened.append(1)
        return ports[len(opened) - 1]

    got, states = [], []
    link = SerialLink('x', 1, got.append, states.append, opener=opener, reconnect_s=0.01)
    link.start()
    assert _wait(lambda: b'{"b":2}' in got), got
    link.stop()
    assert link.reconnects == 2
    assert states[:3] == [True, False, True]
    assert ports[0].closed


def test_write_fails_gracefully_when_disconnected():
    link = SerialLink('x', 1, lambda l: None, opener=lambda p, b: (_ for _ in ()).throw(OSError('x')), reconnect_s=0.01)
    assert link.write(b'x') is False
    link.start(); time.sleep(0.05); link.stop()
