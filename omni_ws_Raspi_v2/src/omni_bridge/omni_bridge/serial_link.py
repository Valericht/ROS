"""R-R3: tautan serial dengan sambung-ulang otomatis. Tanpa rclpy (opener bisa diinjeksi untuk uji)."""
import threading
import time
from typing import Callable, Optional

from .protocol import LineSplitter


def _default_opener(port: str, baud: int):
    import serial  # pyserial
    # timeout kecil: read(1) kembali begitu ada byte; write_timeout menjaga agar tidak memblok lama
    return serial.Serial(port, baud, timeout=0.02, write_timeout=0.05)


class SerialLink:
    """Thread pembaca + penulis aman-thread. Cabut-colok kabel tidak membuat crash: pembacaan gagal ->
    tutup -> coba buka lagi tiap reconnect_s (<= 2 detik sesuai R-R3)."""

    def __init__(self, port: str, baud: int, on_line: Callable[[bytes], None],
                 on_state: Optional[Callable[[bool], None]] = None,
                 opener: Optional[Callable] = None, reconnect_s: float = 0.25,
                 log: Optional[Callable[[str], None]] = None):
        self.port, self.baud = port, baud
        self.on_line = on_line
        self.on_state = on_state or (lambda up: None)
        self._opener = opener or _default_opener
        self.reconnect_s = reconnect_s
        self._log = log or (lambda m: None)
        self._ser = None
        self._wlock = threading.Lock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._split = LineSplitter()
        self.reconnects = 0
        self.rx_bytes = 0
        self.dropped_lines = 0

    @property
    def connected(self) -> bool:
        return self._ser is not None

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name='omni_serial_rx', daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        self._close(notify=False)

    def write(self, data: bytes) -> bool:
        with self._wlock:
            ser = self._ser
            if ser is None:
                return False
            try:
                ser.write(data)
                return True
            except Exception as e:  # SerialException, SerialTimeoutException, OSError
                self._log(f'tulis serial gagal: {e}')
                self._drop(ser)
                return False

    # -- internal --
    def _drop(self, ser) -> None:
        if self._ser is ser:
            self._ser = None
            try:
                ser.close()
            except Exception:
                pass
            self.on_state(False)

    def _close(self, notify: bool = True) -> None:
        ser, self._ser = self._ser, None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
            if notify:
                self.on_state(False)

    def _try_open(self) -> bool:
        try:
            ser = self._opener(self.port, self.baud)
        except Exception as e:
            self._log(f'buka {self.port} gagal: {e}')
            return False
        try:
            ser.reset_input_buffer()
        except Exception:
            pass
        self._split = LineSplitter()
        self._ser = ser
        self.reconnects += 1
        self.on_state(True)
        return True

    def _run(self) -> None:
        while not self._stop.is_set():
            ser = self._ser
            if ser is None:
                if not self._try_open():
                    self._stop.wait(self.reconnect_s)
                continue
            try:
                n = getattr(ser, 'in_waiting', 0) or 1
                data = ser.read(n)
            except Exception as e:
                self._log(f'baca serial gagal: {e}')
                self._drop(ser)
                self._stop.wait(self.reconnect_s)
                continue
            if not data:
                continue
            self.rx_bytes += len(data)
            for line in self._split.feed(data):
                try:
                    self.on_line(line)
                except Exception as e:  # satu baris buruk tidak boleh mematikan thread
                    self._log(f'penanganan baris gagal: {e}')
            self.dropped_lines = self._split.dropped
