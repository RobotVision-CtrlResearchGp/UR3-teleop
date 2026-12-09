"""Full-duplex UR secondary connection; never reconnect or replay a write."""
import select
import socket
import threading
import time


class ScriptCommandChannel:
    """Discard the secondary port's continuous telemetry in a bounded reader.

    sendall completion means local transport submission, not controller execution.
    Close a suspect old channel before constructing a new one: draining an old
    blocked stream can release scripts that the operator already intended to stop.
    """

    def __init__(self, host, port=30002):
        self._socket = socket.create_connection((host, port), timeout=2.)
        self._socket.settimeout(.2)
        self._stop = threading.Event()
        self._write_lock = threading.Lock()
        self._failure = None
        self._received_bytes = 0
        self._last_received = None
        self._reader = threading.Thread(target=self._receive, name='ur-script-status-drain', daemon=True)
        self._reader.start()

    @property
    def communication_stats(self):
        return dict(received_bytes=self._received_bytes,
                    receive_age_s=None if self._last_received is None else time.monotonic()-self._last_received,
                    reader_alive=self._reader.is_alive(), closed=self._stop.is_set(),
                    error=None if self._failure is None else str(self._failure))

    def _receive(self):
        try:
            while not self._stop.is_set():
                readable, _, _ = select.select([self._socket], [], [], .1)
                if not readable:
                    continue
                data = self._socket.recv(65536)
                if not data:
                    raise ConnectionError('UR secondary connection closed by controller')
                self._received_bytes += len(data)
                self._last_received = time.monotonic()
        except (OSError, ValueError) as exc:
            if not self._stop.is_set():
                self._failure = exc
                self._stop.set()
                self._close_socket()

    def _close_socket(self):
        try:
            self._socket.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self._socket.close()

    def sendall(self, data):
        with self._write_lock:
            if self._stop.is_set():
                raise ConnectionError(f'UR command channel unavailable: {self._failure or "closed"}')
            try:
                self._socket.sendall(data)
            except OSError as exc:
                self._failure = exc
                self._stop.set()
                self._close_socket()
                raise

    def close(self):
        with self._write_lock:
            self._stop.set()
            self._close_socket()
        if threading.current_thread() is not self._reader:
            self._reader.join(timeout=.5)
