"""Local HTTP server with fixed request threads and a reserved lane for Stop.

Every thread exists before hardware can connect, so request handling never needs
a new one. A thread per request failed whenever the process reached its thread
limit, and then nothing could reach Stop or Release.

When every ordinary thread is busy, reserved threads still serve PRIORITY paths
and refuse anything else at once. Requests are never queued for later: a command
the operator gave up on must not run after the delay.
"""
from collections import deque
from http.server import HTTPServer
import queue
from socket import MSG_PEEK
import threading
import time

PRIORITY = ('/api/stop', '/api/release', '/api/live/halt')
# A browser opens at most six connections per host. Two reserved threads keep
# Release available while a Stop is still being answered.
WORKERS = 16
RESERVED = 2
# Browsers also open idle connections. They must not hold a thread for long.
READ_TIMEOUT_S = 5.
SEND_TIMEOUT_S = 120.
PEEK_TIMEOUT_S = 1.
BUSY = b'{"error": "Server is busy. Stop and Release still work."}'


class RequestPool(HTTPServer):
    request_queue_size = 64

    def __init__(self, address, handler, *, workers=WORKERS):
        super().__init__(address, handler)
        self.ready = threading.Condition()
        self.waiting = deque()
        self.idle = 0
        self.closing = False
        self.overflow = queue.SimpleQueue()
        self.threads = [threading.Thread(target=self._work, daemon=True, name=f'request-{i + 1}')
                        for i in range(workers)]
        self.threads += [threading.Thread(target=self._reserve, daemon=True, name=f'request-reserved-{i + 1}')
                         for i in range(RESERVED)]
        for thread in self.threads:
            thread.start()

    def process_request(self, request, client_address):
        with self.ready:
            if self.idle > len(self.waiting):
                self.waiting.append((request, client_address))
                self.ready.notify()
                return
        self.overflow.put((request, client_address))

    def _work(self):
        while True:
            with self.ready:
                self.idle += 1
                while not self.waiting and not self.closing:
                    self.ready.wait()
                self.idle -= 1
                if not self.waiting:
                    return
                item = self.waiting.popleft()
            self._serve(*item)

    def _reserve(self):
        while (item := self.overflow.get()) is not None:
            request, address = item
            try:
                path = self._peek_path(request)
                if path in PRIORITY:
                    self._serve(request, address)
                    continue
                if path is not None:
                    request.recv(65536)  # Unread input would reset the connection before the reply.
                    request.sendall(b'HTTP/1.0 503 Service Unavailable\r\nContent-Type: application/json\r\n'
                                    b'Cache-Control: no-store\r\nContent-Length: %d\r\n\r\n' % len(BUSY) + BUSY)
            except OSError:
                pass  # The client left.
            self.shutdown_request(request)

    @staticmethod
    def _peek_path(request):
        """The request path without consuming it, or None if it does not arrive in time."""
        deadline = time.monotonic() + PEEK_TIMEOUT_S
        request.settimeout(PEEK_TIMEOUT_S)
        while time.monotonic() < deadline:
            head = request.recv(2048, MSG_PEEK)
            if not head:
                return None
            if b'\r\n' in head:
                words = head.split(b'\r\n', 1)[0].split()
                return words[1].decode('latin-1').split('?', 1)[0] if len(words) > 1 else ''
            time.sleep(.01)
        return None

    def _serve(self, request, address):
        try:
            self.finish_request(request, address)
        except Exception:
            self.handle_error(request, address)
        finally:
            self.shutdown_request(request)

    def server_close(self):
        super().server_close()
        with self.ready:
            self.closing = True
            self.ready.notify_all()
        for _ in range(RESERVED):
            self.overflow.put(None)
