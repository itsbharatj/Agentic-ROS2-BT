"""Small read-only HTTP server around api.Api. Standard library only."""
import re
import sys
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

LOOPBACK = {'localhost', '127.0.0.1', '::1'}
HEADERS = {
    'Content-Security-Policy': "default-src 'none'; script-src 'self'; style-src 'self'; img-src 'self' data:; media-src 'self'; "
                               "connect-src 'self'; base-uri 'none'; form-action 'none'; frame-ancestors 'none'",
    'X-Content-Type-Options': 'nosniff', 'Referrer-Policy': 'no-referrer', 'Cache-Control': 'no-cache'}


def host_name(value):
    """'localhost:8080' -> 'localhost', '[::1]:80' -> '::1'"""
    m = re.fullmatch(r'\[([^\]]+)\](?::\d+)?|([^:]*)(?::\d+)?', value or '')
    return ((m[1] or m[2]) if m else '').lower()


def byte_range(header, size):
    """-> (first, last), None for the whole file, or False if it cannot be satisfied."""
    m = re.fullmatch(r'bytes=(\d*)-(\d*)', header or '')
    if not m or not (m[1] or m[2]):
        return None
    if m[1]:
        a, b = int(m[1]), min(int(m[2]) if m[2] else size - 1, size - 1)
    else:
        a, b = max(0, size - int(m[2])), size - 1
    return (a, b) if a <= b and a < size else False


def handler(api, allowed_hosts):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        timeout = 30

        def do_GET(self):
            self.answer(True)

        def do_HEAD(self):
            self.answer(False)

        def answer(self, send_body):
            try:
                # A foreign site can point its own name at 127.0.0.1 and read us through the visitor's browser.
                if allowed_hosts is not None and host_name(self.headers.get('Host')) not in allowed_hosts:
                    status, ctype, body = api._error(403, 'this Host name is not allowed; see --allow-host')
                else:
                    status, ctype, body = api.get(self.path)
            except Exception:
                traceback.print_exc(file=sys.stderr)
                status, ctype, body = api._error(500, 'internal error, see the server output')
            try:
                self.reply(status, ctype, body, send_body)
            except (BrokenPipeError, ConnectionResetError, TimeoutError):
                self.close_connection = True

        def reply(self, status, ctype, body, send_body):
            size = body.stat().st_size if isinstance(body, Path) else len(body)
            first, last = 0, size - 1
            if isinstance(body, Path) and status == 200:
                r = byte_range(self.headers.get('Range'), size)
                if r is False:
                    status, ctype, body = 416, 'text/plain', b''
                    first, last = 0, -1
                elif r:
                    status, (first, last) = 206, r
            self.send_response(status)
            for k, v in HEADERS.items():
                self.send_header(k, v)
            self.send_header('Content-Type', ctype)
            self.send_header('Accept-Ranges', 'bytes')
            if status in (206, 416):
                self.send_header('Content-Range', f'bytes {first}-{last}/{size}' if status == 206 else f'bytes */{size}')
            self.send_header('Content-Length', str(last - first + 1))
            self.end_headers()
            if not send_body:
                return
            if not isinstance(body, Path):
                self.wfile.write(body)
                return
            left = last - first + 1
            with open(body, 'rb') as f:
                f.seek(first)
                while left > 0 and (chunk := f.read(min(left, 1 << 16))):
                    self.wfile.write(chunk)
                    left -= len(chunk)
            if left:  # the file shrank meanwhile: the promised length cannot be kept
                self.close_connection = True

        def log_message(self, fmt, *args):
            pass
    return Handler


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def handle_error(self, request, client_address):
        if not isinstance(sys.exc_info()[1], ConnectionError):  # a browser closing its connection is normal
            super().handle_error(request, client_address)


def make_server(api, host='127.0.0.1', port=8765, allow=()):
    allowed = LOOPBACK | {h.lower() for h in allow} if host in LOOPBACK else None
    if allow and allowed is None:
        allowed = LOOPBACK | {host.lower()} | {h.lower() for h in allow}
    return Server((host, port), handler(api, allowed))
