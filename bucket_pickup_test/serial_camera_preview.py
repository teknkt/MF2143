#!/usr/bin/env python3
"""Serve preview frames from the Coral serial-preview firmware on localhost."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import struct
import threading
import serial

PREFIX = b'PREVIEW_RGB75:'
SIZE = 75
latest = None
status = 'Waiting for preview firmware'


def bmp(rgb):
    stride = (SIZE * 3 + 3) & ~3
    rows = bytearray()
    for y in range(SIZE - 1, -1, -1):
        row = rgb[y * SIZE * 3:(y + 1) * SIZE * 3]
        for x in range(0, len(row), 3):
            rows.extend((row[x + 2], row[x + 1], row[x]))
        rows.extend(b'\0' * (stride - SIZE * 3))
    return (struct.pack('<2sIHHI', b'BM', 54 + len(rows), 0, 0, 54) +
            struct.pack('<IiiHHIIiiII', 40, SIZE, SIZE, 1, 24, 0, len(rows), 0, 0, 0, 0) + rows)


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path.startswith('/frame'):
            if latest is None:
                self.send_error(404)
                return
            data, kind = bmp(latest), 'image/bmp'
        elif self.path.startswith('/status'):
            data, kind = status.encode(), 'text/plain; charset=utf-8'
        else:
            data = (b'<!doctype html><title>Coral preview</title><h2>Coral camera preview</h2>'
                    b'<img id="image" width="450" height="450" style="image-rendering:pixelated">'
                    b'<p id="status">Waiting for frames...</p><script>setInterval(()=>{'
                    b'document.getElementById("image").src="/frame?"+Date.now();'
                    b'fetch("/status").then(r=>r.text()).then(s=>document.getElementById("status").textContent=s)'
                    b'},1000)</script>')
            kind = 'text/html; charset=utf-8'
        self.send_response(200)
        self.send_header('Content-Type', kind)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, format, *args):
        pass


def main():
    global latest, status
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/ttyACM0')
    parser.add_argument('--http-port', type=int, default=8765)
    args = parser.parse_args()
    device = serial.Serial(args.port, 115200, timeout=1)

    def read_serial():
        global latest, status
        while device.is_open:
            try:
                line = device.readline()
                if line.startswith(PREFIX):
                    pixels = bytes.fromhex(line[len(PREFIX):].decode('ascii').strip())
                    if len(pixels) == SIZE * SIZE * 3:
                        latest = pixels
                elif line:
                    status = line.decode('utf-8', errors='replace').strip()
                    print(status, flush=True)
            except (serial.SerialException, OSError, ValueError) as exc:
                status = 'Serial error: {}'.format(exc)
                print(status, flush=True)
                break

    threading.Thread(target=read_serial, daemon=True).start()
    server = ThreadingHTTPServer(('127.0.0.1', args.http_port), Handler)
    print('Open http://localhost:{}/ in your browser. Ctrl+C stops the preview.'.format(args.http_port), flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        device.close()


if __name__ == '__main__':
    main()
