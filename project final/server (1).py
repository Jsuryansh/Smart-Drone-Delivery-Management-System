#!/usr/bin/env python3
"""Local bridge between the two web pages and the C++ simulation (main.cpp).

A web page cannot run a C++ program by itself, so this small server does it:
  * serves user_delivery.html and drone_manager.html
  * every time a page changes (new request, drone enabled/disabled, setting changed ...)
    it POSTs the whole state to /api/sync; the server writes web_input.txt and re-runs main.cpp
  * the pages read the answer back from /web_result.json and show "C++ confirms ..."

Run:   python server.py        (needs g++ or clang++; Python 3.7+)
Stop:  Ctrl+C
"""
import os
import shutil
import subprocess
import sys
import threading
import time
import webbrowser
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
os.chdir(HERE)
HOST, PORT = '127.0.0.1', 8000
EXE = os.path.join(HERE, 'drone' + ('.exe' if os.name == 'nt' else ''))
SRC = os.path.join(HERE, 'main.cpp')
INPUT, RESULT = os.path.join(HERE, 'web_input.txt'), os.path.join(HERE, 'web_result.json')
MAX_BODY = 2 * 1024 * 1024
SESSION = str(int(time.time() * 1000))   # new id every time the server starts
lock = threading.Lock()          # one C++ run at a time; also guards the input/result files


def build():
    """Compile main.cpp (only when the program is missing or older than the source)."""
    if os.path.exists(EXE) and os.path.getmtime(EXE) >= os.path.getmtime(SRC):
        return
    cxx = next((c for c in ('g++', 'clang++', 'c++') if shutil.which(c)), None)
    if not cxx:
        if os.path.exists(EXE):
            print('WARNING: no C++ compiler found - using the existing', os.path.basename(EXE))
            return
        sys.exit('No C++ compiler found. Install g++ (MinGW on Windows, build-essential on Linux, '
                 'Xcode tools on macOS) and run again.')
    print('Compiling main.cpp with', cxx, '...')
    r = subprocess.run([cxx, '-std=c++11', '-O2', SRC, '-o', EXE], capture_output=True, text=True)
    if r.returncode:
        sys.exit('C++ build failed:\n' + r.stderr)


def run_sim():
    """Run the simulation once. Caller must hold `lock`."""
    try:
        r = subprocess.run([EXE], capture_output=True, text=True, errors='replace', cwd=HERE, timeout=30)
    except (OSError, subprocess.TimeoutExpired) as e:
        print('C++ simulation could not run:', e)
        return False
    with open(os.path.join(HERE, 'last_run.txt'), 'w', encoding='utf-8') as f:
        f.write(r.stdout)
    if r.returncode:
        print('C++ simulation failed (exit %d):' % r.returncode, (r.stderr or r.stdout)[-400:])
    return r.returncode == 0


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=HERE, **kwargs)

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')
        super().end_headers()

    def do_GET(self):
        path = self.path.split('?', 1)[0]
        if path == '/':
            path = '/user_delivery.html'
        if path == '/web_result.json':
            with lock:                       # never serve a half-written result
                try:
                    with open(RESULT, 'rb') as f:
                        data = f.read()
                except OSError:              # nothing computed yet: empty answer (pages show "syncing")
                    data = b'{"sig": "", "results": []}'
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        elif path.endswith('.html'):
            try:
                with open(os.path.join(HERE, os.path.basename(path)), 'r', encoding='utf-8') as f:
                    html = f.read()
            except OSError:
                return self.send_error(404)
            # hand this run's session id to the page, so each server start gets fresh browser data
            html = html.replace('<head>', '<head><script>window.SESSION="%s";</script>' % SESSION, 1)
            data = html.encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        else:
            super().do_GET()

    def do_POST(self):
        if self.path != '/api/sync':
            return self.send_error(404)
        try:
            n = int(self.headers.get('Content-Length', 0))
        except ValueError:
            n = -1
        if not 0 < n <= MAX_BODY:
            return self.send_error(400, 'bad request size')
        text = self.rfile.read(n).decode('utf-8', errors='replace').replace('\r', '')
        with lock:
            with open(INPUT, 'w', encoding='utf-8') as f:
                f.write(text + '\n')
            ok = run_sim()
        body = b'ok' if ok else b'fail'
        self.send_response(200 if ok else 500)
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)
        reqs = sum(1 for ln in text.split('\n') if ln.startswith('REQ|'))
        print('synced: %d request(s) -> C++ simulation %s' % (reqs, 'ran' if ok else 'FAILED'))

    def log_message(self, *args):
        pass


if __name__ == '__main__':
    build()
    for name in (INPUT, RESULT):             # start clean: the pages send their state on load
        if os.path.exists(name):
            os.remove(name)
    with lock:
        run_sim()                            # built-in 28-request run -> delivery_history.csv etc.
    try:
        server = ThreadingHTTPServer((HOST, PORT), Handler)
    except OSError as e:
        sys.exit('Cannot start on port %d (%s). Close the other server or change PORT in server.py.' % (PORT, e))
    url = 'http://%s:%d/' % (HOST, PORT)
    print('Serving on %s  (Ctrl+C to stop)' % url)
    for page in ('user_delivery', 'drone_manager'):
        webbrowser.open(url + page + '.html')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print('\nStopped.')
