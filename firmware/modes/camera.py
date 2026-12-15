"""One-shot camera test. No streaming, servo access or permanent photo storage."""
from pathlib import Path
import secrets
import shutil
import signal
import subprocess
import sys
import threading

from flask import Flask, Response, jsonify, request, send_file
from werkzeug.serving import make_server


def capture():
    tool = next((path for name in ('rpicam-jpeg', 'rpicam-still', 'libcamera-jpeg',
                                   'libcamera-still') if (path := shutil.which(name))), None)
    if not tool:
        raise RuntimeError('Camera tools missing. Run bricq camera setup in Windows.')
    result = subprocess.run([tool, '--nopreview', '--timeout', '1200', '--output', '-'],
                            capture_output=True, timeout=15, check=False)
    if result.returncode or not result.stdout.startswith(b'\xff\xd8') or not result.stdout.endswith(b'\xff\xd9'):
        error = result.stderr.decode(errors='replace').strip()
        print(error[-1500:], flush=True)
        if 'permission denied' in error.lower():
            raise RuntimeError('Camera access denied. Run bricq camera setup from Windows and reconnect.')
        if 'no cameras' in error.lower():
            raise RuntimeError('No camera detected. Power down before checking the ribbon cable.')
        raise RuntimeError('Capture failed. Check the Pi terminal and close other camera apps.')
    return result.stdout


def create_app():
    app = Flask(__name__, static_folder=None)
    app.config['MAX_CONTENT_LENGTH'] = 512
    app.config['CODE'] = secrets.token_hex(6)
    lock = threading.Lock()

    @app.after_request
    def private(response):
        response.headers['Cache-Control'] = 'no-store'
        response.headers['X-Frame-Options'] = 'DENY'
        response.headers['Referrer-Policy'] = 'no-referrer'
        return response

    @app.get('/')
    def index():
        return send_file(Path(__file__).with_name('camera.html'))

    @app.post('/photo')
    def photo():
        code = request.headers.get('X-Camera-Code', '')
        if not secrets.compare_digest(code.encode(), app.config['CODE'].encode()):
            return jsonify(error='Check the pairing code in the terminal.'), 403
        if not lock.acquire(blocking=False):
            return jsonify(error='Camera busy. Try again in a moment.'), 409
        try:
            return Response(capture(), mimetype='image/jpeg')
        except subprocess.TimeoutExpired:
            return jsonify(error='Camera timed out. Check the ribbon with power disconnected.'), 504
        except (RuntimeError, OSError) as exc:
            return jsonify(error=str(exc)), 503
        finally:
            lock.release()
    return app


def main():
    app = create_app()
    with make_server('0.0.0.0', 5000, app, threaded=True) as server:
        print('Camera page: http://bricq.local:5000/#' + app.config['CODE'], flush=True)
        print('Phone pairing code: ' + app.config['CODE'], flush=True)
        print('Keep this terminal open. Ctrl+C to exit.', flush=True)
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
        server.serve_forever()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
