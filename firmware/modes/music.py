"""Local songs for Simwalk and the BRICQ command line. No hardware imports."""
import base64
import json
from pathlib import Path
import re
import secrets
import socket
import shutil
import subprocess
import sys
import threading
import urllib.error
import urllib.request

ROOT = Path.home() / '.local/share/bricq/music'
FORMATS = {'.mp3', '.wav', '.flac', '.ogg', '.m4a'}
MAX_VOLUME = 100
MAX_RESTORE_VOLUME = 30  # Avoid resuming a loud session on the next launch.


def check_shutdown(tree=Path('/proc/device-tree')):
    # Check the booted device tree, not a pending change to config.txt.
    for prop in tree.rglob('sdmode-gpio*'):
        if prop.name not in ('sdmode-gpio', 'sdmode-gpios'):
            continue
        compatible = prop.parent / 'compatible'
        if not compatible.exists() or b'maxim,max98357a' not in compatible.read_bytes().split(b'\0'):
            continue
        status = prop.parent / 'status'
        if status.exists() and status.read_bytes().rstrip(b'\0') not in (b'ok', b'okay'):
            continue
        spec = prop.read_bytes()
        if len(spec) == 12 and int.from_bytes(spec[4:8], 'big') == 17 and spec[8:] == bytes(4):
            return
    raise ValueError('Playback locked. Check MAX98357A SD wiring, run bricq music setup and reboot.')


def valid(name):
    return (isinstance(name, str) and name.isprintable() and
            not name.startswith('.') and '/' not in name and '\\' not in name
            and Path(name).suffix.lower() in FORMATS and len(name.encode()) <= 255)


def songs():
    if not ROOT.exists():
        return []
    return sorted((p.name for p in ROOT.iterdir() if valid(p.name)
                   and not p.is_symlink() and p.is_file()), key=str.casefold)


def finish_upload(uid, encoded):
    if not re.fullmatch('[a-f0-9]{32}', uid):
        raise ValueError('Invalid upload ID')
    name = base64.b64decode(encoded, validate=True).decode()
    if not valid(name):
        raise ValueError('Unsupported file name')
    source = ROOT / ('.' + uid + '.part')
    if source.is_symlink() or not source.is_file() or source.stat().st_size == 0:
        raise ValueError('Incomplete upload')
    source.replace(ROOT / name)
    return name


def device(cards=Path('/proc/asound/cards')):
    for line in cards.read_text().splitlines() if cards.exists() else []:
        match = re.match(r'\s*(\d+)\s+\[', line)
        if match and 'max98357' in line.lower():
            return 'alsa/plughw:' + match[1] + ',0'
    raise ValueError('MAX98357 audio card missing. Check setup and reboot.')


class Player:
    def __init__(self):
        self.lock = threading.RLock()
        self.process = self.link = None
        self.track = self.error = ''
        self.paused = self.muted = False
        self.position = self.duration = 0
        self.volume = 10
        self.serial = 0
        try:
            saved = int((ROOT / '.volume').read_text())
            if 0 <= saved <= MAX_RESTORE_VOLUME:
                self.volume = saved
        except (ValueError, OSError):
            pass

    def close_link(self):
        if self.link:
            self.link.close()
            self.link = None

    def stop(self):
        with self.lock:
            self.close_link()
            if self.process and self.process.poll() is None:
                self.process.terminate()
                try:
                    self.process.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait()
            self.process = None
            self.track = self.error = ''
            self.position = self.duration = 0
            self.paused = False

    def play(self, name):
        with self.lock:
            if name not in songs():
                raise ValueError('Select an uploaded song')
            exe = shutil.which('mpv')
            if not exe:
                raise ValueError('Install mpv with bricq music setup')
            card = device()
            check_shutdown()
            self.stop()
            # Inherited socket pair keeps the full mpv command interface private.
            self.link, child = socket.socketpair()
            self.link.settimeout(.45)
            self.buffer = b''
            try:
                self.process = subprocess.Popen(
                    [exe, '--no-config', '--no-video', '--no-terminal', '--no-ytdl',
                     '--load-scripts=no', '--audio-display=no', '--audio-channels=stereo',
                     '--access-references=no', '--input-ipc-client=fd://' + str(child.fileno()),
                     '--volume=' + str(self.volume), '--mute=' + ('yes' if self.muted else 'no'),
                     '--audio-device=' + card, '--', str(ROOT / name)],
                    pass_fds=(child.fileno(),), stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL)
            except Exception:
                self.close_link()
                raise
            finally:
                child.close()
            self.track = name
            return self.process

    def command(self, *args):
        if not self.link or self.process.poll() is not None:
            raise ValueError('Pick a song first')
        self.serial += 1
        self.link.sendall((json.dumps(dict(command=args, request_id=self.serial)) + '\n').encode())
        # mpv sends events between replies. Ignore events and late replies.
        for _ in range(128):
            if b'\n' not in self.buffer:
                chunk = self.link.recv(16384)
                if not chunk:
                    raise OSError('Playback ended')
                self.buffer += chunk
                if b'\n' not in self.buffer:
                    continue
            line, self.buffer = self.buffer.split(b'\n', 1)
            reply = json.loads(line)
            if reply.get('request_id') == self.serial:
                if reply.get('error') != 'success' and args[0] != 'get_property':
                    raise ValueError('Player is not ready yet')
                return reply.get('data')
        raise OSError('No reply from player')

    def control(self, data):
        with self.lock:
            op = data.get('op')
            value = data.get('value')
            if op == 'play':
                self.play(data.get('name'))
            elif op == 'stop':
                self.stop()
            elif op == 'volume':
                if type(value) is not int or not 0 <= value <= MAX_VOLUME:
                    raise ValueError(f'Volume must be 0 to {MAX_VOLUME}')
                if self.track:
                    self.command('set_property', 'volume', value)
                self.volume = value
                ROOT.mkdir(parents=True, exist_ok=True)
                (ROOT / '.volume').write_text(str(value))
            elif op == 'mute' and type(value) is bool:
                if self.track:
                    self.command('set_property', 'mute', value)
                self.muted = value
            elif op == 'pause' and type(value) is bool:
                self.command('set_property', 'pause', value)
                self.paused = value
            elif op == 'seek' and type(value) in (float, int) and 0 <= value <= self.duration:
                self.command('seek', value, 'absolute')
                self.position = value
            elif op == 'delete' and data.get('name') in songs():
                if self.track == data['name']:
                    self.stop()
                (ROOT / data['name']).unlink()
            else:
                raise ValueError('Invalid player command')

    def status(self, detailed=False):
        with self.lock:
            if self.process and self.process.poll() is not None:
                failed = self.process.returncode
                self.stop()
                if failed:
                    self.error = 'Playback failed. Check audio permissions and file format.'
            if detailed and self.track:
                try:
                    self.duration = self.duration or self.command('get_property', 'duration') or 0
                    self.position = self.command('get_property', 'time-pos') or 0
                except (ValueError, OSError):
                    pass  # The file may still be opening or just finishing.
            return dict(songs=songs(), playing=self.track, error=self.error, volume=self.volume,
                        muted=self.muted, paused=self.paused, position=self.position,
                        duration=self.duration)


LIMIT = 64 * 1024 * 1024


def register(app, player, standalone=False):
    from flask import jsonify, request, send_file, abort
    code = secrets.token_hex(5)
    app.config['PLAYER_CODE'] = code

    # Preserve the small JSON limit on servo commands even on Flask 3.0.
    base = app.request_class

    class MusicRequest(base):
        @property
        def max_content_length(self):
            if self.path == '/player/upload':
                return LIMIT + 8192
            return 1024

    app.request_class = MusicRequest

    def paired():
        supplied = request.headers.get('X-Bricq-Code', '')
        return secrets.compare_digest(supplied.encode(), code.encode())

    @app.get('/player')
    def page():
        return send_file(Path(__file__).with_name('player.html'), max_age=0)

    @app.get('/player/local')
    def local():
        # SSH clients on the Pi can discover an already running Simwalk page.
        if request.remote_addr != '127.0.0.1' or request.headers.get('X-Bricq-Local') != '1':
            abort(403)
        return jsonify(code=code), {'Cache-Control': 'no-store'}

    @app.route('/music', methods=['GET', 'POST'])
    def music():
        try:
            detail = request.args.get('detail') == '1'
            authorized = paired() or request.remote_addr == '127.0.0.1'
            if (standalone or detail) and not authorized:
                abort(403)
            if request.method == 'POST':
                data = request.get_json()
                if not isinstance(data, dict):
                    raise ValueError('Expected JSON')
                if data.get('op') != 'stop' and not authorized:
                    abort(403)
                player.control(data)
            return jsonify(player.status(detail)), {'Cache-Control': 'no-store'}
        except (OSError, ValueError) as exc:
            return jsonify(error=str(exc)), 400

    @app.post('/player/upload')
    def upload():
        if not paired():
            abort(403)
        f = request.files.get('song')
        if not f or not valid(f.filename):
            return jsonify(error='Choose MP3, WAV, FLAC, OGG or M4A'), 400
        ROOT.mkdir(parents=True, exist_ok=True)
        tmp = ROOT / ('.' + secrets.token_hex(16) + '.part')
        try:
            f.save(tmp)
            if not 0 < tmp.stat().st_size <= LIMIT:
                return jsonify(error='Choose a nonempty file up to 64 MiB'), 400
            with tmp.open('rb') as stream:
                head = stream.read(32)
            if not audio_header(head, Path(f.filename).suffix.lower()):
                return jsonify(error='File contents do not match the audio format'), 400
            with player.lock:
                target = ROOT / f.filename
                if target.exists() or target.is_symlink():
                    return jsonify(error='Already saved. Rename the file to upload another copy.'), 409
                tmp.replace(target)
            return jsonify(saved=f.filename)
        finally:
            tmp.unlink(missing_ok=True)

    @app.get('/player/download')
    def download():
        if not paired():
            abort(403)
        name = request.args.get('name')
        if name not in songs():
            abort(404)
        return send_file(ROOT / name, as_attachment=True, mimetype='application/octet-stream',
                         max_age=0)


def audio_header(head, ext):
    if ext == '.mp3':
        return head.startswith(b'ID3') or (len(head) >= 2 and head[0] == 255 and head[1] & 224 == 224)
    if ext == '.wav':
        return head.startswith(b'RIFF') and head[8:12] == b'WAVE'
    if ext == '.m4a':
        return head[4:8] == b'ftyp'
    return head.startswith({'.ogg': b'OggS', '.flac': b'fLaC'}[ext])


def announce(code):
    print('Music page: http://bricq.local:5000/player#' + code, flush=True)
    print('Phone pairing code: ' + code, flush=True)


def web():
    from flask import Flask
    from werkzeug.serving import make_server
    import signal
    req = urllib.request.Request('http://127.0.0.1:5000/player/local',
                                 headers={'X-Bricq-Local': '1'})
    try:
        with urllib.request.urlopen(req, timeout=2) as res:
            announce(json.load(res)['code'])
            return
    except urllib.error.HTTPError:
        raise ValueError('Another mode uses port 5000. Stop it first.')
    except urllib.error.URLError as exc:
        if not isinstance(exc.reason, ConnectionRefusedError):
            raise
    app = Flask(__name__, static_folder=None)
    player = Player()
    register(app, player, standalone=True)
    app.add_url_rule('/', 'root', app.view_functions['page'])
    with make_server('0.0.0.0', 5000, app, threaded=True) as server:
        announce(app.config['PLAYER_CODE'])
        print('Keep this terminal open. Ctrl+C closes the music page.', flush=True)
        for sig in (signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, lambda *_: sys.exit(0))
        try:
            server.serve_forever()
        finally:
            player.stop()


def main(args):
    if args == ['web']:
        return web()
    if not args:
        print('\n'.join(songs()) or 'No songs. Upload from Windows with bricq music.')
        return
    if args[0] == '--receive':
        _, uid, encoded, action = args
        name = finish_upload(uid, encoded)
        print('Saved', name, flush=True)
        if action == 'upload':
            return
    else:
        name, = args
    if name not in songs():
        raise ValueError('Unknown song')
    # Share Simwalk's player when running so the phone can also stop this song.
    req = urllib.request.Request('http://127.0.0.1:5000/music',
                                 data=json.dumps(dict(op='play', name=name)).encode(),
                                 headers={'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=4) as res:
            print('Playing', json.load(res)['playing'])
            return
    except urllib.error.HTTPError as exc:
        if exc.code != 404:
            raise ValueError('Simwalk could not start playback: ' + exc.read().decode())
    except urllib.error.URLError as exc:
        if not isinstance(exc.reason, ConnectionRefusedError):
            raise
    player = Player()
    try:
        proc = player.play(name)
        print('Playing', name, '- Ctrl+C to stop', flush=True)
        if proc.wait():
            raise ValueError('Playback failed. Check audio permissions and file format.')
    finally:
        player.stop()


if __name__ == '__main__':
    try:
        main(sys.argv[1:])
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError) as error:
        sys.exit(str(error))
