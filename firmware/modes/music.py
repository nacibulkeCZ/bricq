"""Local songs for Simwalk and the BRICQ command line. No hardware imports."""
import base64
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
import threading
import urllib.error
import urllib.request

ROOT = Path.home() / '.local/share/bricq/music'
FORMATS = {'.mp3', '.wav', '.flac', '.ogg', '.m4a'}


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
        self.process = None
        self.track = ''
        self.error = ''

    def stop(self):
        with self.lock:
            if self.process and self.process.poll() is None:
                self.process.terminate()
                try:
                    self.process.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait()
            self.process = None
            self.track = self.error = ''

    def play(self, name):
        with self.lock:
            if name not in songs():
                raise ValueError('Select an uploaded song')
            exe = shutil.which('mpv')
            if not exe:
                raise ValueError('Install mpv with bricq music setup')
            card = device()
            self.stop()
            self.process = subprocess.Popen(
                [exe, '--no-config', '--no-video', '--no-terminal', '--no-ytdl',
                 '--load-scripts=no', '--audio-display=no', '--audio-channels=stereo',
                 '--volume=30', '--audio-device=' + card, '--', str(ROOT / name)],
                stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL)
            self.track = name
            return self.process

    def status(self):
        with self.lock:
            if self.process and self.process.poll() is not None:
                if self.process.returncode:
                    self.error = 'Playback failed. Check audio permissions and file format.'
                self.process = None
                self.track = ''
            return dict(songs=songs(), playing=self.track, error=self.error)


def register(app, player):
    from flask import jsonify, request

    @app.route('/music', methods=['GET', 'POST'])
    def music():
        try:
            if request.method == 'POST':
                data = request.get_json()
                if not isinstance(data, dict):
                    raise ValueError('Expected JSON')
                if data.get('op') == 'play':
                    player.play(data.get('name'))
                elif data.get('op') == 'stop':
                    player.stop()
                else:
                    raise ValueError('Unknown audio command')
            return jsonify(player.status()), {'Cache-Control': 'no-store'}
        except (OSError, ValueError) as exc:
            return jsonify(error=str(exc)), 400


def main(args):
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
        print('Playing', name, '- Ctrl+C to stop', flush=True)
        if player.play(name).wait():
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
