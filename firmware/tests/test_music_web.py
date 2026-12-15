from flask import Flask
from io import BytesIO
import json
import socket
import threading
from unittest.mock import Mock

import pytest
import hardware
from modes import music, simwalk


@pytest.fixture
def web(tmp_path, monkeypatch):
    monkeypatch.setattr(music, 'ROOT', tmp_path)
    player = music.Player()
    bus = hardware.FakeServoBus()
    app = simwalk.create_app(simwalk.Driver(bus), player)
    app.testing = True
    client = app.test_client()
    client.environ_base['REMOTE_ADDR'] = '192.168.1.40'
    yield client, {'X-Bricq-Code': app.config['PLAYER_CODE']}, player
    player.stop()
    assert not bus.calls


def test_transfer(web):
    c, headers, player = web
    page = c.get('/player')
    assert b'id="volume"' in page.data and headers['X-Bricq-Code'].encode() not in page.data
    assert b'id="volume" aria-label="Volume" type="range" min="0" max="100"' in page.data
    page.close()
    assert c.get('/player/local', headers={'X-Bricq-Local': '1'}).status_code == 403
    assert c.get('/music?detail=1').status_code == 403
    assert c.post('/music', json=dict(op='play', name='song.mp3')).status_code == 403
    assert c.post('/music', json=dict(op='stop')).status_code == 200
    assert c.post('/player/upload').status_code == 403
    assert c.post('/command', data=b'x'*1030, content_type='application/json').status_code == 413
    song = 'Tichá noc & bass.mp3'
    raw = b'ID3' + b'a'*12000

    def send(name, data=raw):
        return c.post('/player/upload', headers=headers, data={'song': (BytesIO(data), name)})

    assert send('../escape.mp3').status_code == 400
    assert send('plain.mp3', b'not audio').status_code == 400
    assert send(song).status_code == 200
    assert send(song).status_code == 409
    assert c.get('/player/download', query_string=dict(name=song)).status_code == 403
    res = c.get('/player/download', headers=headers, query_string=dict(name=song))
    assert res.data == raw
    res.close()
    assert c.post('/music', json=dict(op='delete', name=song)).status_code == 403
    assert c.post('/music', headers=headers, json=dict(op='delete', name=song)).json['songs'] == []
    assert not list(music.ROOT.glob('*.part'))


def test_standalone():
    app = Flask(__name__)
    music.register(app, music.Player(), standalone=True)
    client = app.test_client()
    assert client.get('/music', environ_overrides={'REMOTE_ADDR': '192.168.1.2'}).status_code == 403
    assert client.get('/player/local', headers={'X-Bricq-Local': '1'}).json['code'] == app.config['PLAYER_CODE']
    assert client.get('/command').status_code == 404


def test_live_controls(web):
    c, headers, player = web
    seen = []

    def op(name, value=None):
        return c.post('/music?detail=1', headers=headers, json=dict(op=name, value=value))

    (music.ROOT / '.volume').write_text('100')
    assert music.Player().volume == 10
    for bad in (-1, 101, True, 50.5):
        assert op('volume', bad).status_code == 400
    assert op('volume', 0).json['volume'] == 0
    assert op('volume', 31).json['volume'] == 31
    assert op('volume', 30).json['volume'] == 30
    assert music.Player().volume == 30
    assert op('seek', 1).status_code == 400
    player.process = Mock()
    player.process.poll.return_value = None
    player.track = 'Mock.mp3'
    player.link, peer = socket.socketpair()
    player.link.settimeout(1)
    player.buffer = b''

    def fake_mpv():
        with peer, peer.makefile('rb') as reader:
            for line in reader:
                msg = json.loads(line)
                cmd = msg['command']
                seen.append(cmd)
                answer = dict(request_id=msg['request_id'], error='success',
                              data={'duration': 190, 'time-pos': 14}.get(cmd[1]))
                peer.sendall(b'{"event":"file-loaded"}' + b'\n' + json.dumps(answer).encode() + b'\n')
    thread = threading.Thread(target=fake_mpv, daemon=True)
    thread.start()
    assert op('volume', 18).json['duration'] == 190
    assert op('volume', 100).json['volume'] == 100
    assert ['set_property', 'volume', 100] in seen
    assert music.Player().volume == 10
    assert op('pause', True).json['paused']
    assert op('mute', True).json['muted']
    assert op('seek', 65).status_code == 200
    assert op('seek', 192).status_code == 400
    assert op('pause', False).json['paused'] is False
    assert ['set_property', 'volume', 18] in seen
    assert ['seek', 65, 'absolute'] in seen
    assert ['set_property', 'pause', False] in seen
    assert not player.process.terminate.called
    op('stop')
    thread.join(timeout=1)
    assert not thread.is_alive()
