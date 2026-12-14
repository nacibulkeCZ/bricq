import base64
import importlib.util
from pathlib import Path
from unittest.mock import Mock

import pytest
import hardware
from modes import music, simwalk


def test_transfer_and_phone(tmp_path, monkeypatch):
    monkeypatch.setattr(music, 'ROOT', tmp_path)
    name = 'Píseň & Bass (live).mp3'
    token = 'a'*32
    part = tmp_path / ('.' + token + '.part')
    part.write_bytes(b'audio')
    assert not music.songs()
    assert music.finish_upload(token, base64.b64encode(name.encode())) == name
    bus = hardware.FakeServoBus()
    client = simwalk.create_app(simwalk.Driver(bus)).test_client()
    assert client.get('/music').json['songs'] == [name]
    for bad in ['../outside.mp3', 'http://example.org/song.mp3', 'bad.txt', None]:
        assert client.post('/music', json=dict(op='play', name=bad)).status_code == 400
    popen = Mock()
    process = popen.return_value
    process.poll.return_value = None
    monkeypatch.setattr(music.subprocess, 'Popen', popen)
    monkeypatch.setattr(music.shutil, 'which', lambda exe: '/usr/bin/mpv')
    monkeypatch.setattr(music, 'device', lambda: 'alsa/plughw:2,0')
    assert client.post('/music', json=dict(op='play', name=name)).json['playing'] == name
    assert popen.call_args.args[0][-1] == str(tmp_path / name)
    assert '--audio-device=alsa/plughw:2,0' in popen.call_args.args[0]
    assert not client.post('/music', json=dict(op='stop')).json['playing']
    process.terminate.assert_called_once()
    assert not bus.calls


def test_audio_card(tmp_path):
    cards = tmp_path / 'cards'
    cards.write_text(' 0 [HDMI ]: Audio\n')
    with pytest.raises(ValueError):
        music.device(cards)
    cards.write_text(' 2 [MAX98357A ]: simple-card - MAX98357A\n')
    assert music.device(cards) == 'alsa/plughw:2,0'


def test_setup_idempotent(tmp_path):
    script = Path(__file__).resolve().parents[2] / 'tools/setup-audio.py'
    spec = importlib.util.spec_from_file_location('setup_audio', script)
    setup = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(setup)
    path = tmp_path / 'config.txt'
    path.write_text('dtparam=i2c_arm=on\n')
    (tmp_path / 'overlays').mkdir()
    (tmp_path / 'overlays/max98357a.dtbo').touch()
    setup.configure(tmp_path)
    setup.configure(tmp_path)
    assert path.read_text().count(setup.OVERLAY) == 1
    assert (tmp_path / 'config.txt.before-bricq-audio').read_text() == 'dtparam=i2c_arm=on\n'
