from subprocess import CompletedProcess, TimeoutExpired
from unittest.mock import Mock

import pytest
from modes import camera


@pytest.fixture
def rig(monkeypatch):
    app = camera.create_app()
    app.testing = True
    monkeypatch.setattr(camera.shutil, 'which', lambda name: '/usr/bin/' + name)
    runner = Mock(return_value=CompletedProcess([], 0, b'\xff\xd8test\xff\xd9', b''))
    monkeypatch.setattr(camera.subprocess, 'run', runner)
    return app.test_client(), {'X-Camera-Code': app.config['CODE']}, runner


def test_private_and_manual(rig):
    client, headers, run = rig
    with client.get('/') as page:
        assert b'Take photo' in page.data and b'Save JPEG' in page.data
        assert headers['X-Camera-Code'].encode() not in page.data
    assert client.get('/photo').status_code == 405
    assert client.post('/photo').status_code == 403
    run.assert_not_called()
    photo = client.post('/photo', headers=headers)
    assert photo.mimetype == 'image/jpeg' and photo.data == b'\xff\xd8test\xff\xd9'
    assert photo.headers['Cache-Control'] == 'no-store'
    run.assert_called_once()
    assert run.call_args.args[0][-2:] == ['--output', '-']
    assert '--nopreview' in run.call_args.args[0]


def test_timeout_and_retry(rig):
    client, headers, run = rig
    run.side_effect = TimeoutExpired('camera', 15)
    assert client.post('/photo', headers=headers).status_code == 504
    run.side_effect = None
    assert client.post('/photo', headers=headers).status_code == 200


def test_busy(rig):
    client, headers, run = rig
    def nested(*args, **kwargs):
        assert client.post('/photo', headers=headers).status_code == 409
        return run.return_value
    run.side_effect = nested
    assert client.post('/photo', headers=headers).status_code == 200


def test_detection(rig, monkeypatch):
    client, headers, run = rig
    run.return_value = CompletedProcess([], 1, b'', b'ERROR: no cameras available')
    assert 'No camera' in client.post('/photo', headers=headers).json['error']
    monkeypatch.setattr(camera.shutil, 'which', lambda _: None)
    assert 'setup' in client.post('/photo', headers=headers).json['error']
