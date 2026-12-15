import pytest
import hardware
from modes import simwalk as sw


@pytest.fixture
def rig(monkeypatch):
    clock = [20.]
    monkeypatch.setattr(sw, 'time', type('Clock', (), {'monotonic': lambda: clock[0]}))
    d = sw.Driver(hardware.FakeServoBus())
    client = sw.create_app(d).test_client()

    def post(op, **args):
        return client.post('/command', json=dict(op=op, **args))

    def advance(n=1):
        for _ in range(n):
            clock[0] += .025
            d.tick(clock[0])
    return d, client, post, advance


def arm(d, post, gait='trot'):
    return post('arm', gait=gait, generation=d.generation, stride=80,
                lift=8 if gait == 'trot' else 9, period=.8 if gait == 'trot' else 2)


@pytest.mark.parametrize('gait', ['crawl', 'trot'])
def test_phone(rig, gait):
    d, client, post, advance = rig
    assert b'SIMWALK' in client.get('/').data
    assert not client.get('/state').json['armed']
    advance()
    assert not d.bus.calls
    token = arm(d, post, gait).json['token']
    advance()
    assert len(d.positions) == 8
    for leg in sw.LEGS:
        for joint, ch in hardware.resolve_leg(leg).items():
            assert d.positions[ch] == hardware.stand_pose_for(leg)[joint]*hardware.LEG_SIGNS[leg]
    assert post('cycle', token=token, seq=1).status_code == 200
    advance(8)
    assert d.positions != d.rest
    for i in range(2, 14):
        assert post('drive', token=token, seq=i, forward=0, turn=0).status_code == 200
        advance(8)
    assert d.positions == d.rest and d.state == 'Standing'
    assert post('drive', token=token, seq=14, forward=-1, turn=.5).status_code == 200
    advance(10)
    assert d.positions != d.rest
    assert post('drive', token=token, seq=15, forward=0, turn=0).status_code == 200
    advance(10)
    assert d.positions == d.rest
    assert post('drive', token=token, seq=16, forward=1, turn=-1).status_code == 200
    advance(40)
    assert d.positions == d.rest and not d.owner and d.state == 'Link lost'
    assert post('drive', token=token, seq=17, forward=1, turn=0).status_code == 409


@pytest.mark.parametrize('gait,minimum', [('trot', .5), ('crawl', .4)])
def test_fast_cycle(rig, gait, minimum):
    d, client, post, advance = rig
    settings = dict(gait=gait, generation=d.generation, stride=80, lift=10)
    assert post('arm', period=minimum-.05, **settings).status_code == 409
    assert not d.bus.calls
    token = post('arm', period=minimum, **settings).json['token']
    advance()
    assert post('cycle', token=token, seq=1).status_code == 200
    for frame in range(round(minimum*sw.HZ)):
        if frame % 8 == 0:
            assert post('drive', token=token, seq=frame+2, forward=0, turn=0).status_code == 200
        previous = d.positions.copy()
        advance()
        assert max(abs(d.positions[ch]-v) for ch, v in previous.items()) <= 5
        if frame == 7:
            assert d.positions != d.rest and d.single
    assert client.get('/state').json['limited']
    advance(10)
    assert d.positions == d.rest and d.state == 'Standing' and not d.single


@pytest.mark.parametrize('period,frames', [(.4, 4), (.5, 5)])
def test_quick_crawl(rig, period, frames):
    d, client, post, advance = rig
    token = post('arm', gait='crawl', generation=d.generation, stride=80,
                 lift=6, period=period).json['token']
    advance()
    for seq in range(1, 9):
        post('drive', token=token, seq=seq, forward=1, turn=0)
        advance(frames)
    assert min(d.phase, 1-d.phase) < 1e-6
    assert d.snapshot()['limited']
    advance(36)
    assert d.state == 'Link lost' and d.positions == d.rest
    assert not d.snapshot()['limited']


@pytest.mark.parametrize('end', ['finish', 'stop', 'timeout'])
def test_wiggle(rig, end):
    d, client, post, advance = rig
    assert post('wiggle', seq=1).status_code == 409
    token = arm(d, post).json['token']
    advance()
    assert post('wiggle', token=token, seq=1).json['state'] == 'Wiggle'
    advance(10)
    assert d.positions != d.rest
    assert post('cycle', token=token, seq=2).status_code == 409
    if end == 'finish':
        for n in range(10):
            post('drive', token=token, seq=n+3, forward=0, turn=0)
            advance(10)
        assert d.state == 'Standing'
    elif end == 'stop':
        post('stop')
        advance(8)
        assert not d.owner
    else:
        advance(30)
        assert d.state == 'Link lost'
    assert d.positions == d.rest


def test_stride_limit(rig):
    d, client, post, advance = rig
    assert b'id="stride" type="range" min="4" max="80" value="12"' in client.get('/').data
    assert post('arm', generation=d.generation, gait='trot', stride=80.1,
                lift=6, period=1).status_code == 409
    advance()
    assert not d.bus.calls


def test_stop_release_and_stale(rig):
    d, client, post, advance = rig
    gen = d.generation
    token = arm(d, post).json['token']
    assert arm(d, post).status_code == 409
    advance()
    assert post('drive', token=token, seq=2, forward=1, turn=0).status_code == 200
    advance(9)
    assert d.positions != d.rest
    for value, seq in [(1, 1), (2, 3), (float('nan'), 4), (True, 5)]:
        assert post('drive', token=token, seq=seq, forward=value, turn=0).status_code == 409
    post('stop')
    advance(10)
    assert d.positions == d.rest and not d.owner
    assert post('arm', generation=gen, gait='trot', stride=12, lift=6, period=1).status_code == 409
    post('release')
    count = len(d.bus.calls)
    advance(30)
    assert len(d.bus.calls) == count
    assert list(d.bus.positions.values()) == [None]*8


def test_invalid_calibration(rig, monkeypatch):
    d, client, post, advance = rig
    ch = hardware.resolve_leg('front-right')['knee']
    monkeypatch.setitem(hardware.SERVO_TRIMS, ch, 200)
    assert arm(d, post).status_code == 409
    advance()
    assert not d.bus.calls


def test_diagonal_and_crawl():
    for gait, swing in [('trot', .32), ('crawl', .18)]:
        for i, t in enumerate(sw.OFFSETS[gait]):
            x, y = sw.foot(i, gait, t+swing/2, 26, 8)
            assert x == pytest.approx(0 if gait == 'trot' else (-9 if i >= 2 else 9))
            assert y == pytest.approx(8)
