"""Walk test: all four legs, trot or crawl gait around the baked STAND_POSE.

Two gaits available:
  * trot  — diagonal pairs move together. Each pair swings for 40% of the
            cycle, giving two 10% windows per cycle where all four feet are
            planted (the "stable beat" between swings). Faster but still
            needs balance; small robots tend to tip without active lean.
  * crawl — one foot lifted at a time with four 5% all-planted windows per
            cycle between swings. Slower, far more forgiving — statically
            stable because at any moment at least three feet are down and
            usually all four.

Each leg follows a swing-then-stance profile: during swing the foot lifts and
reaches forward; during stance it stays planted and sweeps backward, which is
the push that drives the body forward. Stride is clamped so peak servo commands
stay inside ANGLE_RANGE. Start-up applies the stand pose immediately;
/walk/start begins the cycle; /walk/stop returns to the hold pose. /release is
the emergency floppy."""
import json
import math
import os
import signal
import sys
import time
from threading import Event, Lock, Thread

from flask import Flask, Response, jsonify, request

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import hardware  # noqa: E402


# Gait = per-leg phase offsets + swing_fraction (how much of each leg's cycle
# the foot spends in the air). The remainder is stance (planted, sweeping
# backward to push the body forward).
#
# Swing fractions are tuned to leave a *stable-support gap* — a fraction of
# the cycle where NO leg is swinging and all four feet are on the ground.
# Without this gap (swing_frac=0.5 trot / 0.25 crawl), swings tile the cycle
# perfectly and the robot is always mid-transition with no settled moment.
# Spot-style gaits (what we want visually) have a clear "all planted, then
# one leg lifts" rhythm — the gaps below produce that beat.
#
# Trot: diagonals share phase. 40% swing per pair ⇒ 20% of the cycle (split
# into two 10% windows) has all four feet planted.
#
# Crawl: legs cycle one-by-one with 20% swing each. 4 × 20% = 80%, leaving
# 20% total (split into four 5% windows) of all-four-planted stable phase
# between each swing. Swing order (because `local = (phase + offset) % 2π`
# means higher offset = further along in its own cycle, so lower offset swings
# first) is BL → FR → BR → FL — consecutive diagonals, which keeps the COM
# shifts small between swings.
GAITS = {
    'trot': {
        'offsets': {
            'front-left':  0.0,
            'back-right':  0.0,
            'front-right': math.pi,
            'back-left':   math.pi,
        },
        'swing_fraction': 0.4,
    },
    'crawl': {
        'offsets': {
            'back-left':   0.0,
            'front-left':  math.pi / 2,
            'back-right':  math.pi,
            'front-right': 3 * math.pi / 2,
        },
        'swing_fraction': 0.2,
    },
}
DEFAULT_GAIT = 'crawl'

PERIOD_SECONDS = 1.6
PERIOD_RANGE = (0.4, 3.0)
STEP_DT = 0.05
# Stride is the thigh sweep amplitude in degrees. The backward half of the
# sweep (foot planted) is what actually pushes the body forward, so bigger =
# longer step. Cap is wide because small legs need a lot of degrees to cover
# any real distance on the ground.
STRIDE_RANGE = (5, 75)

# When the thigh rotates away from the stand position, the foot traces an arc
# around the hip and arcs UP — so "stance" ends up dangling in the air except
# for a brief tangent at thigh=0. We counter this by extending the knee in
# proportion to |thigh_osc|: 0 = no compensation (foot barely touches), 1 =
# the knee straightens by one degree for every degree of thigh sweep. Right
# value depends on leg link lengths — tune live from the UI until all four
# feet stay planted through the full stance sweep.
COMPENSATION = 0.5
COMPENSATION_RANGE = (0.0, 1.5)

# Shifts the thigh oscillation center away from the stand pose. 0 = symmetric
# (thigh swings equally forward and back from the crouch). +1 = center sits a
# full stride behind the crouch, so the leg spends the whole stance phase in
# the push-dominant region (visible backward sweep, strong forward propulsion,
# no forward foot reach). Default biased slightly back since that's where the
# propulsion actually happens.
PUSH = 0.5
PUSH_RANGE = (-1.0, 1.0)

# Engage one leg (thigh + knee = 2 servos) at a time so 8 simultaneous current
# spikes don't brown out the PSU. Order matches gait pairs: one diagonal first,
# then the other.
LEG_ENGAGE_ORDER = ('front-left', 'back-right', 'front-right', 'back-left')
LEG_ENGAGE_DELAY = 0.15


def clamp(angle):
    lo, hi = hardware.ANGLE_RANGE
    return max(lo, min(hi, angle))


def leg_angles(leg_name, phase, stride, gait_name,
               compensation=COMPENSATION, push=PUSH):
    """Return (thigh, knee) servo commands for one leg at a given gait phase.

    Each leg cycles swing → stance. During swing the foot lifts and the thigh
    reaches forward; during stance the foot stays planted and the thigh sweeps
    back, which is the push that drives the body forward.

    `push` shifts the oscillation center backward by `push * stride` so the
    full sweep sits in the push-dominant region. At push=0 the leg swings
    symmetrically around the crouch (half reach, half push). At push=1 the
    entire stride is behind the crouch — no forward reach, maximum push.

    `compensation` extends the knee in proportion to how far the thigh has
    rotated from the stand position, to counter the arc-up effect that would
    otherwise leave the foot dangling during stance.

    If the robot ever walks backwards again, swap the two thigh_osc formulas
    below (equivalent to negating the sweep)."""
    sign = hardware.LEG_SIGNS[leg_name]
    gait = GAITS[gait_name]
    offset = gait['offsets'][leg_name]
    swing_frac = gait['swing_fraction']
    base = hardware.stand_pose_for(leg_name)
    # STAND_POSE['knee'] sign tells us which way is "more bent": positive-knee
    # pose (old back-pointing-knee) bends further by *adding*, negative-knee
    # pose (Spot-style forward tuck) bends further by *subtracting*. We need
    # swing_bump to always flex the knee (lift the foot) and compensation to
    # always extend it (push the foot down) regardless of pose direction.
    knee_bend = 1 if base['knee'] >= 0 else -1
    local = (phase + offset) % (2 * math.pi)
    swing_end = 2 * math.pi * swing_frac
    push_shift = stride * push
    if local < swing_end:
        # Swing: foot lifts off and rotates toward the forward-plant extreme,
        # ending at thigh_osc = -stride (the position the next stance will
        # push away from).
        progress = local / swing_end
        thigh_osc = stride * (1 - 2 * progress) + push_shift
        swing_bump = stride * math.sin(math.pi * progress)
    else:
        # Stance: foot planted, thigh rotates the other way. In body frame the
        # foot sweeps from the plant (-stride) back to the push-off extreme
        # (+stride) — which translates the body forward in world frame.
        progress = (local - swing_end) / (2 * math.pi - swing_end)
        thigh_osc = stride * (2 * progress - 1) + push_shift
        swing_bump = 0.0
    knee_lift = knee_bend * (swing_bump - abs(thigh_osc) * compensation)
    thigh = sign * (base['thigh'] + thigh_osc)
    knee = sign * (base['knee'] + knee_lift)
    return clamp(thigh), clamp(knee)


def create_app(bus):
    legs = {name: hardware.resolve_leg(name) for name in hardware.LEG_SIGNS}
    positions = {}
    for channels in legs.values():
        positions[channels['thigh']] = None
        positions[channels['knee']] = None
    walk = {'thread': None, 'stop': None, 'stride': 15,
            'period': PERIOD_SECONDS, 'step_only': False,
            'gait': DEFAULT_GAIT, 'compensation': COMPENSATION,
            'push': PUSH}
    lock = Lock()

    app = Flask(__name__)
    app.config['MAX_CONTENT_LENGTH'] = 2048
    app.config['WALK_BUS'] = bus
    app.config['WALK_LEGS'] = legs
    app.config['WALK_POSITIONS'] = positions
    app.config['WALK_LOCK'] = lock
    app.config['WALK_STATE'] = walk

    def is_walking():
        thread = walk['thread']
        return thread is not None and thread.is_alive()

    def snapshot():
        gait_name = walk['gait']
        offsets = GAITS[gait_name]['offsets']
        return {
            'walking': is_walking(),
            'stride': walk['stride'],
            'stride_range': list(STRIDE_RANGE),
            'period': walk['period'],
            'period_range': list(PERIOD_RANGE),
            'step_only': walk['step_only'],
            'gait': gait_name,
            'gaits': sorted(GAITS),
            'compensation': walk['compensation'],
            'compensation_range': list(COMPENSATION_RANGE),
            'push': walk['push'],
            'push_range': list(PUSH_RANGE),
            'stand_pose': dict(hardware.STAND_POSE),
            'legs': [
                {'leg': name,
                 'sign': hardware.LEG_SIGNS[name],
                 'offset_deg': int(round(math.degrees(offsets[name]))),
                 'thigh_channel': channels['thigh'],
                 'knee_channel': channels['knee'],
                 'thigh_angle': positions[channels['thigh']],
                 'knee_angle': positions[channels['knee']]}
                for name, channels in legs.items()
            ],
        }

    def write_pose(thigh_angles, knee_angles):
        for name, channels in legs.items():
            thigh = int(round(thigh_angles[name]))
            knee = int(round(knee_angles[name]))
            bus.set_angle(channels['thigh'], thigh)
            bus.set_angle(channels['knee'], knee)
            positions[channels['thigh']] = thigh
            positions[channels['knee']] = knee

    def engage_pose_staged(thigh_angles, knee_angles, delay=LEG_ENGAGE_DELAY):
        """Bring the legs up one at a time so a weak PSU doesn't brown out
        under 8 simultaneous inrush spikes."""
        for name in LEG_ENGAGE_ORDER:
            channels = legs[name]
            thigh = int(round(thigh_angles[name]))
            knee = int(round(knee_angles[name]))
            bus.set_angle(channels['thigh'], thigh)
            bus.set_angle(channels['knee'], knee)
            positions[channels['thigh']] = thigh
            positions[channels['knee']] = knee
            if delay > 0:
                time.sleep(delay)

    def stand_pose_commands():
        thighs = {}
        knees = {}
        for name in legs:
            sign = hardware.LEG_SIGNS[name]
            base = hardware.stand_pose_for(name)
            thighs[name] = clamp(sign * base['thigh'])
            knees[name] = clamp(sign * base['knee'])
        return thighs, knees

    def hold_stand_pose(staged=False):
        thighs, knees = stand_pose_commands()
        if staged:
            engage_pose_staged(thighs, knees)
        else:
            write_pose(thighs, knees)

    def parse_stride(value):
        lo, hi = STRIDE_RANGE
        if (isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or not lo <= value <= hi):
            raise ValueError('Stride must be between %d and %d degrees.' % (lo, hi))
        return int(round(value))

    def parse_period(value):
        lo, hi = PERIOD_RANGE
        if (isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or not lo <= value <= hi):
            raise ValueError('Period must be between %g and %g seconds.' % (lo, hi))
        return round(float(value), 2)

    def parse_gait(value):
        if value not in GAITS:
            raise ValueError('Gait must be one of: ' + ', '.join(sorted(GAITS)))
        return value

    def parse_compensation(value):
        lo, hi = COMPENSATION_RANGE
        if (isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or not lo <= value <= hi):
            raise ValueError(
                'Compensation must be between %g and %g.' % (lo, hi))
        return round(float(value), 2)

    def parse_push(value):
        lo, hi = PUSH_RANGE
        if (isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or not lo <= value <= hi):
            raise ValueError('Push must be between %g and %g.' % (lo, hi))
        return round(float(value), 2)

    def walker(stop_event):
        start = time.monotonic()
        # Snapshot step mode at launch so a late /walk/start that flips the
        # flag doesn't retroactively end a continuous walk after one period.
        step_only = walk['step_only']
        step_period = walk['period']
        while not stop_event.is_set():
            elapsed = time.monotonic() - start
            if step_only and elapsed >= step_period:
                break
            period = walk['period']
            phase = 2 * math.pi * (elapsed % period) / period
            stride = walk['stride']
            gait_name = walk['gait']
            compensation = walk['compensation']
            push = walk['push']
            thighs = {}
            knees = {}
            for name in legs:
                thigh, knee = leg_angles(
                    name, phase, stride, gait_name, compensation, push)
                thighs[name] = thigh
                knees[name] = knee
            try:
                with lock:
                    write_pose(thighs, knees)
            except Exception as error:
                print('walktest walker error:', error, file=sys.stderr, flush=True)
                return
            stop_event.wait(STEP_DT)
        if step_only and not stop_event.is_set():
            # Finished one gait cycle on our own — settle back onto the stand
            # pose so the operator sees the step-complete state.
            thighs, knees = stand_pose_commands()
            try:
                with lock:
                    write_pose(thighs, knees)
            except Exception as error:
                print('walktest step-hold error:', error, file=sys.stderr, flush=True)

    @app.errorhandler(ValueError)
    def _invalid(error):
        return jsonify(error=str(error)), 400

    @app.get('/state')
    def _get_state():
        with lock:
            return jsonify(snapshot())

    @app.post('/stand')
    def _stand():
        thread = walk['thread']
        stop = walk['stop']
        if thread is not None and stop is not None:
            stop.set()
            thread.join(timeout=2)
        with lock:
            hold_stand_pose(staged=True)
            return jsonify(snapshot())

    @app.post('/walk/start')
    def _walk_start():
        data = request.get_json(silent=True) or {}
        if 'stride' in data:
            walk['stride'] = parse_stride(data['stride'])
        if 'period' in data:
            walk['period'] = parse_period(data['period'])
        if 'gait' in data:
            walk['gait'] = parse_gait(data['gait'])
        if 'compensation' in data:
            walk['compensation'] = parse_compensation(data['compensation'])
        if 'push' in data:
            walk['push'] = parse_push(data['push'])
        with lock:
            if not is_walking():
                walk['step_only'] = False
                walk['stop'] = Event()
                walk['thread'] = Thread(
                    target=walker, args=(walk['stop'],), daemon=True)
                walk['thread'].start()
        return jsonify(snapshot())

    @app.post('/walk/step')
    def _walk_step():
        data = request.get_json(silent=True) or {}
        if 'stride' in data:
            walk['stride'] = parse_stride(data['stride'])
        if 'period' in data:
            walk['period'] = parse_period(data['period'])
        if 'gait' in data:
            walk['gait'] = parse_gait(data['gait'])
        if 'compensation' in data:
            walk['compensation'] = parse_compensation(data['compensation'])
        if 'push' in data:
            walk['push'] = parse_push(data['push'])
        with lock:
            if is_walking():
                raise ValueError('Walker is already running — stop it first.')
            walk['step_only'] = True
            walk['stop'] = Event()
            walk['thread'] = Thread(
                target=walker, args=(walk['stop'],), daemon=True)
            walk['thread'].start()
        return jsonify(snapshot())

    @app.post('/walk/stop')
    def _walk_stop():
        thread = walk['thread']
        stop = walk['stop']
        if thread is not None and stop is not None:
            stop.set()
            thread.join(timeout=2)
        with lock:
            hold_stand_pose(staged=True)
            return jsonify(snapshot())

    @app.post('/walk/stride')
    def _walk_stride():
        data = request.get_json(silent=True)
        if not isinstance(data, dict) or 'stride' not in data:
            raise ValueError('Expected a JSON object with a "stride" field.')
        walk['stride'] = parse_stride(data['stride'])
        with lock:
            return jsonify(snapshot())

    @app.post('/walk/period')
    def _walk_period():
        data = request.get_json(silent=True)
        if not isinstance(data, dict) or 'period' not in data:
            raise ValueError('Expected a JSON object with a "period" field.')
        walk['period'] = parse_period(data['period'])
        with lock:
            return jsonify(snapshot())

    @app.post('/walk/gait')
    def _walk_gait():
        data = request.get_json(silent=True)
        if not isinstance(data, dict) or 'gait' not in data:
            raise ValueError('Expected a JSON object with a "gait" field.')
        walk['gait'] = parse_gait(data['gait'])
        with lock:
            return jsonify(snapshot())

    @app.post('/walk/compensation')
    def _walk_compensation():
        data = request.get_json(silent=True)
        if not isinstance(data, dict) or 'compensation' not in data:
            raise ValueError(
                'Expected a JSON object with a "compensation" field.')
        walk['compensation'] = parse_compensation(data['compensation'])
        with lock:
            return jsonify(snapshot())

    @app.post('/walk/push')
    def _walk_push():
        data = request.get_json(silent=True)
        if not isinstance(data, dict) or 'push' not in data:
            raise ValueError('Expected a JSON object with a "push" field.')
        walk['push'] = parse_push(data['push'])
        with lock:
            return jsonify(snapshot())

    @app.post('/release')
    def _release():
        thread = walk['thread']
        stop = walk['stop']
        if thread is not None and stop is not None:
            stop.set()
            thread.join(timeout=2)
        with lock:
            for channels in legs.values():
                bus.release(channels['thigh'])
                bus.release(channels['knee'])
                positions[channels['thigh']] = None
                positions[channels['knee']] = None
            return jsonify(snapshot())

    @app.get('/health')
    def _health():
        return jsonify({'healthy': True, 'armed': True, 'mode': 'walktest'})

    @app.get('/')
    def _index():
        return Response(_PAGE, mimetype='text/html')

    # Start up already standing so the operator doesn't see floppy legs.
    # Staged so the full 8-servo inrush doesn't brown out a weak PSU.
    with lock:
        hold_stand_pose(staged=True)

    return app


def release_all(app):
    bus = app.config['WALK_BUS']
    legs = app.config['WALK_LEGS']
    lock = app.config['WALK_LOCK']
    walk = app.config['WALK_STATE']
    thread = walk['thread']
    stop = walk['stop']
    if thread is not None and stop is not None:
        stop.set()
        thread.join(timeout=2)
    with lock:
        for channels in legs.values():
            bus.release(channels['thigh'])
            bus.release(channels['knee'])


_PAGE = r'''<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>BRICQ walktest</title>
<style>
:root{color-scheme:dark}*{box-sizing:border-box}body{font:16px system-ui;background:#101827;color:#edf2fa;max-width:720px;margin:36px auto;padding:0 20px}p{color:#bac8da;line-height:1.5}section{background:#1c293c;border:1px solid #34455d;border-radius:16px;padding:24px;margin:20px 0}h2{margin-top:0}output{display:block;font-size:30px;font-weight:700;margin:18px 0}input[type=range]{width:100%;margin:18px 0;accent-color:#60a5fa}.ends{display:flex;justify-content:space-between;color:#bac8da}button{font:inherit;background:#2563eb;color:white;border:0;border-radius:9px;padding:12px 24px;margin-top:12px;margin-right:8px;cursor:pointer}button.danger{background:#b91c1c}:disabled{opacity:.5}#status{min-height:1.5em}.hint{font-size:14px}code{background:#0b1220;padding:2px 6px;border-radius:4px}table{width:100%;border-collapse:collapse;margin-top:12px}th,td{text-align:left;padding:6px 8px;border-bottom:1px solid #34455d;font-size:14px}.gait{display:flex;gap:8px;margin:12px 0}.gait label{flex:1;background:#0b1220;border:1px solid #34455d;border-radius:9px;padding:10px 14px;cursor:pointer;text-align:center}.gait input{display:none}.gait input:checked+span{color:#fff}.gait label:has(input:checked){background:#2563eb;border-color:#2563eb}
</style>
<h1>Walk test</h1>
<p>Pick a gait, then start with a small stride. <b>Crawl</b> lifts one foot at a time with a brief all-four-planted beat between each swing — statically stable. <b>Trot</b> swings diagonal pairs with a short all-four-planted settle between pairs — faster, tippier.</p>
<p id="status" role="status">Connecting…</p>
<section>
<h2>Gait</h2>
<div class="gait" id="gait-group">
  <label><input type="radio" name="gait" value="crawl" checked><span>Crawl (stable)</span></label>
  <label><input type="radio" name="gait" value="trot"><span>Trot (fast)</span></label>
</div>
<h2>Stride</h2>
<output id="stride-value" for="stride-slider">Step: 15°</output>
<input id="stride-slider" aria-label="Stride amplitude" type="range" min="5" max="75" step="1" value="15">
<div class="ends"><span>5°</span><span>small ↔ big</span><span>75°</span></div>
<h2>Speed</h2>
<output id="period-value" for="period-slider">Period: 1.60 s</output>
<input id="period-slider" aria-label="Gait period in seconds" type="range" min="0.4" max="3.0" step="0.1" value="1.6">
<div class="ends"><span>0.4 s</span><span>fast ↔ slow</span><span>3.0 s</span></div>
<h2>Knee compensation</h2>
<p class="hint">Extends the knee as the thigh sweeps away from the stand pose, so the foot stays on the ground through stance instead of arcing up. If feet look like they're dancing in the air, raise this.</p>
<output id="comp-value" for="comp-slider">Compensation: 0.50</output>
<input id="comp-slider" aria-label="Knee compensation during stance" type="range" min="0" max="1.5" step="0.05" value="0.5">
<div class="ends"><span>0</span><span>flat ↔ extended</span><span>1.5</span></div>
<h2>Push bias</h2>
<p class="hint">Shifts the thigh oscillation backward from the crouch. 0 = symmetric (half reach forward, half push back). +1 = entire stride sits behind the crouch for a pure, visible push. Negative values bias forward reach instead.</p>
<output id="push-value" for="push-slider">Push: 0.50</output>
<input id="push-slider" aria-label="Push bias" type="range" min="-1" max="1" step="0.05" value="0.5">
<div class="ends"><span>-1</span><span>reach ↔ push</span><span>+1</span></div>
<button id="walk-btn" type="button" disabled>Start walking</button>
<button id="step-btn" type="button">Take one step</button>
<button id="stand-btn" type="button">Hold stand pose</button>
<button id="release-btn" class="danger" type="button">Release (E-STOP)</button>
</section>
<section>
<h2>Legs</h2>
<table id="legs"><thead><tr><th>Leg</th><th>Phase</th><th>Thigh ch</th><th>Knee ch</th><th>Thigh°</th><th>Knee°</th></tr></thead><tbody></tbody></table>
</section>
<script>
const status=document.getElementById('status');
const strideSlider=document.getElementById('stride-slider');
const strideValue=document.getElementById('stride-value');
const periodSlider=document.getElementById('period-slider');
const periodValue=document.getElementById('period-value');
const compSlider=document.getElementById('comp-slider');
const compValue=document.getElementById('comp-value');
const pushSlider=document.getElementById('push-slider');
const pushValue=document.getElementById('push-value');
const gaitGroup=document.getElementById('gait-group');
const walkBtn=document.getElementById('walk-btn');
const stepBtn=document.getElementById('step-btn');
const standBtn=document.getElementById('stand-btn');
const releaseBtn=document.getElementById('release-btn');
let walking=false;
let busy=false;
let pollId=null;
let strideSending=false;
let periodSending=false;
let compSending=false;
let pushSending=false;
let gaitSending=false;
function currentGait(){
  const checked=gaitGroup.querySelector('input[name="gait"]:checked');
  return checked?checked.value:'crawl';
}
function fmt(a){return a===null?'—':`${a>0?'+':''}${a}°`}
function show(data){
  walking=!!data.walking;
  walkBtn.textContent=walking?'Stop walking':'Start walking';
  walkBtn.disabled=false;
  stepBtn.disabled=walking;
  if(typeof data.stride==='number'&&document.activeElement!==strideSlider&&!strideSending){
    strideSlider.value=data.stride;
    strideValue.textContent=`Step: ${data.stride}°`;
  }
  if(typeof data.period==='number'&&document.activeElement!==periodSlider&&!periodSending){
    periodSlider.value=data.period;
    periodValue.textContent=`Period: ${data.period.toFixed(2)} s`;
  }
  if(typeof data.gait==='string'&&!gaitSending){
    const radio=gaitGroup.querySelector(`input[value="${data.gait}"]`);
    if(radio&&!radio.checked)radio.checked=true;
  }
  if(typeof data.compensation==='number'&&document.activeElement!==compSlider&&!compSending){
    compSlider.value=data.compensation;
    compValue.textContent=`Compensation: ${data.compensation.toFixed(2)}`;
  }
  if(typeof data.push==='number'&&document.activeElement!==pushSlider&&!pushSending){
    pushSlider.value=data.push;
    pushValue.textContent=`Push: ${data.push.toFixed(2)}`;
  }
  const tbody=document.querySelector('#legs tbody');
  tbody.innerHTML='';
  for(const leg of data.legs){
    const row=document.createElement('tr');
    row.innerHTML=`<td>${leg.leg}</td><td>${leg.offset_deg}°</td><td>${leg.thigh_channel}</td><td>${leg.knee_channel}</td><td>${fmt(leg.thigh_angle)}</td><td>${fmt(leg.knee_angle)}</td>`;
    tbody.appendChild(row);
  }
  if(walking&&pollId===null){
    pollId=setInterval(pollState,200);
  }else if(!walking&&pollId!==null){
    clearInterval(pollId);pollId=null;
  }
}
async function pollState(){
  try{
    const response=await fetch('/state',{cache:'no-store'});
    if(response.ok)show(await response.json());
  }catch(_){/* keep polling */}
}
function previewStride(){
  strideValue.textContent=`Step: ${strideSlider.value}°`;
}
function previewPeriod(){
  periodValue.textContent=`Period: ${Number(periodSlider.value).toFixed(2)} s`;
}
function previewComp(){
  compValue.textContent=`Compensation: ${Number(compSlider.value).toFixed(2)}`;
}
function previewPush(){
  pushValue.textContent=`Push: ${Number(pushSlider.value).toFixed(2)}`;
}
async function post(path,payload,label){
  if(busy)return;
  busy=true;
  walkBtn.disabled=true;stepBtn.disabled=true;standBtn.disabled=true;releaseBtn.disabled=true;
  try{
    const response=await fetch(path,{
      method:'POST',
      headers:payload?{'Content-Type':'application/json'}:{},
      body:payload?JSON.stringify(payload):null
    });
    const data=await response.json();
    if(!response.ok)throw Error(data.error||`${label} failed`);
    show(data);
    status.textContent=walking?'Walking…':(label==='Step'?'Step dispatched.':'Holding stand pose.');
  }catch(error){
    status.textContent=`${label} failed: ${error.message}`;
  }finally{
    standBtn.disabled=false;releaseBtn.disabled=false;busy=false;
  }
}
async function sendStride(){
  const stride=Number(strideSlider.value);
  strideSending=true;
  try{
    const response=await fetch('/walk/stride',{
      method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({stride})
    });
    const data=await response.json();
    if(!response.ok)throw Error(data.error||'Stride update failed');
    show(data);
  }catch(error){
    status.textContent='Stride not applied. '+error.message;
  }finally{strideSending=false;}
}
async function sendPeriod(){
  const period=Number(periodSlider.value);
  periodSending=true;
  try{
    const response=await fetch('/walk/period',{
      method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({period})
    });
    const data=await response.json();
    if(!response.ok)throw Error(data.error||'Period update failed');
    show(data);
  }catch(error){
    status.textContent='Period not applied. '+error.message;
  }finally{periodSending=false;}
}
async function sendComp(){
  const compensation=Number(compSlider.value);
  compSending=true;
  try{
    const response=await fetch('/walk/compensation',{
      method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({compensation})
    });
    const data=await response.json();
    if(!response.ok)throw Error(data.error||'Compensation update failed');
    show(data);
  }catch(error){
    status.textContent='Compensation not applied. '+error.message;
  }finally{compSending=false;}
}
async function sendPush(){
  const push=Number(pushSlider.value);
  pushSending=true;
  try{
    const response=await fetch('/walk/push',{
      method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({push})
    });
    const data=await response.json();
    if(!response.ok)throw Error(data.error||'Push update failed');
    show(data);
  }catch(error){
    status.textContent='Push not applied. '+error.message;
  }finally{pushSending=false;}
}
async function sendGait(){
  const gait=currentGait();
  gaitSending=true;
  try{
    const response=await fetch('/walk/gait',{
      method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({gait})
    });
    const data=await response.json();
    if(!response.ok)throw Error(data.error||'Gait change failed');
    show(data);
  }catch(error){
    status.textContent='Gait not applied. '+error.message;
  }finally{gaitSending=false;}
}
strideSlider.addEventListener('input',previewStride);
strideSlider.addEventListener('change',sendStride);
periodSlider.addEventListener('input',previewPeriod);
periodSlider.addEventListener('change',sendPeriod);
compSlider.addEventListener('input',previewComp);
compSlider.addEventListener('change',sendComp);
pushSlider.addEventListener('input',previewPush);
pushSlider.addEventListener('change',sendPush);
gaitGroup.addEventListener('change',sendGait);
function walkPayload(){
  return {stride:Number(strideSlider.value),period:Number(periodSlider.value),gait:currentGait(),compensation:Number(compSlider.value),push:Number(pushSlider.value)};
}
walkBtn.addEventListener('click',()=>{
  if(walking){post('/walk/stop',null,'Stop');}
  else{post('/walk/start',walkPayload(),'Start');}
});
stepBtn.addEventListener('click',()=>post('/walk/step',walkPayload(),'Step'));
standBtn.addEventListener('click',()=>post('/stand',null,'Stand'));
releaseBtn.addEventListener('click',()=>post('/release',null,'Release'));
(async()=>{
  try{
    const response=await fetch('/state',{cache:'no-store'});
    if(!response.ok)throw Error('Could not load state');
    show(await response.json());
    status.textContent=walking?'Walking…':'Standing. Press start to begin trot.';
  }catch(error){status.textContent=error.message;}
})();
</script>
</html>'''


def main():
    bus = hardware.default_bus()
    app = create_app(bus)

    def _cleanup(*_):
        release_all(app)
        sys.exit(0)

    signal.signal(signal.SIGINT, _cleanup)
    signal.signal(signal.SIGTERM, _cleanup)

    print('walktest running — reach it from your laptop at:', flush=True)
    print('  USB   http://10.12.194.1:5000', flush=True)
    print('  Wi-Fi http://bricq.local:5000', flush=True)
    try:
        app.run(host='0.0.0.0', port=5000, threaded=True, debug=False)
    finally:
        release_all(app)


if __name__ == '__main__':
    try:
        main()
    except ValueError as error:
        print('walktest:', error, file=sys.stderr)
        sys.exit(1)
