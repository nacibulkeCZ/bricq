"""BRICQ walktester: continuous steerable crawl or experimental trot.

Walklab is a per-plan preview → arm → run harness for careful stepping.
Walktester loops crawl or trot plans until stopped, with forward/turn/speed
inputs adjustable live from the UI. Select the gait while stopped; crawl is
the default. Trot is experimental and has no static stability guarantee.

Turning is by differential stride (left legs advance less than right legs,
or vice versa). The planner does NOT track world-frame body yaw — see
`arcing_cycle` docstring. The robot's physical rotation is whatever the feet
actually do; needs good traction to work.

Shares walklab's kinematics, transmission, and runner building blocks.
Launch: `bricq walktester`. Always real bus — no fake mode CLI.
"""
import math
import os
import signal
import sys
import time
from threading import Event, Lock, Thread

from flask import Flask, Response, jsonify, request

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import hardware  # noqa: E402
from modes import _walklab_planner as planner  # noqa: E402
from modes import _walklab_runner as runner  # noqa: E402


FORWARD_RANGE_MM = (-110.0, 110.0)   # negative = reverse
TURN_RANGE = (-1.0, 1.0)           # -1 full left, +1 full right
SPEED_RANGE = planner.SPEED_RANGE  # share walklab's bounds
DEFAULT_LIFT_MM = 10.0
STRIDE_SCALE_RANGE = (0.5, 2.0)    # per-leg trot stride multiplier bounds

HEARTBEAT_TIMEOUT_SECONDS = 2.0    # UI auto-pings every 500ms


class Walker:
    """Continuous walker with live-adjustable control inputs."""

    def __init__(self, bus, clock=time.monotonic):
        self._bus = bus
        self._clock = clock
        self._lock = Lock()
        self._thread = None
        self._stop = None
        self._released = False
        self._fault = None
        self._forward_mm = 0.0
        self._turn_rate = 0.0
        self._speed = 1.0
        self._lift_mm = DEFAULT_LIFT_MM
        self._stride_scale = dict(planner.TROT_STRIDE_SCALE)
        self._gait = 'crawl'
        self._cycles_completed = 0
        self._heartbeat_deadline = 0.0
        self._last_cycle_name = None
        self._last_plan_error = None
        self._positions = {}
        for channels in (hardware.resolve_leg(name) for name in hardware.LEG_SIGNS):
            self._positions[channels['thigh']] = None
            self._positions[channels['knee']] = None

    # ---- introspection ----

    def is_running(self):
        return self._thread is not None and self._thread.is_alive()

    def state(self):
        with self._lock:
            return {
                'running': self.is_running(),
                'released': self._released,
                'fault': self._fault,
                'forward_mm': self._forward_mm,
                'turn_rate': self._turn_rate,
                'speed': self._speed,
                'lift_mm': self._lift_mm,
                'lift_range': list(planner.LIFT_RANGE_MM),
                'stride_scale': dict(self._stride_scale),
                'stride_scale_range': list(STRIDE_SCALE_RANGE),
                'gait': self._gait,
                'cycles_completed': self._cycles_completed,
                'last_cycle_name': self._last_cycle_name,
                'last_plan_error': self._last_plan_error,
                'current_fingerprint': runner.fingerprint(),
                'forward_range': list(FORWARD_RANGE_MM),
                'turn_range': list(TURN_RANGE),
                'speed_range': list(SPEED_RANGE),
                'positions': dict(self._positions),
                'stand_pose': dict(hardware.STAND_POSE),
                'leg_offsets': {leg: dict(off) for leg, off in hardware.LEG_OFFSETS.items()},
                'offset_range': list(hardware.LEG_OFFSET_RANGE),
                'angle_range': list(hardware.ANGLE_RANGE),
            }

    # ---- control inputs ----

    def _clamp(self, value, label, rng):
        lo, hi = rng
        if isinstance(value, bool):
            raise ValueError('%s must be a number' % label)
        if not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError('%s must be a finite number' % label)
        if not lo <= value <= hi:
            raise ValueError('%s must be between %g and %g' % (label, lo, hi))
        return float(value)

    def update_inputs(self, forward_mm=None, turn_rate=None, speed=None, lift_mm=None,
                      stride_scale=None):
        with self._lock:
            if forward_mm is not None:
                self._forward_mm = self._clamp(forward_mm, 'forward_mm', FORWARD_RANGE_MM)
            if turn_rate is not None:
                self._turn_rate = self._clamp(turn_rate, 'turn_rate', TURN_RANGE)
            if speed is not None:
                self._speed = self._clamp(speed, 'speed', SPEED_RANGE)
            if lift_mm is not None:
                self._lift_mm = self._clamp(lift_mm, 'lift_mm', planner.LIFT_RANGE_MM)
            if stride_scale is not None:
                if not isinstance(stride_scale, dict):
                    raise ValueError('stride_scale must be an object keyed by leg')
                for leg, value in stride_scale.items():
                    if leg not in self._stride_scale:
                        raise ValueError('unknown leg in stride_scale: %r' % leg)
                    self._stride_scale[leg] = self._clamp(
                        value, 'stride_scale[%s]' % leg, STRIDE_SCALE_RANGE)

    # ---- calibration (shares calibration.json with stand mode) ----

    def _validate_full_pose(self, pose, offsets):
        """Reject pose+offset combos that would clip any servo (mirrors
        stand.commands)."""
        lo, hi = hardware.ANGLE_RANGE
        for leg in hardware.LEG_SIGNS:
            channels = hardware.resolve_leg(leg)
            sign = hardware.LEG_SIGNS[leg]
            for joint, channel in channels.items():
                angle = sign * (pose[joint] + offsets[leg][joint])
                trimmed = angle + hardware.SERVO_TRIMS.get(channel, 0)
                if not lo <= angle <= hi or not lo <= trimmed <= hi:
                    raise ValueError(
                        '%s %s: pose + offset + servo trim exceeds servo range.' % (leg, joint))

    def _parse_angle(self, label, value):
        lo, hi = hardware.ANGLE_RANGE
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value) or not lo <= value <= hi):
            raise ValueError('%s must be an integer between %d and %d.' % (label, lo, hi))
        return int(round(value))

    def update_stand_pose(self, thigh=None, knee=None):
        """Partial stand-pose update. Writes to calibration.json via the same
        writer `bricq stand` uses, so both modes stay in sync. Running plans
        pick up the new base on the next cycle (current cycle keeps its old
        base, no mid-frame jump)."""
        candidate = dict(hardware.STAND_POSE)
        if thigh is not None:
            candidate['thigh'] = self._parse_angle('thigh', thigh)
        if knee is not None:
            candidate['knee'] = self._parse_angle('knee', knee)
        with self._lock:
            self._validate_full_pose(candidate, hardware.LEG_OFFSETS)
            try:
                hardware.write_stand_pose(candidate)
            except OSError as error:
                raise ValueError('Could not save stand pose: ' + str(error))
        if not self.is_running() and not self._released:
            self._apply_frame(planner.reference_frame())

    def update_leg_offset(self, leg, joint, offset):
        """Set one leg's leveling offset. Same validator and writer as stand."""
        if leg not in hardware.LEG_OFFSETS or joint not in ('thigh', 'knee'):
            raise ValueError('Unknown leg or joint.')
        lo, hi = hardware.LEG_OFFSET_RANGE
        if (isinstance(offset, bool) or not isinstance(offset, (int, float))
                or not math.isfinite(offset) or not lo <= offset <= hi):
            raise ValueError('offset must be an integer between %d and %d.' % (lo, hi))
        candidate = {name: dict(off) for name, off in hardware.LEG_OFFSETS.items()}
        candidate[leg][joint] = int(round(offset))
        with self._lock:
            self._validate_full_pose(hardware.STAND_POSE, candidate)
            try:
                hardware.write_leg_offsets(candidate)
            except OSError as error:
                raise ValueError('Could not save leg offsets: ' + str(error))
        if not self.is_running() and not self._released:
            self._apply_frame(planner.reference_frame())

    # ---- lifecycle ----

    def start(self, forward_mm=0.0, turn_rate=0.0, speed=1.0, gait='crawl',
              lift_mm=DEFAULT_LIFT_MM):
        if self._released:
            raise ValueError('walker released; restart required')
        if self.is_running():
            raise ValueError('walker already running')
        if gait not in ('crawl', 'trot'):
            raise ValueError('gait must be crawl or trot')
        self.update_inputs(forward_mm=forward_mm, turn_rate=turn_rate, speed=speed, lift_mm=lift_mm)
        with self._lock:
            self._gait = gait
            self._last_cycle_name = None
            self._cycles_completed = 0
            self._stop = Event()
            self._fault = None
            self._last_plan_error = None
            self._heartbeat_deadline = self._clock() + HEARTBEAT_TIMEOUT_SECONDS
            self._thread = Thread(target=self._walker_loop, args=(self._stop,), daemon=True)
            self._thread.start()

    def heartbeat(self):
        with self._lock:
            if not self._released:
                self._heartbeat_deadline = self._clock() + HEARTBEAT_TIMEOUT_SECONDS

    def stop(self):
        thread, stop_event = None, None
        with self._lock:
            if self.is_running() and self._stop is not None:
                self._stop.set()
                stop_event = self._stop
                thread = self._thread
        if thread is not None:
            thread.join(timeout=5.0)
        with self._lock:
            # Hold the stand pose when the loop exits — leaves the robot in a
            # four-foot resting position instead of wherever the last cycle
            # ended.
            self._apply_frame(planner.reference_frame())

    def release(self):
        with self._lock:
            self._released = True
            if self._stop is not None:
                self._stop.set()
            thread = self._thread
        if thread is not None:
            thread.join(timeout=2.0)
        for channels in (hardware.resolve_leg(name) for name in hardware.LEG_SIGNS):
            self._bus.release(channels['thigh'])
            self._bus.release(channels['knee'])
            self._positions[channels['thigh']] = None
            self._positions[channels['knee']] = None

    # ---- worker ----

    def _walker_loop(self, stop_event):
        try:
            while not stop_event.is_set():
                if self._heartbeat_expired():
                    break
                with self._lock:
                    fwd = self._forward_mm
                    turn = self._turn_rate
                    spd = self._speed
                    lift = self._lift_mm
                    scale = dict(self._stride_scale)
                    gait = self._gait
                # Turn only *reduces* the inner side; outer stays at `fwd`.
                # The previous symmetric mix (`fwd * (1 ± turn)`) amplified the
                # outer side past the slider's own bound and crashed IK (e.g.
                # fwd=110, turn=+0.2 → stride_right=132, foot x=122 > 119mm
                # reach). Mental model: forward = top wheel speed, turn = how
                # much the inner wheel slows down.
                inner = fwd * (1 - abs(turn))
                stride_left, stride_right = (inner, fwd) if turn >= 0 else (fwd, inner)
                # Zero-input short-circuit: hold stand pose instead of running
                # a full null cycle. Keeps the loop responsive to Start→idle→
                # Stop sequences without waiting multi-second null cycles.
                if abs(stride_left) < 0.5 and abs(stride_right) < 0.5:
                    self._apply_frame(planner.reference_frame())
                    stop_event.wait(0.1)
                    continue
                try:
                    kwargs = dict(stride_left_mm=stride_left,
                                  stride_right_mm=stride_right,
                                  speed=spd, lift_mm=lift)
                    if gait == 'trot':
                        cycle = planner.trot_cycle(stride_scale=scale, **kwargs)
                    else:
                        cycle = planner.arcing_cycle(**kwargs)
                except planner.PlanError as error:
                    # Infeasible parameters (e.g. servo range or polygon). Hold
                    # the stand pose for a tick and keep looping — operator can
                    # adjust sliders to escape.
                    with self._lock:
                        self._last_plan_error = str(error)
                    self._apply_frame(planner.reference_frame())
                    stop_event.wait(0.1)
                    continue
                with self._lock:
                    self._last_cycle_name = cycle.name
                    self._last_plan_error = None
                self._play(cycle, stop_event)
                with self._lock:
                    self._cycles_completed += 1
        except Exception as error:
            with self._lock:
                self._fault = '%s: %s' % (type(error).__name__, error)
        finally:
            # On loop exit, snap to the stand pose so the robot doesn't end
            # mid-swing. The explicit stop() path also does this; this handles
            # heartbeat timeout + fault paths.
            if not self._released:
                try:
                    self._apply_frame(planner.reference_frame())
                except Exception:
                    pass

    def _heartbeat_expired(self):
        if self._clock() > self._heartbeat_deadline:
            with self._lock:
                self._fault = 'heartbeat_timeout'
            return True
        return False

    def _play(self, plan, stop_event):
        """Play a plan's frames at its scheduled cadence. Stops between
        frames if the stop event fires OR the heartbeat expires — always
        completes the current frame to leave the robot in a defined pose."""
        start = self._clock()
        for frame in plan.frames:
            if stop_event.is_set():
                return
            if self._heartbeat_expired():
                stop_event.set()
                return
            target = start + frame.t
            remaining = target - self._clock()
            if remaining > 0:
                stop_event.wait(remaining)
            if stop_event.is_set():
                return
            self._apply_frame(frame)

    def _apply_frame(self, frame):
        if self._released:
            return
        for leg, cmd in frame.legs.items():
            sign = hardware.LEG_SIGNS[leg]
            channels = hardware.resolve_leg(leg)
            thigh = sign * cmd.thigh_deg
            knee = sign * cmd.knee_deg
            self._bus.set_angle(channels['thigh'], thigh)
            self._bus.set_angle(channels['knee'], knee)
            self._positions[channels['thigh']] = thigh
            self._positions[channels['knee']] = knee


def create_app(bus):
    walker = Walker(bus)

    app = Flask(__name__)
    app.config['MAX_CONTENT_LENGTH'] = 2048
    app.config['WALKTESTER_BUS'] = bus
    app.config['WALKTESTER_WALKER'] = walker

    @app.errorhandler(ValueError)
    def _invalid(error):
        return jsonify(error=str(error)), 400

    @app.get('/health')
    def _health():
        return jsonify({'healthy': True, 'armed': True, 'mode': 'walktester'})

    @app.get('/state')
    def _state():
        return jsonify(walker.state())

    @app.post('/start')
    def _start():
        data = request.get_json(silent=True) or {}
        walker.start(
            forward_mm=data.get('forward_mm', 0.0),
            turn_rate=data.get('turn_rate', 0.0),
            speed=data.get('speed', 1.0),
            gait=data.get('gait', 'crawl'),
            lift_mm=data.get('lift_mm', DEFAULT_LIFT_MM),
        )
        return jsonify(walker.state())

    @app.post('/control')
    def _control():
        data = request.get_json(silent=True) or {}
        if 'gait' in data:
            raise ValueError('select gait through /start while stopped')
        walker.update_inputs(
            forward_mm=data.get('forward_mm'),
            turn_rate=data.get('turn_rate'),
            speed=data.get('speed'),
            lift_mm=data.get('lift_mm'),
            stride_scale=data.get('stride_scale'),
        )
        return jsonify(walker.state())

    @app.post('/pose')
    def _pose():
        data = request.get_json(silent=True)
        if not isinstance(data, dict):
            raise ValueError('Expected a JSON object with thigh and/or knee.')
        walker.update_stand_pose(thigh=data.get('thigh'), knee=data.get('knee'))
        return jsonify(walker.state())

    @app.post('/offset')
    def _offset():
        data = request.get_json(silent=True)
        if not isinstance(data, dict):
            raise ValueError('Expected a JSON object with leg, joint, offset.')
        walker.update_leg_offset(data.get('leg'), data.get('joint'), data.get('offset'))
        return jsonify(walker.state())

    @app.post('/heartbeat')
    def _heartbeat():
        walker.heartbeat()
        return jsonify(walker.state())

    @app.post('/stop')
    def _stop():
        walker.stop()
        return jsonify(walker.state())

    @app.post('/release')
    def _release():
        walker.release()
        return jsonify(walker.state())

    @app.get('/')
    def _index():
        return Response(_PAGE, mimetype='text/html')

    return app


def release_all(app):
    app.config['WALKTESTER_WALKER'].release()


_PAGE = r'''<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>BRICQ walktester</title>
<style>
:root{color-scheme:dark}*{box-sizing:border-box}body{font:16px system-ui;background:#101827;color:#edf2fa;max-width:720px;margin:28px auto;padding:0 18px}p{color:#bac8da;line-height:1.5}section{background:#1c293c;border:1px solid #34455d;border-radius:14px;padding:20px;margin:16px 0}h2{margin:0 0 12px}label{display:block;margin:14px 0 4px;color:#bac8da;font-size:13px}label span{float:right;color:#edf2fa;font-size:14px;font-variant-numeric:tabular-nums}input[type=range]{width:100%;accent-color:#60a5fa}button{font:inherit;background:#15803d;color:white;border:0;border-radius:8px;padding:14px 28px;margin:16px 10px 0 0;cursor:pointer;font-weight:600}button.stop{background:#b91c1c}button.release{background:#7f1d1d}:disabled{opacity:.5;cursor:not-allowed}#status{min-height:1.5em;color:#fde68a}.pill{display:inline-block;background:#0b1220;border:1px solid #34455d;padding:3px 10px;border-radius:999px;margin:0 6px 0 0;font-size:12px}.pill.ok{color:#86efac;border-color:#15803d}.pill.bad{color:#fca5a5;border-color:#b91c1c}code{background:#0b1220;padding:2px 6px;border-radius:4px;font-size:12px}
</style>
<h1>walktester</h1>
<p>Continuous crawl or diagonal-pair trot. Steer live with the sliders. Turn works by differential stride — robot rotates by whatever the physical feet do. World position is NOT tracked. Keep the browser tab in focus; heartbeat auto-pings every 500ms.</p>
<p id="status" role="status">Loading…</p>

<section>
<h2>State</h2>
<div id="pills"></div>
<div style="margin-top:10px"><code id="fp">—</code></div>
<button id="release-btn" class="release" type="button">Release (E-STOP, latched)</button>
</section>

<section>
<h2>Drive</h2>
<label for="gait">Gait (change while stopped)</label>
<select id="gait"><option value="crawl">Crawl</option><option value="trot">Trot (experimental)</option></select>
<p id="trot-note" hidden>Trot lifts diagonal pairs together and needs dynamic balance. Test with the body supported first; start with a small stride. Static stability is not guaranteed.</p>
<label for="forward">Forward (mm/cycle) <span id="forward-val">0</span></label>
<input id="forward" type="range" min="-110" max="110" step="1" value="0">
<label for="turn">Turn (−left / +right) <span id="turn-val">0.00</span></label>
<input id="turn" type="range" min="-1" max="1" step="0.05" value="0">
<label for="speed">Speed × <span id="speed-val">1.0</span></label>
<input id="speed" type="range" min="0.5" max="3.0" step="0.1" value="1.0">
<label for="lift">Foot lift (mm) <span id="lift-val">10</span></label>
<input id="lift" type="range" min="1" max="40" step="1" value="10">
<p>Lower foot lift if a knee reaches its limit. Check that the feet still clear the ground.</p>
<button id="start-btn" type="button">Start walking</button>
<button id="stop-btn" class="stop" type="button" disabled>Stop</button>
</section>

<section>
<h2>Per-leg trot stride scale</h2>
<p>Only applies to the trot gait. Bump a leg up if it's visibly under-swinging (loose belt, weaker servo, binding) or down if it's overshooting. Scaled stride is still preflighted — if a scale pushes a leg out of reach the walker holds the stand pose and shows the plan error.</p>
<label for="scale-fl">Front-left × <span id="scale-fl-val">1.00</span></label>
<input id="scale-fl" type="range" min="0.5" max="2.0" step="0.05" value="1.0">
<label for="scale-fr">Front-right × <span id="scale-fr-val">1.00</span></label>
<input id="scale-fr" type="range" min="0.5" max="2.0" step="0.05" value="1.0">
<label for="scale-bl">Back-left × <span id="scale-bl-val">1.00</span></label>
<input id="scale-bl" type="range" min="0.5" max="2.0" step="0.05" value="1.0">
<label for="scale-br">Back-right × <span id="scale-br-val">1.00</span></label>
<input id="scale-br" type="range" min="0.5" max="2.0" step="0.05" value="1.0">
</section>

<section>
<h2>Stand pose calibration</h2>
<p>Same calibration file as <code>bricq stand</code> — changes save instantly and persist across <code>bricq update</code>. Adjust while stopped to see the pose; adjust while walking to retune mid-cycle (new base takes effect on the next cycle).</p>
<label for="pose-thigh">Thigh (all legs) <span id="pose-thigh-val">0°</span></label>
<input id="pose-thigh" type="range" min="-90" max="90" step="1" value="0">
<label for="pose-knee">Knee (all legs) <span id="pose-knee-val">0°</span></label>
<input id="pose-knee" type="range" min="-90" max="90" step="1" value="0">
</section>

<section>
<h2>Per-leg leveling</h2>
<p>Added on top of the stand pose above. Use small steps to level the four feet. Saved to the same calibration file.</p>
<div id="leveling"></div>
</section>

<script>
const forwardEl=document.getElementById('forward');
const turnEl=document.getElementById('turn');
const speedEl=document.getElementById('speed');
const liftEl=document.getElementById('lift');
const gaitEl=document.getElementById('gait');
gaitEl.addEventListener('change',()=>{document.getElementById('trot-note').hidden=gaitEl.value!=='trot';});
const forwardVal=document.getElementById('forward-val');
const turnVal=document.getElementById('turn-val');
const speedVal=document.getElementById('speed-val');
const startBtn=document.getElementById('start-btn');
const stopBtn=document.getElementById('stop-btn');
const releaseBtn=document.getElementById('release-btn');
const pills=document.getElementById('pills');
const fpEl=document.getElementById('fp');
const statusEl=document.getElementById('status');
const scaleEls={'front-left':'scale-fl','front-right':'scale-fr','back-left':'scale-bl','back-right':'scale-br'};
const poseThighEl=document.getElementById('pose-thigh');
const poseKneeEl=document.getElementById('pose-knee');
const poseThighVal=document.getElementById('pose-thigh-val');
const poseKneeVal=document.getElementById('pose-knee-val');
const levelingEl=document.getElementById('leveling');
const fmtDeg=a=>`${a>0?'+':''}${a}°`;
let running=false;
let released=false;
let heartbeatTimer=null;
let levelingBuilt=false;

function showControls(){
  forwardVal.textContent=forwardEl.value;
  turnVal.textContent=Number(turnEl.value).toFixed(2);
  speedVal.textContent=Number(speedEl.value).toFixed(1);
  document.getElementById('lift-val').textContent=liftEl.value;
  for(const [leg,id] of Object.entries(scaleEls)){
    document.getElementById(id+'-val').textContent=Number(document.getElementById(id).value).toFixed(2);
  }
}
forwardEl.addEventListener('input',()=>{showControls();pushControl();});
turnEl.addEventListener('input',()=>{showControls();pushControl();});
speedEl.addEventListener('input',()=>{showControls();pushControl();});
liftEl.addEventListener('input',()=>{showControls();pushControl();});
for(const id of Object.values(scaleEls)){
  document.getElementById(id).addEventListener('input',()=>{showControls();pushControl();});
}

function payload(){
  const scale={};
  for(const [leg,id] of Object.entries(scaleEls))scale[leg]=Number(document.getElementById(id).value);
  return {forward_mm:Number(forwardEl.value),turn_rate:Number(turnEl.value),speed:Number(speedEl.value),lift_mm:Number(liftEl.value),stride_scale:scale};
}

async function post(path,body){
  const r=await fetch(path,{method:'POST',headers:body?{'Content-Type':'application/json'}:{},body:body?JSON.stringify(body):null});
  const data=await r.json();
  if(!r.ok)throw Error(data.error||'request failed');
  return data;
}
async function get(path){
  const r=await fetch(path,{cache:'no-store'});
  const data=await r.json();
  if(!r.ok)throw Error(data.error||'request failed');
  return data;
}

async function pushControl(){
  if(!running)return;
  try{renderState(await post('/control',payload()));}catch(e){statusEl.textContent='control failed: '+e.message;}
}

async function sendPose(body){
  try{renderState(await post('/pose',body));statusEl.textContent='Stand pose saved.';}
  catch(e){statusEl.textContent='pose failed: '+e.message;try{renderState(await get('/state'));}catch(_){}}
}
async function sendOffset(leg,joint,value){
  try{renderState(await post('/offset',{leg,joint,offset:value}));statusEl.textContent=`${leg} ${joint} offset saved (${fmtDeg(value)}).`;}
  catch(e){statusEl.textContent='offset failed: '+e.message;try{renderState(await get('/state'));}catch(_){}}
}
poseThighEl.addEventListener('input',()=>{poseThighVal.textContent=fmtDeg(Number(poseThighEl.value))+' (preview)';});
poseKneeEl .addEventListener('input',()=>{poseKneeVal .textContent=fmtDeg(Number(poseKneeEl .value))+' (preview)';});
poseThighEl.addEventListener('change',()=>sendPose({thigh:Number(poseThighEl.value)}));
poseKneeEl .addEventListener('change',()=>sendPose({knee: Number(poseKneeEl .value)}));

function buildLeveling(state){
  const legs=Object.keys(state.leg_offsets).sort();
  const [lo,hi]=state.offset_range;
  for(const leg of legs){
    const panel=document.createElement('div');
    const title=document.createElement('h3');title.textContent=leg;title.style.margin='12px 0 4px';panel.appendChild(title);
    for(const joint of ['thigh','knee']){
      const key=`off-${leg}-${joint}`;
      const row=document.createElement('div');
      row.innerHTML=`<label for="${key}">${joint} offset <span id="${key}-val"></span></label>
        <input id="${key}" type="range" min="${lo}" max="${hi}" step="1" value="0">`;
      panel.appendChild(row);
      const slider=row.querySelector('input');
      slider.addEventListener('input',()=>{document.getElementById(key+'-val').textContent=fmtDeg(Number(slider.value))+' (preview)';});
      slider.addEventListener('change',()=>sendOffset(leg,joint,Number(slider.value)));
    }
    levelingEl.appendChild(panel);
  }
  levelingBuilt=true;
}
function refreshCalibration(state){
  if(!levelingBuilt)buildLeveling(state);
  if(document.activeElement!==poseThighEl)poseThighEl.value=state.stand_pose.thigh;
  if(document.activeElement!==poseKneeEl )poseKneeEl .value=state.stand_pose.knee;
  poseThighVal.textContent=fmtDeg(state.stand_pose.thigh);
  poseKneeVal .textContent=fmtDeg(state.stand_pose.knee);
  for(const [leg,joints] of Object.entries(state.leg_offsets)){
    for(const [joint,value] of Object.entries(joints)){
      const key=`off-${leg}-${joint}`;
      const el=document.getElementById(key);
      if(el&&document.activeElement!==el)el.value=value;
      const lbl=document.getElementById(key+'-val');
      if(lbl)lbl.textContent=fmtDeg(value);
    }
  }
}

function renderState(s){
  running=!!s.running;
  released=!!s.released;
  const addPill=(text,cls)=>{const p=document.createElement('span');p.className='pill'+(cls?' '+cls:'');p.textContent=text;pills.appendChild(p);};
  pills.innerHTML='';
  addPill(running?'walking':'stopped',running?'ok':'');
  if(released)addPill('released','bad');
  if(s.fault)addPill('fault: '+s.fault,'bad');
  addPill('cycles: '+s.cycles_completed);
  if(s.last_cycle_name)addPill(s.last_cycle_name);
  if(s.last_plan_error)addPill('plan error: '+s.last_plan_error,'bad');
  fpEl.textContent='fingerprint '+(s.current_fingerprint||'—');
  startBtn.disabled=running||released;
  stopBtn.disabled=!running;
  releaseBtn.disabled=released;
  gaitEl.disabled=running||released;
  if(running)gaitEl.value=s.gait;
  document.getElementById('trot-note').hidden=gaitEl.value!=='trot';
  addPill('gait: '+s.gait);
  if(s.stand_pose&&s.leg_offsets)refreshCalibration(s);
}

startBtn.addEventListener('click',async()=>{
  try{
    renderState(await post('/start',{...payload(),gait:gaitEl.value}));
    statusEl.textContent='Walking. Adjust sliders live. Hit Stop for a clean four-foot halt.';
    heartbeatTimer=setInterval(()=>{post('/heartbeat',null).catch(()=>{});},500);
  }catch(e){statusEl.textContent='start failed: '+e.message;}
});
stopBtn.addEventListener('click',async()=>{
  try{
    renderState(await post('/stop',null));
    statusEl.textContent='Stopped on the next frame. Robot holds stand pose.';
    if(heartbeatTimer){clearInterval(heartbeatTimer);heartbeatTimer=null;}
  }catch(e){statusEl.textContent='stop failed: '+e.message;}
});
releaseBtn.addEventListener('click',async()=>{
  try{
    renderState(await post('/release',null));
    statusEl.textContent='Released. Restart walktester to re-enable writes.';
    if(heartbeatTimer){clearInterval(heartbeatTimer);heartbeatTimer=null;}
  }catch(e){statusEl.textContent='release failed: '+e.message;}
});

setInterval(async()=>{try{renderState(await get('/state'));}catch(_){}},500);
(async()=>{
  try{
    const s=await get('/state');
    if(s.stride_scale){for(const [leg,id] of Object.entries(scaleEls)){if(s.stride_scale[leg]!=null)document.getElementById(id).value=s.stride_scale[leg];}}
    renderState(s);showControls();
    statusEl.textContent='Ready. Pick forward/turn/speed, hit Start.';
  }catch(e){statusEl.textContent=e.message;}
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

    print('walktester running — open:', flush=True)
    print('  USB   http://10.12.194.1:5000', flush=True)
    print('  Wi-Fi http://bricq.local:5000', flush=True)
    try:
        app.run(host='0.0.0.0', port=5000, threaded=True, debug=False)
    finally:
        release_all(app)


if __name__ == '__main__':
    main()
