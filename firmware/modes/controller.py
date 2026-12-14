"""BRICQ phone controller: dual-stick tank-steer drive, wiggle, weight shift.

Mobile-first landscape UI. Shares planner + runner with walktester and holds
the same calibration file (so stand/walktester tuning carries over).

Controls
--------
- Left stick  Y: left-pair stride  (forward +, reverse -)
- Right stick Y: right-pair stride (forward +, reverse -)
    Both up = forward. One up / one down = pivot. Diff = turn radius.
- Wiggle button: short lateral sway (only when stopped).
- Front / Back vertical sliders: when standing (not cycling), lower that
  pair's toe z by the slider value in mm. Transient — not written to
  calibration. Use `bricq stand` for permanent leveling.

Fixed speed (1.5x) and lift (20 mm) — one less thing to fiddle with on a
phone. Flip to the walktester mode if you need those exposed.

Connecting a phone
------------------
1. Easiest — same Wi-Fi:  put the Pi on a 2.4 GHz network your phone also
   sees, then open `http://<Pi IP>:5000` (get the IP with `bricq status`).
2. Phone hotspot (best for taking the robot out):  turn on your phone's
   mobile hotspot (2.4 GHz, WPA2-PSK, UTF-8 SSID), then from the laptop
   over USB run `bricq wifi manual` on the Pi and enter the hotspot SSID +
   password. After the Pi joins, `bricq status` prints its IP on the
   hotspot network — open that in the phone browser.
3. `bricq.local` works on the phone only if its browser speaks mDNS
   (iOS/macOS yes by default, most Android yes on recent versions).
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


# Stick magnitude → stride in mm. Preflight still catches infeasible combos;
# past the thigh's kinematic wall extra stride only straightens the knee.
STRIDE_MAX_MM = 90.0

# Spot-style trot (IK-free, direct joint oscillation). No ground contact
# simulation — thighs sweep sinusoidally, knees tuck during swing. Amplitude
# is derived from the same stick (mm → deg via SPOT_AMP_PER_MM) so the Spot
# toggle keeps the same stick feel as trot/crawl. Separate dial exposed as
# `spot_scale` if you want a different "step size" without re-pushing sticks.
SPOT_AMP_PER_MM = 0.45    # 90mm stick → 40.5° thigh sweep; plenty for show.
SPOT_KNEE_LIFT_DEG = 28   # peak knee flex during the swing half.
SPOT_SCALE_RANGE = (0.3, 1.5)
SPOT_PHASES = {
    'front-left':  0.0,
    'back-right':  0.0,
    'front-right': math.pi,
    'back-left':   math.pi,
}

# Fixed pace / lift — mobile UI stays simple. Tune here if the robot needs it.
FIXED_SPEED = 1.5
FIXED_LIFT_MM = 20.0

# Weight-shift sliders: positive value pushes that pair's foot DOWN in the
# hip frame, i.e. that end of the body rises (CoM shifts toward the other
# end). Symmetric about zero.
BIAS_RANGE_MM = (-20.0, 20.0)

HEARTBEAT_TIMEOUT_SECONDS = 2.0

# Dead-zone for the joysticks: anything below this magnitude snaps to zero,
# so a slightly-off-center thumb doesn't dribble strides at 2–3 mm.
STICK_DEADZONE = 0.08

FRONT_LEGS = ('front-left', 'front-right')
BACK_LEGS = ('back-left', 'back-right')


class Driver:
    """Tank-steer drive loop + stand bias + wiggle, modeled on walktester.Walker."""

    def __init__(self, bus, clock=time.monotonic):
        self._bus = bus
        self._clock = clock
        self._lock = Lock()
        self._thread = None
        self._stop = None
        self._released = False
        self._fault = None
        self._left_y = 0.0
        self._right_y = 0.0
        self._front_bias = 0.0
        self._back_bias = 0.0
        self._gait = 'trot'
        self._spot_scale = 1.0
        self._wiggle_requested = False
        self._wiggling = False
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
                'left_y': self._left_y,
                'right_y': self._right_y,
                'front_bias_mm': self._front_bias,
                'back_bias_mm': self._back_bias,
                'bias_range_mm': list(BIAS_RANGE_MM),
                'stride_max_mm': STRIDE_MAX_MM,
                'gait': self._gait,
                'spot_scale': self._spot_scale,
                'spot_scale_range': list(SPOT_SCALE_RANGE),
                'wiggling': self._wiggling,
                'cycles_completed': self._cycles_completed,
                'last_cycle_name': self._last_cycle_name,
                'last_plan_error': self._last_plan_error,
                'current_fingerprint': runner.fingerprint(),
                'positions': dict(self._positions),
                'stand_pose': dict(hardware.STAND_POSE),
            }

    # ---- control inputs ----

    def _clamp_axis(self, value, label):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError('%s must be a finite number' % label)
        return max(-1.0, min(1.0, float(value)))

    def _clamp_bias(self, value, label):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError('%s must be a finite number' % label)
        lo, hi = BIAS_RANGE_MM
        return max(lo, min(hi, float(value)))

    def update_sticks(self, left_y=None, right_y=None):
        with self._lock:
            if left_y is not None:
                self._left_y = self._clamp_axis(left_y, 'left_y')
            if right_y is not None:
                self._right_y = self._clamp_axis(right_y, 'right_y')

    def update_bias(self, front=None, back=None):
        with self._lock:
            if front is not None:
                self._front_bias = self._clamp_bias(front, 'front')
            if back is not None:
                self._back_bias = self._clamp_bias(back, 'back')

    def update_spot_scale(self, value):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError('spot_scale must be a finite number')
        lo, hi = SPOT_SCALE_RANGE
        with self._lock:
            self._spot_scale = max(lo, min(hi, float(value)))

    def request_wiggle(self):
        with self._lock:
            if not self.is_running():
                raise ValueError('driver not running')
            if self._released:
                raise ValueError('driver released')
            if self._wiggling:
                raise ValueError('already wiggling')
            self._wiggle_requested = True

    # ---- lifecycle ----

    def start(self, gait='trot'):
        if self._released:
            raise ValueError('driver released; restart required')
        if self.is_running():
            raise ValueError('driver already running')
        if gait not in ('crawl', 'trot', 'spot'):
            raise ValueError('gait must be crawl, trot, or spot')
        with self._lock:
            self._gait = gait
            self._left_y = 0.0
            self._right_y = 0.0
            self._cycles_completed = 0
            self._last_cycle_name = None
            self._last_plan_error = None
            self._fault = None
            self._stop = Event()
            self._heartbeat_deadline = self._clock() + HEARTBEAT_TIMEOUT_SECONDS
            self._thread = Thread(target=self._driver_loop, args=(self._stop,), daemon=True)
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
            # Snap to biased hold pose on exit, not wherever the last cycle landed.
            try:
                self._apply_frame(self._biased_hold_frame())
            except planner.PlanError:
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

    def _heartbeat_expired(self):
        if self._clock() > self._heartbeat_deadline:
            with self._lock:
                self._fault = 'heartbeat_timeout'
            return True
        return False

    def _snapshot(self):
        with self._lock:
            return (self._left_y, self._right_y, self._gait,
                    self._front_bias, self._back_bias, self._wiggle_requested,
                    self._spot_scale)

    def _driver_loop(self, stop_event):
        try:
            while not stop_event.is_set():
                if self._heartbeat_expired():
                    break
                left_y, right_y, gait, _, _, wiggle, spot_scale = self._snapshot()
                if wiggle:
                    with self._lock:
                        self._wiggle_requested = False
                        self._wiggling = True
                    try:
                        self._play(self._wiggle_plan(), stop_event)
                    except planner.PlanError as error:
                        with self._lock:
                            self._last_plan_error = str(error)
                    finally:
                        with self._lock:
                            self._wiggling = False
                    continue
                stride_left = self._stick_to_stride(left_y)
                stride_right = self._stick_to_stride(right_y)
                if abs(stride_left) < 0.5 and abs(stride_right) < 0.5:
                    try:
                        self._apply_frame(self._biased_hold_frame())
                    except planner.PlanError as error:
                        with self._lock:
                            self._last_plan_error = str(error)
                        self._apply_frame(planner.reference_frame())
                    stop_event.wait(0.05)
                    continue
                try:
                    if gait == 'spot':
                        cycle = self._spot_plan(stride_left, stride_right,
                                                FIXED_SPEED, spot_scale)
                    else:
                        kwargs = dict(stride_left_mm=stride_left,
                                      stride_right_mm=stride_right,
                                      speed=FIXED_SPEED, lift_mm=FIXED_LIFT_MM)
                        cycle = (planner.trot_cycle(**kwargs) if gait == 'trot'
                                 else planner.arcing_cycle(**kwargs))
                except planner.PlanError as error:
                    with self._lock:
                        self._last_plan_error = str(error)
                    try:
                        self._apply_frame(self._biased_hold_frame())
                    except planner.PlanError:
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
            if not self._released:
                try:
                    self._apply_frame(self._biased_hold_frame())
                except Exception:
                    try:
                        self._apply_frame(planner.reference_frame())
                    except Exception:
                        pass

    def _stick_to_stride(self, axis_value):
        magnitude = abs(axis_value)
        if magnitude < STICK_DEADZONE:
            return 0.0
        # Rescale the live range so the dead zone doesn't create a dead step.
        scaled = (magnitude - STICK_DEADZONE) / (1.0 - STICK_DEADZONE)
        return math.copysign(scaled * STRIDE_MAX_MM, axis_value)

    def _biased_hold_frame(self):
        """Reference pose with each pair's toe z offset by its bias slider."""
        with self._lock:
            front, back = self._front_bias, self._back_bias
        legs = {}
        for leg in hardware.LEG_SIGNS:
            x, z = planner.REF_TOE[leg]
            bias = front if leg in FRONT_LEGS else back
            legs[leg] = planner.leg_command(leg, x, z + bias)
        return planner.Frame(t=0.0, legs=legs)

    def _spot_plan(self, stride_left_mm, stride_right_mm, speed, scale):
        """IK-free trot. Thighs oscillate as a sine in planner-space; knees
        tuck during swing (positive half) and hold at stand during stance.
        Diagonal pairs are 180° out of phase.

        No ground-contact simulation and no IK: the foot sweeps through an
        arc defined by the joint angles alone. That's exactly how a Spot-style
        gait works — the feet land wherever the geometry puts them, and
        traction does the rest. Preflight still catches out-of-range servo
        commands (the only safety check left when IK is off the table).

        `scale` is a user-exposed multiplier on amplitude (stick stays the
        same; this lets you tune step size without touching sticks)."""
        amp_left = stride_left_mm * SPOT_AMP_PER_MM * scale
        amp_right = stride_right_mm * SPOT_AMP_PER_MM * scale
        knee_lift = SPOT_KNEE_LIFT_DEG * abs(scale)
        duration = (2 * planner.TROT_HALF_SECONDS) / speed
        steps = max(8, int(math.ceil(duration * planner.HZ)))
        frames = []
        for i in range(steps + 1):
            u = i / steps
            theta = 2 * math.pi * u
            legs = {}
            for leg in hardware.LEG_SIGNS:
                amp = amp_left if leg in ('front-left', 'back-left') else amp_right
                phase = SPOT_PHASES[leg]
                # Planner-space joint deltas. Thigh is signed (forward/back
                # swing); knee tuck is positive-only (lift during swing half).
                thigh_planner = amp * math.sin(theta + phase)
                knee_planner = knee_lift * max(0.0, math.sin(theta + phase))
                # Convert planner-space deltas to servo-space via SERVO_FLIP,
                # matching how planner.leg_command does it.
                du = math.radians(thigh_planner) * planner.SERVO_FLIP[leg]['thigh']
                dv = math.radians(knee_planner) * planner.SERVO_FLIP[leg]['knee']
                base = hardware.stand_pose_for(leg)
                thigh_cmd = int(round(base['thigh'] + math.degrees(du)))
                knee_cmd = int(round(base['knee'] + math.degrees(dv)))
                legs[leg] = planner.LegCommand(thigh_cmd, knee_cmd)
            frames.append(planner.Frame(t=u * duration, legs=legs))
        plan = planner.Plan(
            'spot[L%+.1f R%+.1f @%.1fx s%.2f]'
            % (stride_left_mm, stride_right_mm, speed, scale),
            planner.HZ, frames)
        planner.preflight(plan)
        return plan

    def _wiggle_plan(self):
        """A short lateral sway: lift each side alternately a couple of times.
        Everything stays at REF in x — no body translation."""
        hz = planner.HZ
        duration = 2.4
        steps = int(duration * hz)
        sway_mm = 12.0
        cycles = 2
        frames = []
        for i in range(steps + 1):
            u = i / steps
            sway = sway_mm * math.sin(cycles * 2 * math.pi * u)
            legs = {}
            for leg in hardware.LEG_SIGNS:
                x, z = planner.REF_TOE[leg]
                # Positive sway raises left side; negative raises right.
                side = +1 if leg.endswith('left') else -1
                legs[leg] = planner.leg_command(leg, x, z - side * sway)
            frames.append(planner.Frame(t=i / hz, legs=legs))
        plan = planner.Plan('wiggle', hz, frames)
        planner.preflight(plan)
        return plan

    def _play(self, plan, stop_event):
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
    driver = Driver(bus)

    app = Flask(__name__)
    app.config['MAX_CONTENT_LENGTH'] = 2048
    app.config['CONTROLLER_BUS'] = bus
    app.config['CONTROLLER_DRIVER'] = driver

    @app.errorhandler(ValueError)
    def _invalid(error):
        return jsonify(error=str(error)), 400

    @app.get('/health')
    def _health():
        return jsonify({'healthy': True, 'armed': True, 'mode': 'controller'})

    @app.get('/state')
    def _state():
        return jsonify(driver.state())

    @app.post('/start')
    def _start():
        data = request.get_json(silent=True) or {}
        driver.start(gait=data.get('gait', 'trot'))
        return jsonify(driver.state())

    @app.post('/sticks')
    def _sticks():
        data = request.get_json(silent=True) or {}
        driver.update_sticks(left_y=data.get('left_y'), right_y=data.get('right_y'))
        return jsonify(driver.state())

    @app.post('/bias')
    def _bias():
        data = request.get_json(silent=True) or {}
        driver.update_bias(front=data.get('front'), back=data.get('back'))
        return jsonify(driver.state())

    @app.post('/spot_scale')
    def _spot_scale():
        data = request.get_json(silent=True) or {}
        if 'value' not in data:
            raise ValueError('expected {"value": <number>}')
        driver.update_spot_scale(data['value'])
        return jsonify(driver.state())

    @app.post('/wiggle')
    def _wiggle():
        driver.request_wiggle()
        return jsonify(driver.state())

    @app.post('/heartbeat')
    def _heartbeat():
        driver.heartbeat()
        return jsonify(driver.state())

    @app.post('/stop')
    def _stop():
        driver.stop()
        return jsonify(driver.state())

    @app.post('/release')
    def _release():
        driver.release()
        return jsonify(driver.state())

    @app.get('/')
    def _index():
        return Response(_PAGE, mimetype='text/html')

    @app.get('/manifest.json')
    def _manifest():
        return jsonify({
            'name': 'BRICQ Controller',
            'short_name': 'BRICQ',
            'display': 'fullscreen',
            'orientation': 'landscape',
            'start_url': '/',
            'scope': '/',
            'background_color': '#0b1220',
            'theme_color': '#0b1220',
            # Inline SVG data-URI icon so no extra files to deploy.
            'icons': [{
                'src': ('data:image/svg+xml;utf8,'
                        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 192 192">'
                        '<rect width="192" height="192" rx="36" fill="%230b1220"/>'
                        '<circle cx="64" cy="112" r="28" fill="%232563eb"/>'
                        '<circle cx="128" cy="112" r="28" fill="%232563eb"/>'
                        '<text x="96" y="68" font-size="40" font-family="system-ui"'
                        ' font-weight="700" fill="%23edf2fa" text-anchor="middle">BRICQ</text>'
                        '</svg>'),
                'sizes': '192x192',
                'type': 'image/svg+xml',
                'purpose': 'any',
            }],
        })

    return app


def release_all(app):
    app.config['CONTROLLER_DRIVER'].release()


_PAGE = r'''<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="black-translucent">
<meta name="theme-color" content="#0b1220">
<link rel="manifest" href="/manifest.json">
<title>BRICQ controller</title>
<style>
:root{color-scheme:dark}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent;-webkit-user-select:none;user-select:none}
html,body{margin:0;padding:0;height:100vh;height:100dvh;overflow:hidden;background:#0b1220;color:#edf2fa;font:14px/1.3 system-ui,sans-serif;touch-action:none;overscroll-behavior:none}
.rotate-hint{display:none;position:fixed;inset:0;background:#0b1220;padding:30px;text-align:center}
.rotate-hint strong{font-size:22px}
@media (orientation:portrait){.rotate-hint{display:flex;align-items:center;justify-content:center}}
.app{display:grid;grid-template-rows:auto 1fr;height:100%}
.topbar{display:flex;gap:8px;align-items:center;padding:6px 10px;background:#15213a;border-bottom:1px solid #253352}
.topbar button{font:600 13px system-ui;color:#fff;background:#2563eb;border:0;border-radius:8px;padding:8px 14px;cursor:pointer}
.topbar button.stop{background:#b91c1c}
.topbar button.release{background:#7f1d1d}
.topbar button:disabled{opacity:.4;cursor:not-allowed}
.topbar .fill{flex:1}
.pill{display:inline-block;padding:2px 8px;border-radius:999px;background:#0b1220;border:1px solid #334155;font-size:11px;letter-spacing:.3px}
.pill.ok{color:#86efac;border-color:#15803d}
.pill.bad{color:#fca5a5;border-color:#b91c1c}
.main{display:grid;grid-template-columns:1fr auto 1fr;gap:12px;padding:14px 18px 18px;min-height:0}
.column{display:flex;flex-direction:column;align-items:center;justify-content:center;gap:10px;min-height:0}
.stickbox{position:relative;width:min(44vh,320px);aspect-ratio:1;touch-action:none}
.stick-base{position:absolute;inset:0;border-radius:50%;background:radial-gradient(circle at 50% 50%,#1e2b47 0%,#121a2d 70%);border:2px solid #334d7d;box-shadow:inset 0 4px 10px rgba(0,0,0,.4)}
.stick-thumb{position:absolute;left:50%;top:50%;width:36%;aspect-ratio:1;border-radius:50%;background:radial-gradient(circle at 35% 30%,#67a0ff 0%,#2563eb 60%,#1e40af 100%);box-shadow:0 6px 18px rgba(0,0,0,.45);transform:translate(-50%,-50%);transition:box-shadow .1s}
.stick-label{color:#9fb1ce;font-size:12px;text-transform:uppercase;letter-spacing:1.5px}
.center{display:flex;flex-direction:column;align-items:center;justify-content:center;gap:14px;min-width:150px}
.wiggle{width:140px;height:140px;border-radius:50%;background:radial-gradient(circle at 40% 30%,#22c55e 0%,#15803d 70%,#064e3b 100%);color:#fff;font:700 18px system-ui;border:0;box-shadow:0 8px 24px rgba(0,0,0,.5);cursor:pointer}
.wiggle:active{transform:scale(.96)}
.wiggle:disabled{opacity:.4;cursor:not-allowed}
.gait-toggle{display:flex;background:#1e2b47;border-radius:999px;padding:3px}
.gait-toggle button{background:transparent;color:#9fb1ce;border:0;border-radius:999px;padding:6px 14px;font:600 13px system-ui;cursor:pointer}
.gait-toggle button.on{background:#2563eb;color:#fff}
.gait-toggle button:disabled{opacity:.4}
.bias{display:flex;gap:20px;align-items:stretch}
.bias label{display:flex;flex-direction:column;align-items:center;gap:6px;font-size:11px;color:#9fb1ce;text-transform:uppercase;letter-spacing:1.4px}
.bias input[type=range]{writing-mode:vertical-lr;-webkit-appearance:slider-vertical;appearance:slider-vertical;width:40px;height:40vh;max-height:260px;accent-color:#60a5fa;background:transparent}
.bias .val{font-size:12px;color:#edf2fa;font-variant-numeric:tabular-nums}
.sticklabels{display:flex;justify-content:space-around;width:100%;color:#9fb1ce;font-size:11px;letter-spacing:1.5px;text-transform:uppercase;margin-top:2px}
#status{font-size:11px;color:#fde68a;min-height:1.2em}
</style>

<div class="rotate-hint"><div><strong>Rotate to landscape</strong><br><br>Controller is designed for landscape phones.</div></div>

<div class="app">
  <div class="topbar">
    <span id="status">Connecting…</span>
    <span class="fill"></span>
    <span id="pills"></span>
    <div class="gait-toggle" id="gait-toggle">
      <button data-gait="trot" class="on">Trot</button>
      <button data-gait="crawl">Crawl</button>
      <button data-gait="spot">Spot</button>
    </div>
    <button id="start" type="button">Start</button>
    <button id="stop" class="stop" type="button" disabled>Stop</button>
    <button id="release" class="release" type="button">Release</button>
    <button id="fullscreen" type="button" title="Fullscreen" aria-label="Fullscreen" style="background:#1e2b47;padding:8px 10px">⛶</button>
  </div>

  <div class="main">
    <div class="column">
      <div class="stick-label">left pair</div>
      <div class="stickbox" id="stick-left">
        <div class="stick-base"></div>
        <div class="stick-thumb"></div>
      </div>
    </div>

    <div class="center">
      <button class="wiggle" id="wiggle" type="button">Wiggle</button>
      <div class="bias">
        <label>Front
          <input id="bias-front" type="range" min="-20" max="20" step="1" value="0" orient="vertical">
          <span class="val" id="bias-front-val">0 mm</span>
        </label>
        <label>Back
          <input id="bias-back" type="range" min="-20" max="20" step="1" value="0" orient="vertical">
          <span class="val" id="bias-back-val">0 mm</span>
        </label>
      </div>
      <label id="spot-scale-wrap" hidden style="display:flex;flex-direction:column;align-items:center;gap:4px;font-size:11px;color:#9fb1ce;text-transform:uppercase;letter-spacing:1.4px">Spot stride
        <input id="spot-scale" type="range" min="0.3" max="1.5" step="0.05" value="1.0" style="width:120px;accent-color:#f59e0b">
        <span class="val" id="spot-scale-val">×1.00</span>
      </label>
    </div>

    <div class="column">
      <div class="stick-label">right pair</div>
      <div class="stickbox" id="stick-right">
        <div class="stick-base"></div>
        <div class="stick-thumb"></div>
      </div>
    </div>
  </div>
</div>

<script>
const statusEl=document.getElementById('status');
const pillsEl=document.getElementById('pills');
const startBtn=document.getElementById('start');
const stopBtn=document.getElementById('stop');
const releaseBtn=document.getElementById('release');
const wiggleBtn=document.getElementById('wiggle');
const gaitToggle=document.getElementById('gait-toggle');
const biasFront=document.getElementById('bias-front');
const biasBack=document.getElementById('bias-back');
const biasFrontVal=document.getElementById('bias-front-val');
const biasBackVal=document.getElementById('bias-back-val');
const spotScaleEl=document.getElementById('spot-scale');
const spotScaleVal=document.getElementById('spot-scale-val');
const spotScaleWrap=document.getElementById('spot-scale-wrap');

let running=false, released=false, gait='trot', heartbeatTimer=null;
let lastStickSend=0;
const STICK_SEND_MS=50;

async function post(path, body){
  const r=await fetch(path,{method:'POST',headers:body?{'Content-Type':'application/json'}:{},body:body?JSON.stringify(body):null,cache:'no-store'});
  const data=await r.json();
  if(!r.ok) throw Error(data.error||'request failed');
  return data;
}
async function get(path){
  const r=await fetch(path,{cache:'no-store'});
  const data=await r.json();
  if(!r.ok) throw Error(data.error||'request failed');
  return data;
}

// ---------- Joystick ----------
function makeStick(boxId, onChange){
  const box=document.getElementById(boxId);
  const thumb=box.querySelector('.stick-thumb');
  let active=null;
  let y=0;
  function setThumb(frac){
    y=Math.max(-1,Math.min(1,frac));
    const px=(-y)*0.4*box.clientWidth; // y=+1 pushes thumb UP (negative pixel offset)
    thumb.style.transform=`translate(-50%,calc(-50% + ${-px}px))`;
    onChange(y);
  }
  function setFromEvent(ev){
    const rect=box.getBoundingClientRect();
    const dy=ev.clientY - (rect.top+rect.height/2);
    const r=rect.height/2;
    setThumb(-dy/r);
  }
  box.addEventListener('pointerdown',ev=>{
    active=ev.pointerId;
    box.setPointerCapture(active);
    setFromEvent(ev);
  });
  box.addEventListener('pointermove',ev=>{
    if(ev.pointerId!==active) return;
    setFromEvent(ev);
  });
  function release(ev){
    if(active!=null && ev.pointerId!==active) return;
    try{box.releasePointerCapture(active);}catch(_){}
    active=null;
    setThumb(0);
  }
  box.addEventListener('pointerup',release);
  box.addEventListener('pointercancel',release);
  box.addEventListener('pointerleave',ev=>{if(active!=null)release(ev);});
  return ()=>y;
}

let leftY=0, rightY=0;
function schedule(){
  const now=performance.now();
  if(now-lastStickSend<STICK_SEND_MS) return;
  lastStickSend=now;
  if(!running) return;
  post('/sticks',{left_y:leftY,right_y:rightY}).then(render).catch(e=>setStatus('control: '+e.message));
}
const readLeft=makeStick('stick-left',v=>{leftY=v;schedule();});
const readRight=makeStick('stick-right',v=>{rightY=v;schedule();});

// ---------- Bias ----------
function pushBias(){
  post('/bias',{front:Number(biasFront.value),back:Number(biasBack.value)}).then(render).catch(e=>setStatus('bias: '+e.message));
}
biasFront.addEventListener('input',()=>{biasFrontVal.textContent=biasFront.value+' mm';});
biasBack .addEventListener('input',()=>{biasBackVal .textContent=biasBack .value+' mm';});
biasFront.addEventListener('change',pushBias);
biasBack .addEventListener('change',pushBias);

function pushSpotScale(){
  post('/spot_scale',{value:Number(spotScaleEl.value)}).then(render).catch(e=>setStatus('spot scale: '+e.message));
}
spotScaleEl.addEventListener('input',()=>{spotScaleVal.textContent='×'+Number(spotScaleEl.value).toFixed(2);});
spotScaleEl.addEventListener('change',pushSpotScale);

// ---------- Gait toggle ----------
for(const btn of gaitToggle.querySelectorAll('button')){
  btn.addEventListener('click',()=>{
    if(running||released) return;
    gait=btn.dataset.gait;
    for(const b of gaitToggle.querySelectorAll('button')) b.classList.toggle('on',b===btn);
    spotScaleWrap.hidden=(gait!=='spot');
  });
}

// ---------- Lifecycle buttons ----------
function setStatus(t){statusEl.textContent=t;}
function render(s){
  running=!!s.running;
  released=!!s.released;
  pillsEl.innerHTML='';
  const add=(txt,cls)=>{const p=document.createElement('span');p.className='pill'+(cls?' '+cls:'');p.textContent=txt;pillsEl.appendChild(p);};
  add(running?'driving':'idle',running?'ok':'');
  if(released) add('released','bad');
  if(s.fault) add('fault','bad');
  if(s.wiggling) add('wiggle','ok');
  if(s.last_plan_error) add('plan err','bad');
  startBtn.disabled=running||released;
  stopBtn.disabled=!running;
  releaseBtn.disabled=released;
  wiggleBtn.disabled=!running||released||s.wiggling;
  for(const b of gaitToggle.querySelectorAll('button')){
    b.disabled=running||released;
    b.classList.toggle('on',b.dataset.gait===(running?s.gait:gait));
  }
  if(s.front_bias_mm!=null&&document.activeElement!==biasFront){
    biasFront.value=s.front_bias_mm;
    biasFrontVal.textContent=s.front_bias_mm+' mm';
  }
  if(s.back_bias_mm!=null&&document.activeElement!==biasBack){
    biasBack.value=s.back_bias_mm;
    biasBackVal.textContent=s.back_bias_mm+' mm';
  }
  const activeGait=running?s.gait:gait;
  spotScaleWrap.hidden=(activeGait!=='spot');
  if(s.spot_scale!=null&&document.activeElement!==spotScaleEl){
    spotScaleEl.value=s.spot_scale;
    spotScaleVal.textContent='×'+Number(s.spot_scale).toFixed(2);
  }
}

startBtn.addEventListener('click',async()=>{
  try{render(await post('/start',{gait}));setStatus('Driving.');
    if(!heartbeatTimer) heartbeatTimer=setInterval(()=>post('/heartbeat',null).catch(()=>{}),500);
  }catch(e){setStatus('start: '+e.message);}
});
stopBtn.addEventListener('click',async()=>{
  try{render(await post('/stop',null));setStatus('Stopped.');
    if(heartbeatTimer){clearInterval(heartbeatTimer);heartbeatTimer=null;}
  }catch(e){setStatus('stop: '+e.message);}
});
releaseBtn.addEventListener('click',async()=>{
  if(!confirm('Release all servos? Robot goes limp.')) return;
  try{render(await post('/release',null));setStatus('Released. Restart the mode to re-enable.');
    if(heartbeatTimer){clearInterval(heartbeatTimer);heartbeatTimer=null;}
  }catch(e){setStatus('release: '+e.message);}
});
wiggleBtn.addEventListener('click',async()=>{
  try{render(await post('/wiggle',null));setStatus('Wiggling…');}
  catch(e){setStatus('wiggle: '+e.message);}
});

const fsBtn=document.getElementById('fullscreen');
fsBtn.addEventListener('click',()=>{
  const inFs=document.fullscreenElement||document.webkitFullscreenElement;
  const target=document.documentElement;
  if(inFs){
    (document.exitFullscreen||document.webkitExitFullscreen).call(document);
  }else{
    const req=target.requestFullscreen||target.webkitRequestFullscreen;
    if(req){
      req.call(target).then(()=>{
        if(screen.orientation&&screen.orientation.lock){
          screen.orientation.lock('landscape').catch(()=>{});
        }
      }).catch(e=>setStatus('fullscreen blocked: '+e.message));
    }else{
      setStatus('Browser does not support fullscreen. Try "Add to Home Screen".');
    }
  }
});

setInterval(async()=>{try{render(await get('/state'));}catch(_){}},800);
(async()=>{
  try{render(await get('/state'));setStatus('Ready. Hit Start, then push the sticks.');}
  catch(e){setStatus(e.message);}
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

    print('controller running — open from your phone at:', flush=True)
    print('  USB   http://10.12.194.1:5000', flush=True)
    print('  Wi-Fi http://bricq.local:5000  (or the IP from `bricq status`)', flush=True)
    try:
        app.run(host='0.0.0.0', port=5000, threaded=True, debug=False)
    finally:
        release_all(app)


if __name__ == '__main__':
    main()
