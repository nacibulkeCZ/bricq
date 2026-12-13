"""Load-test mode: oscillate any subset of servos to measure current draw.

Pick servos to arm one at a time; each armed servo sweeps sinusoidally in sync
with the others. Synchronised motion means peak torque (and peak current) hits
every active servo at the same instant — that's the worst-case spike you're
trying to see on a multimeter / bench supply as you ramp from 1 to 8 servos.

Also lets you swap which PWM channel drives which (leg, joint) slot and persist
the new LEGS + LEG_SIGNS mapping to the calibration file — useful when you've
rewired. The calibration file lives outside the release dir, so a `bricq update`
won't wipe it."""
import math
import os
import signal
import sys
import time
from threading import Event, Lock, Thread

from flask import Flask, Response, jsonify, request

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import hardware  # noqa: E402


AMPLITUDE_RANGE = (5, 80)
PERIOD_RANGE = (0.4, 3.0)
DEFAULT_AMPLITUDE = 40
DEFAULT_PERIOD = 1.2
TICK = 0.03
CHANNEL_RANGE = (0, 15)
JOINTS = ('thigh', 'knee')


def _slot_id(leg, joint):
    return leg + '/' + joint


def create_app(bus, save=None):
    # Working copies of the wiring map and direction map. Reassignments mutate
    # these and the hardware module together. Each assignment/sign change
    # saves both maps atomically via `save` (default: in-memory only for tests).
    legs = {name: dict(hardware.LEGS[name]) for name in hardware.LEG_SIGNS}
    signs = {name: hardware.LEG_SIGNS[name] for name in hardware.LEG_SIGNS}
    active = {_slot_id(name, joint): False
              for name in legs for joint in JOINTS}
    params = {'amplitude': DEFAULT_AMPLITUDE, 'period': DEFAULT_PERIOD}
    driver = {'thread': None, 'stop': None}
    lock = Lock()

    app = Flask(__name__)
    app.config['MAX_CONTENT_LENGTH'] = 2048
    app.config['SERVOTEST_BUS'] = bus
    app.config['SERVOTEST_LEGS'] = legs
    app.config['SERVOTEST_SIGNS'] = signs
    app.config['SERVOTEST_ACTIVE'] = active
    app.config['SERVOTEST_PARAMS'] = params
    app.config['SERVOTEST_DRIVER'] = driver
    app.config['SERVOTEST_LOCK'] = lock
    app.config['SERVOTEST_SAVE'] = save

    def is_running():
        thread = driver['thread']
        return thread is not None and thread.is_alive()

    def panel_rows():
        rows = []
        for leg_name in legs:
            for joint in JOINTS:
                rows.append({
                    'slot': _slot_id(leg_name, joint),
                    'leg': leg_name,
                    'joint': joint,
                    'channel': legs[leg_name][joint],
                    'active': active[_slot_id(leg_name, joint)],
                })
        return rows

    def leg_rows():
        return [{'leg': name, 'sign': signs[name]} for name in legs]

    def snapshot():
        rows = panel_rows()
        return {
            'amplitude': params['amplitude'],
            'period': params['period'],
            'amplitude_range': list(AMPLITUDE_RANGE),
            'period_range': list(PERIOD_RANGE),
            'channel_range': list(CHANNEL_RANGE),
            'active_count': sum(1 for row in rows if row['active']),
            'servos': rows,
            'legs': leg_rows(),
            'legs_dict_literal': _format_legs_block(legs),
            'leg_signs_literal': _format_leg_signs_block(signs),
        }

    def parse_number(value, lo, hi, label):
        if (isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or not lo <= value <= hi):
            raise ValueError('%s must be between %g and %g.' % (label, lo, hi))
        return float(value)

    def parse_channel(value):
        lo, hi = CHANNEL_RANGE
        if (isinstance(value, bool) or not isinstance(value, int)
                or not lo <= value <= hi):
            raise ValueError('Channel must be an integer between %d and %d.' % (lo, hi))
        return value

    def persist(candidate_legs, candidate_signs):
        if save is not None:
            try:
                save({name: dict(channels) for name, channels in candidate_legs.items()},
                     dict(candidate_signs))
            except OSError as error:
                raise ValueError('Could not save wiring; change not applied: ' + str(error))

    def driver_loop(stop_event):
        start = time.monotonic()
        while not stop_event.is_set():
            period = params['period']
            amplitude = params['amplitude']
            phase = 2 * math.pi * ((time.monotonic() - start) % period) / period
            angle = int(round(amplitude * math.sin(phase)))
            try:
                with lock:
                    for slot, is_on in active.items():
                        if is_on:
                            leg_name, joint = slot.split('/')
                            # Apply the configured leg sign live so flipping the
                            # direction toggle visibly mirrors that leg's sweep
                            # — the whole point of tuning it in this mode.
                            bus.set_angle(legs[leg_name][joint],
                                          angle * signs[leg_name])
            except Exception as error:
                print('servotest drive error:', error, file=sys.stderr, flush=True)
                break
            stop_event.wait(TICK)

    def ensure_driver():
        if is_running():
            return
        driver['stop'] = Event()
        driver['thread'] = Thread(
            target=driver_loop, args=(driver['stop'],), daemon=True)
        driver['thread'].start()

    def stop_driver():
        thread = driver['thread']
        stop = driver['stop']
        if thread is not None and stop is not None:
            stop.set()
            thread.join(timeout=2)
        driver['thread'] = None
        driver['stop'] = None

    @app.errorhandler(ValueError)
    def _invalid(error):
        return jsonify(error=str(error)), 400

    @app.get('/state')
    def _get_state():
        with lock:
            return jsonify(snapshot())

    @app.post('/toggle')
    def _toggle():
        data = request.get_json(silent=True)
        if not isinstance(data, dict):
            raise ValueError('Expected a JSON object.')
        slot = data.get('slot')
        if slot not in active:
            raise ValueError('Unknown servo slot.')
        want = data.get('active')
        if not isinstance(want, bool):
            raise ValueError('"active" must be true or false.')
        with lock:
            active[slot] = want
            if want:
                ensure_driver()
            else:
                leg_name, joint = slot.split('/')
                bus.release(legs[leg_name][joint])
            return jsonify(snapshot())

    @app.post('/sign')
    def _set_sign():
        data = request.get_json(silent=True)
        if not isinstance(data, dict):
            raise ValueError('Expected a JSON object.')
        leg_name = data.get('leg')
        if leg_name not in signs:
            raise ValueError('Unknown leg.')
        sign = data.get('sign')
        if type(sign) is not int or sign not in (-1, 1):
            raise ValueError('Sign must be -1 or +1.')
        with lock:
            candidate_signs = dict(signs)
            candidate_signs[leg_name] = sign
            persist(legs, candidate_signs)
            signs[leg_name] = sign
            hardware.LEG_SIGNS[leg_name] = sign
            return jsonify(snapshot())

    @app.post('/assign')
    def _assign():
        data = request.get_json(silent=True)
        if not isinstance(data, dict):
            raise ValueError('Expected a JSON object.')
        leg_name = data.get('leg')
        joint = data.get('joint')
        if leg_name not in legs or joint not in JOINTS:
            raise ValueError('Unknown servo slot.')
        channel = parse_channel(data.get('channel'))
        with lock:
            old_channel = legs[leg_name][joint]
            if old_channel == channel:
                persist(legs, signs)
                return jsonify(snapshot())
            # If the target channel is already owned by some other slot, swap
            # the two slots' channels instead of rejecting — the whole 8-slot
            # mapping is already dense, so every pick collides otherwise, and
            # swapping keeps the one-to-one wiring intact.
            partner = None
            for other_leg, joints in legs.items():
                for other_joint, other_channel in joints.items():
                    if other_channel == channel and (other_leg, other_joint) != (leg_name, joint):
                        partner = (other_leg, other_joint)
                        break
                if partner is not None:
                    break
            candidate_legs = {name: dict(channels) for name, channels in legs.items()}
            candidate_legs[leg_name][joint] = channel
            if partner is not None:
                p_leg, p_joint = partner
                candidate_legs[p_leg][p_joint] = old_channel
            # Release both wires so a previously-armed servo doesn't keep
            # twitching on a channel we just re-pointed at a different joint.
            active[_slot_id(leg_name, joint)] = False
            if partner is not None:
                active[_slot_id(*partner)] = False
            try:
                bus.release(old_channel)
                bus.release(channel)
            except OSError as error:
                raise ValueError('Could not release servos; wiring unchanged: ' + str(error))
            persist(candidate_legs, signs)
            if partner is not None:
                p_leg, p_joint = partner
                legs[p_leg][p_joint] = old_channel
                hardware.LEGS[p_leg][p_joint] = old_channel
            legs[leg_name][joint] = channel
            hardware.LEGS[leg_name][joint] = channel
            return jsonify(snapshot())

    @app.post('/params')
    def _set_params():
        data = request.get_json(silent=True)
        if not isinstance(data, dict):
            raise ValueError('Expected a JSON object.')
        if 'amplitude' in data:
            lo, hi = AMPLITUDE_RANGE
            params['amplitude'] = int(round(
                parse_number(data['amplitude'], lo, hi, 'Amplitude')))
        if 'period' in data:
            lo, hi = PERIOD_RANGE
            params['period'] = round(
                parse_number(data['period'], lo, hi, 'Period'), 2)
        with lock:
            return jsonify(snapshot())

    @app.post('/center-all')
    def _center_all():
        # Stop sweeping and command every wired channel to 0 so the user can
        # mechanically square things up. Servos stay energised at 0 until the
        # next sweep / release.
        with lock:
            for slot in active:
                active[slot] = False
        stop_driver()
        with lock:
            for leg_name, channels in legs.items():
                for channel in channels.values():
                    bus.set_angle(channel, 0)
            return jsonify(snapshot())

    @app.post('/stop-all')
    def _stop_all():
        with lock:
            for slot in active:
                active[slot] = False
            for channels in legs.values():
                for channel in channels.values():
                    bus.release(channel)
        stop_driver()
        with lock:
            return jsonify(snapshot())

    @app.post('/save')
    def _save():
        if save is None:
            raise ValueError('Saving is disabled in this app configuration.')
        with lock:
            legs_copy = {name: dict(channels) for name, channels in legs.items()}
            signs_copy = dict(signs)
            persist(legs_copy, signs_copy)
        return jsonify({
            'ok': True,
            'path': str(hardware.CONFIG_PATH),
            'legs_dict_literal': _format_legs_block(legs_copy),
            'leg_signs_literal': _format_leg_signs_block(signs_copy),
        })

    @app.get('/health')
    def _health():
        return jsonify({'healthy': True, 'armed': True, 'mode': 'servotest'})

    @app.get('/')
    def _index():
        return Response(_PAGE, mimetype='text/html')

    return app


def release_all(app):
    bus = app.config['SERVOTEST_BUS']
    legs = app.config['SERVOTEST_LEGS']
    active = app.config['SERVOTEST_ACTIVE']
    driver = app.config['SERVOTEST_DRIVER']
    lock = app.config['SERVOTEST_LOCK']
    thread = driver['thread']
    stop = driver['stop']
    if thread is not None and stop is not None:
        stop.set()
        thread.join(timeout=2)
    with lock:
        for slot in active:
            active[slot] = False
        for channels in legs.values():
            for channel in channels.values():
                bus.release(channel)


def _format_legs_block(legs):
    """Render LEGS as a Python literal that drops cleanly into hardware.py."""
    name_width = max(len(name) for name in legs) + 3  # 'name': plus quotes/colon
    lines = ['LEGS = {']
    for name in legs:
        channels = legs[name]
        key = ("'%s':" % name).ljust(name_width)
        lines.append("    %s {'knee': %d, 'thigh': %d}," % (
            key, channels['knee'], channels['thigh']))
    lines.append('}')
    return '\n'.join(lines)


def _format_leg_signs_block(signs):
    name_width = max(len(name) for name in signs) + 3
    lines = ['LEG_SIGNS = {']
    for name in signs:
        key = ("'%s':" % name).ljust(name_width)
        lines.append("    %s %+d," % (key, signs[name]))
    lines.append('}')
    return '\n'.join(lines)


def _save_wiring(legs, signs):
    """Persistence callback wired in by main(); flushes both dicts to CONFIG_PATH."""
    hardware.write_wiring(legs, signs)


_PAGE = r'''<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>BRICQ servotest</title>
<style>
:root{color-scheme:dark}*{box-sizing:border-box}body{font:16px system-ui;background:#101827;color:#edf2fa;max-width:720px;margin:36px auto;padding:0 20px}p{color:#bac8da;line-height:1.5}section{background:#1c293c;border:1px solid #34455d;border-radius:16px;padding:20px;margin:16px 0}h2{margin-top:0}output{display:block;font-size:20px;font-weight:700;margin:8px 0}input[type=range]{width:100%;margin:10px 0;accent-color:#60a5fa}.ends{display:flex;justify-content:space-between;color:#bac8da;font-size:13px}button{font:inherit;background:#2563eb;color:white;border:0;border-radius:9px;padding:12px 20px;margin-top:6px;margin-right:8px;cursor:pointer}button.on{background:#16a34a}button.danger{background:#b91c1c}button.warn{background:#d97706}:disabled{opacity:.5}#status{min-height:1.5em}#count{font-size:40px;font-weight:800;color:#60a5fa}.row{display:flex;align-items:center;justify-content:space-between;gap:12px;padding:10px 0;border-top:1px solid #34455d;flex-wrap:wrap}.row:first-child{border-top:0}.label{font-weight:600}.sub{color:#bac8da;font-size:13px}.ch-pick{display:flex;align-items:center;gap:6px;font-size:14px}.ch-pick select{font:inherit;background:#0b1220;color:#edf2fa;border:1px solid #34455d;border-radius:6px;padding:6px 8px}pre{background:#0b1220;padding:12px;border-radius:8px;overflow-x:auto;font-size:13px;user-select:all}.hint{font-size:14px}
</style>
<h1>Servo load test</h1>
<p>Arm servos one at a time and watch your meter. Every active servo sweeps in sync, so their current spikes coincide — exactly the worst case you want to measure.</p>
<p id="status" role="status">Connecting…</p>
<section>
<output>Active servos: <span id="count">0</span> / 8</output>
<button id="center-btn" class="warn" type="button">Center all (0°)</button>
<button id="stop-btn" class="danger" type="button">Stop &amp; release all</button>
</section>
<section>
<h2>Sweep shape</h2>
<output id="amp-value" for="amp-slider">Amplitude: 40°</output>
<input id="amp-slider" aria-label="Sweep amplitude in degrees" type="range" min="5" max="80" step="1" value="40">
<div class="ends"><span>5°</span><span>small ↔ big</span><span>80°</span></div>
<output id="period-value" for="period-slider">Period: 1.20 s</output>
<input id="period-slider" aria-label="Sweep period in seconds" type="range" min="0.4" max="3.0" step="0.1" value="1.2">
<div class="ends"><span>0.4 s</span><span>fast ↔ slow</span><span>3.0 s</span></div>
</section>
<main id="servos"></main>
<section>
<h2>Leg directions</h2>
<p class="hint">Flip a leg's sign if the sweep moves the wrong way — the toggle applies live so you can watch which direction each leg goes.</p>
<div id="signs"></div>
</section>
<section>
<h2>Wiring</h2>
<p class="hint">Channel assignments and leg directions save automatically after every change. They stay in the Pi's calibration file across restarts, pushes, updates, and rollbacks. No source edits or extra Save click needed.</p>
<button id="save-btn" type="button">Save current wiring again</button>
<pre id="dict-output">LEGS = {...}

LEG_SIGNS = {...}</pre>
</section>
<script>
const status=document.getElementById('status');
const count=document.getElementById('count');
const centerBtn=document.getElementById('center-btn');
const stopBtn=document.getElementById('stop-btn');
const saveBtn=document.getElementById('save-btn');
const dictOutput=document.getElementById('dict-output');
const ampSlider=document.getElementById('amp-slider');
const ampValue=document.getElementById('amp-value');
const periodSlider=document.getElementById('period-slider');
const periodValue=document.getElementById('period-value');
const servosRoot=document.getElementById('servos');
const signsRoot=document.getElementById('signs');
let busy=false;
let paramsSending=false;
let built=false;
function channelOptions(current,range){
  const [lo,hi]=range;
  let html='';
  for(let i=lo;i<=hi;i++){
    html+=`<option value="${i}"${i===current?' selected':''}>ch${i}</option>`;
  }
  return html;
}
function build(data){
  servosRoot.innerHTML='';
  const section=document.createElement('section');
  section.innerHTML='<h2>Servos</h2>';
  for(const entry of data.servos){
    const row=document.createElement('div');
    row.className='row';
    row.dataset.slot=entry.slot;
    row.innerHTML=`
      <div><div class="label">${entry.leg} · ${entry.joint}</div>
           <div class="sub">slot ${entry.slot}</div></div>
      <label class="ch-pick">Channel
        <select data-role="channel">${channelOptions(entry.channel,data.channel_range)}</select>
      </label>
      <button data-role="toggle" type="button">Start</button>`;
    row.querySelector('[data-role="toggle"]').addEventListener('click',()=>{
      const on=row.querySelector('[data-role="toggle"]').classList.contains('on');
      toggle(entry.slot,!on);
    });
    row.querySelector('[data-role="channel"]').addEventListener('change',ev=>{
      assign(entry.leg,entry.joint,Number(ev.target.value));
    });
    section.appendChild(row);
  }
  servosRoot.appendChild(section);
  signsRoot.innerHTML='';
  for(const entry of data.legs){
    const row=document.createElement('div');
    row.className='row';
    row.dataset.leg=entry.leg;
    row.innerHTML=`
      <div class="label">${entry.leg}</div>
      <button data-role="sign" type="button">${entry.sign>0?'+1':'−1'}</button>`;
    row.querySelector('[data-role="sign"]').addEventListener('click',()=>{
      const current=row.querySelector('[data-role="sign"]').textContent;
      flipSign(entry.leg,current.includes('+')?-1:1);
    });
    signsRoot.appendChild(row);
  }
  built=true;
}
function show(data){
  if(!built)build(data);
  count.textContent=data.active_count;
  if(document.activeElement!==ampSlider&&!paramsSending){
    ampSlider.value=data.amplitude;
    ampValue.textContent=`Amplitude: ${data.amplitude}°`;
  }
  if(document.activeElement!==periodSlider&&!paramsSending){
    periodSlider.value=data.period;
    periodValue.textContent=`Period: ${data.period.toFixed(2)} s`;
  }
  for(const servo of data.servos){
    const row=servosRoot.querySelector(`.row[data-slot="${servo.slot}"]`);
    if(!row)continue;
    const btn=row.querySelector('[data-role="toggle"]');
    btn.textContent=servo.active?'Stop':'Start';
    btn.classList.toggle('on',servo.active);
    const sel=row.querySelector('[data-role="channel"]');
    if(Number(sel.value)!==servo.channel){
      sel.value=servo.channel;
    }
  }
  for(const entry of data.legs){
    const row=signsRoot.querySelector(`.row[data-leg="${entry.leg}"]`);
    if(!row)continue;
    row.querySelector('[data-role="sign"]').textContent=entry.sign>0?'+1':'−1';
  }
  dictOutput.textContent=`${data.legs_dict_literal}\n\n${data.leg_signs_literal}`;
}
async function toggle(slot,want){
  if(busy)return;
  busy=true;
  try{
    const response=await fetch('/toggle',{
      method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({slot,active:want})
    });
    const data=await response.json();
    if(!response.ok)throw Error(data.error||'Toggle failed');
    show(data);
    status.textContent=`${slot} ${want?'armed':'released'}.`;
  }catch(error){
    status.textContent=`Toggle failed: ${error.message}`;
  }finally{busy=false;}
}
async function flipSign(leg,sign){
  if(busy)return;
  busy=true;
  document.querySelectorAll('[data-role="channel"],[data-role="sign"]').forEach(el=>el.disabled=true);
  try{
    const response=await fetch('/sign',{
      method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({leg,sign})
    });
    const data=await response.json();
    if(!response.ok)throw Error(data.error||'Flip failed');
    show(data);
    status.textContent=`${leg} direction ${sign>0?'+1':'−1'} — saved automatically.`;
  }catch(error){
    status.textContent=`Flip failed: ${error.message}`;
  }finally{
    document.querySelectorAll('[data-role="channel"],[data-role="sign"]').forEach(el=>el.disabled=false);
    busy=false;
  }
}
async function assign(leg,joint,channel){
  if(busy)return;
  busy=true;
  document.querySelectorAll('[data-role="channel"],[data-role="sign"]').forEach(el=>el.disabled=true);
  try{
    const response=await fetch('/assign',{
      method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({leg,joint,channel})
    });
    const data=await response.json();
    if(!response.ok)throw Error(data.error||'Assign failed');
    show(data);
    status.textContent=`${leg}/${joint} → ch${channel} — saved automatically.`;
  }catch(error){
    status.textContent=`Assign failed: ${error.message}`;
    // Refresh to snap the dropdown back to the server-side truth.
    const response=await fetch('/state',{cache:'no-store'});
    if(response.ok)show(await response.json());
  }finally{
    document.querySelectorAll('[data-role="channel"],[data-role="sign"]').forEach(el=>el.disabled=false);
    busy=false;
  }
}
async function sendParams(){
  paramsSending=true;
  try{
    const response=await fetch('/params',{
      method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({amplitude:Number(ampSlider.value),period:Number(periodSlider.value)})
    });
    const data=await response.json();
    if(!response.ok)throw Error(data.error||'Update failed');
    show(data);
  }catch(error){
    status.textContent=`Params not applied: ${error.message}`;
  }finally{paramsSending=false;}
}
async function post(path,label,btn){
  if(busy)return;
  busy=true;
  if(btn)btn.disabled=true;
  try{
    const response=await fetch(path,{method:'POST'});
    const data=await response.json();
    if(!response.ok)throw Error(data.error||`${label} failed`);
    if(data.servos)show(data);
    else if(data.legs_dict_literal){
      dictOutput.textContent=`${data.legs_dict_literal}\n\n${data.leg_signs_literal||''}`.trim();
    }
    status.textContent=`${label} done.`;
  }catch(error){
    status.textContent=`${label} failed: ${error.message}`;
  }finally{
    if(btn)btn.disabled=false;
    busy=false;
  }
}
ampSlider.addEventListener('input',()=>{ampValue.textContent=`Amplitude: ${ampSlider.value}°`;});
periodSlider.addEventListener('input',()=>{periodValue.textContent=`Period: ${Number(periodSlider.value).toFixed(2)} s`;});
ampSlider.addEventListener('change',sendParams);
periodSlider.addEventListener('change',sendParams);
centerBtn.addEventListener('click',()=>post('/center-all','Center all',centerBtn));
stopBtn.addEventListener('click',()=>post('/stop-all','Stop',stopBtn));
saveBtn.addEventListener('click',()=>post('/save','Save',saveBtn));
(async()=>{
  try{
    const response=await fetch('/state',{cache:'no-store'});
    if(!response.ok)throw Error('Could not load state');
    show(await response.json());
    status.textContent='Ready. Start one servo, read the meter, add the next.';
  }catch(error){status.textContent=error.message;}
})();
setInterval(async()=>{
  if(busy)return;
  try{
    const response=await fetch('/state',{cache:'no-store'});
    if(response.ok)show(await response.json());
  }catch(_){/* keep polling */}
},1000);
</script>
</html>'''


def main():
    bus = hardware.default_bus()
    app = create_app(bus, save=_save_wiring)

    def _cleanup(*_):
        release_all(app)
        sys.exit(0)

    signal.signal(signal.SIGINT, _cleanup)
    signal.signal(signal.SIGTERM, _cleanup)

    print('servotest running — reach it from your laptop at:', flush=True)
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
        print('servotest:', error, file=sys.stderr)
        sys.exit(1)
