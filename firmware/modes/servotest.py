"""Load-test mode: oscillate any subset of servos to measure current draw.

Pick servos to arm one at a time; each armed servo sweeps sinusoidally in sync
with the others. Synchronised motion means peak torque (and peak current) hits
every active servo at the same instant — that's the worst-case spike you're
trying to see on a multimeter / bench supply as you ramp from 1 to 8 servos."""
import math
import os
import re
import signal
import sys
import time
from threading import Event, Lock, Thread

from flask import Flask, Response, jsonify, request

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import hardware  # noqa: E402


AMPLITUDE_RANGE = (5, 60)
PERIOD_RANGE = (0.4, 3.0)
DEFAULT_AMPLITUDE = 40
DEFAULT_PERIOD = 1.2
TICK = 0.03
HARDWARE_PATH = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'hardware.py')


def create_app(bus):
    panel = []
    active = {}

    def rebuild_panel():
        panel.clear()
        for leg_name in hardware.LEG_SIGNS:
            channels = hardware.resolve_leg(leg_name)
            for joint in ('thigh', 'knee'):
                panel.append({'channel': channels[joint],
                              'leg': leg_name,
                              'joint': joint})
        panel.sort(key=lambda entry: entry['channel'])
        active.clear()
        active.update({entry['channel']: False for entry in panel})

    rebuild_panel()
    params = {'amplitude': DEFAULT_AMPLITUDE, 'period': DEFAULT_PERIOD}
    driver = {'thread': None, 'stop': None}
    lock = Lock()

    app = Flask(__name__)
    app.config['MAX_CONTENT_LENGTH'] = 2048
    app.config['SERVOTEST_BUS'] = bus
    app.config['SERVOTEST_PANEL'] = panel
    app.config['SERVOTEST_ACTIVE'] = active
    app.config['SERVOTEST_PARAMS'] = params
    app.config['SERVOTEST_DRIVER'] = driver
    app.config['SERVOTEST_LOCK'] = lock

    def is_running():
        thread = driver['thread']
        return thread is not None and thread.is_alive()

    def snapshot():
        return {
            'amplitude': params['amplitude'],
            'period': params['period'],
            'amplitude_range': list(AMPLITUDE_RANGE),
            'period_range': list(PERIOD_RANGE),
            'active_count': sum(1 for v in active.values() if v),
            'servos': [{
                'channel': entry['channel'],
                'leg': entry['leg'],
                'joint': entry['joint'],
                'active': active[entry['channel']],
            } for entry in panel],
        }

    def parse_number(value, lo, hi, label):
        if (isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or not lo <= value <= hi):
            raise ValueError('%s must be between %g and %g.' % (label, lo, hi))
        return float(value)

    def driver_loop(stop_event):
        start = time.monotonic()
        while not stop_event.is_set():
            period = params['period']
            amplitude = params['amplitude']
            phase = 2 * math.pi * ((time.monotonic() - start) % period) / period
            angle = int(round(amplitude * math.sin(phase)))
            try:
                with lock:
                    for channel, is_on in active.items():
                        if is_on:
                            bus.set_angle(channel, angle)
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
        channel = data.get('channel')
        if channel not in active:
            raise ValueError('Unknown servo channel.')
        want = data.get('active')
        if not isinstance(want, bool):
            raise ValueError('"active" must be true or false.')
        with lock:
            active[channel] = want
            if want:
                ensure_driver()
            else:
                bus.release(channel)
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

    @app.post('/stop-all')
    def _stop_all():
        with lock:
            for channel in active:
                active[channel] = False
                bus.release(channel)
        stop_driver()
        with lock:
            return jsonify(snapshot())

    @app.post('/center')
    def _center():
        with lock:
            for channel in active:
                active[channel] = False
        stop_driver()
        with lock:
            for channel in active:
                bus.set_angle(channel, 0)
            return jsonify(snapshot())

    @app.post('/remap')
    def _remap():
        data = request.get_json(silent=True)
        if not isinstance(data, dict):
            raise ValueError('Expected a JSON object.')
        leg = data.get('leg')
        joint = data.get('joint')
        channel = data.get('channel')
        if leg not in hardware.LEGS:
            raise ValueError('Unknown leg: ' + str(leg))
        if joint not in ('knee', 'thigh'):
            raise ValueError('Joint must be "knee" or "thigh".')
        if (isinstance(channel, bool) or not isinstance(channel, int)
                or not 0 <= channel <= 15):
            raise ValueError('Channel must be an integer 0-15.')
        with lock:
            old_channel = hardware.LEGS[leg][joint]
            if channel == old_channel:
                return jsonify(snapshot())
            stop_driver()
            swap_with = None
            for other_leg, chans in hardware.LEGS.items():
                for other_joint, ch in chans.items():
                    if (other_leg, other_joint) != (leg, joint) and ch == channel:
                        swap_with = (other_leg, other_joint)
                        break
                if swap_with:
                    break
            bus.release(old_channel)
            bus.release(channel)
            hardware.LEGS[leg][joint] = channel
            if swap_with:
                hardware.LEGS[swap_with[0]][swap_with[1]] = old_channel
            # Trim follows the servo (it's a horn-mounting offset), not the
            # channel. Moving a wire carries the trim to the new channel.
            old_trim = hardware.SERVO_TRIMS.get(old_channel, 0)
            new_trim = hardware.SERVO_TRIMS.get(channel, 0)
            hardware.SERVO_TRIMS[old_channel] = new_trim
            hardware.SERVO_TRIMS[channel] = old_trim
            rebuild_panel()
            _persist_hardware()
            return jsonify(snapshot())

    @app.get('/health')
    def _health():
        return jsonify({'healthy': True, 'armed': True, 'mode': 'servotest'})

    @app.get('/')
    def _index():
        return Response(_PAGE, mimetype='text/html')

    return app


def release_all(app):
    bus = app.config['SERVOTEST_BUS']
    active = app.config['SERVOTEST_ACTIVE']
    driver = app.config['SERVOTEST_DRIVER']
    lock = app.config['SERVOTEST_LOCK']
    thread = driver['thread']
    stop = driver['stop']
    if thread is not None and stop is not None:
        stop.set()
        thread.join(timeout=2)
    with lock:
        for channel in active:
            active[channel] = False
            bus.release(channel)


def _persist_hardware():
    """Rewrite LEGS and SERVO_TRIMS in hardware.py to match in-memory state."""
    with open(HARDWARE_PATH, 'r', encoding='utf-8') as f:
        text = f.read()

    name_width = max(len(name) for name in hardware.LEGS)
    legs_lines = ['LEGS = {']
    for name, channels in hardware.LEGS.items():
        prefix = ("'%s':" % name).ljust(name_width + 4)
        legs_lines.append("    %s {'knee': %d, 'thigh': %d},"
                          % (prefix, channels['knee'], channels['thigh']))
    legs_lines.append('}')
    legs_block = '\n'.join(legs_lines)

    text, n = re.subn(
        r'^LEGS = \{\n(?:    .*\n)+\}',
        lambda _: legs_block,
        text,
        count=1,
        flags=re.MULTILINE,
    )
    if n != 1:
        raise RuntimeError('Could not locate LEGS block in hardware.py')

    all_channels = sorted(
        {ch for leg in hardware.LEGS.values() for ch in leg.values()})
    new_trims = {ch: hardware.SERVO_TRIMS.get(ch, 0) for ch in all_channels}
    hardware.SERVO_TRIMS.clear()
    hardware.SERVO_TRIMS.update(new_trims)
    trims_body = ', '.join('%d: %d' % (ch, new_trims[ch]) for ch in all_channels)
    text, n = re.subn(
        r'^SERVO_TRIMS = \{[^\n]*\}',
        'SERVO_TRIMS = {' + trims_body + '}',
        text,
        count=1,
        flags=re.MULTILINE,
    )
    if n != 1:
        raise RuntimeError('Could not locate SERVO_TRIMS line in hardware.py')

    tmp = HARDWARE_PATH + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        f.write(text)
    os.replace(tmp, HARDWARE_PATH)


_PAGE = r'''<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>BRICQ servotest</title>
<style>
:root{color-scheme:dark}*{box-sizing:border-box}body{font:16px system-ui;background:#101827;color:#edf2fa;max-width:720px;margin:36px auto;padding:0 20px}p{color:#bac8da;line-height:1.5}section{background:#1c293c;border:1px solid #34455d;border-radius:16px;padding:20px;margin:16px 0}h2{margin-top:0}output{display:block;font-size:20px;font-weight:700;margin:8px 0}input[type=range]{width:100%;margin:10px 0;accent-color:#60a5fa}.ends{display:flex;justify-content:space-between;color:#bac8da;font-size:13px}button{font:inherit;background:#2563eb;color:white;border:0;border-radius:9px;padding:12px 20px;margin-top:6px;margin-right:8px;cursor:pointer}button.on{background:#16a34a}button.danger{background:#b91c1c}:disabled{opacity:.5}#status{min-height:1.5em}#count{font-size:40px;font-weight:800;color:#60a5fa}.row{display:flex;align-items:center;justify-content:space-between;gap:12px;padding:10px 0;border-top:1px solid #34455d}.row:first-child{border-top:0}.label{font-weight:600}.sub{color:#bac8da;font-size:13px;display:flex;align-items:center;gap:6px;margin-top:4px}select{font:inherit;background:#0f172a;color:#edf2fa;border:1px solid #34455d;border-radius:6px;padding:4px 8px}
</style>
<h1>Servo load test</h1>
<p>Arm servos one at a time and watch your meter. Every active servo sweeps in sync, so their current spikes coincide — exactly the worst case you want to measure.</p>
<p id="status" role="status">Connecting…</p>
<section>
<output>Active servos: <span id="count">0</span> / 8</output>
<button id="stop-btn" class="danger" type="button">Stop &amp; release all</button>
<button id="center-btn" type="button">Center all at 0°</button>
</section>
<section>
<h2>Sweep shape</h2>
<output id="amp-value" for="amp-slider">Amplitude: 40°</output>
<input id="amp-slider" aria-label="Sweep amplitude in degrees" type="range" min="5" max="60" step="1" value="40">
<div class="ends"><span>5°</span><span>small ↔ big</span><span>60°</span></div>
<output id="period-value" for="period-slider">Period: 1.20 s</output>
<input id="period-slider" aria-label="Sweep period in seconds" type="range" min="0.4" max="3.0" step="0.1" value="1.2">
<div class="ends"><span>0.4 s</span><span>fast ↔ slow</span><span>3.0 s</span></div>
</section>
<main id="servos"><section id="servo-section"><h2>Servos</h2><p class="sub" style="margin:0 0 4px">Change the channel dropdown after moving a wire — it'll swap with whichever leg was on that channel and save to hardware.py.</p></section></main>
<script>
const status=document.getElementById('status');
const count=document.getElementById('count');
const stopBtn=document.getElementById('stop-btn');
const centerBtn=document.getElementById('center-btn');
const ampSlider=document.getElementById('amp-slider');
const ampValue=document.getElementById('amp-value');
const periodSlider=document.getElementById('period-slider');
const periodValue=document.getElementById('period-value');
const servoSection=document.getElementById('servo-section');
let busy=false;
let paramsSending=false;
let panelKey='';
function renderRows(servos){
  const key=servos.map(s=>`${s.leg}|${s.joint}|${s.channel}`).join(',');
  if(key===panelKey)return;
  panelKey=key;
  servoSection.querySelectorAll('.row').forEach(r=>r.remove());
  for(const entry of servos){
    const row=document.createElement('div');
    row.className='row';
    const options=Array.from({length:16},(_,i)=>`<option value="${i}"${i===entry.channel?' selected':''}>${i}</option>`).join('');
    row.innerHTML=`<div><div class="label">${entry.leg} · ${entry.joint}</div><div class="sub">channel <select aria-label="Channel for ${entry.leg} ${entry.joint}">${options}</select></div></div>
      <button id="btn${entry.channel}" type="button">Start</button>`;
    const select=row.querySelector('select');
    select.addEventListener('change',()=>remap(entry.leg,entry.joint,Number(select.value)));
    const btn=row.querySelector('button');
    btn.addEventListener('click',()=>toggle(entry.channel,!btn.classList.contains('on')));
    servoSection.appendChild(row);
  }
}
function show(data){
  count.textContent=data.active_count;
  if(document.activeElement!==ampSlider&&!paramsSending){
    ampSlider.value=data.amplitude;
    ampValue.textContent=`Amplitude: ${data.amplitude}°`;
  }
  if(document.activeElement!==periodSlider&&!paramsSending){
    periodSlider.value=data.period;
    periodValue.textContent=`Period: ${data.period.toFixed(2)} s`;
  }
  renderRows(data.servos);
  for(const servo of data.servos){
    const btn=document.getElementById('btn'+servo.channel);
    if(!btn)continue;
    btn.textContent=servo.active?'Stop':'Start';
    btn.classList.toggle('on',servo.active);
  }
}
async function toggle(channel,want){
  if(busy)return;
  busy=true;
  try{
    const response=await fetch('/toggle',{
      method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({channel,active:want})
    });
    const data=await response.json();
    if(!response.ok)throw Error(data.error||'Toggle failed');
    show(data);
    status.textContent=`ch${channel} ${want?'armed':'released'}.`;
  }catch(error){
    status.textContent=`Toggle failed: ${error.message}`;
  }finally{busy=false;}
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
async function stopAll(){
  stopBtn.disabled=true;
  try{
    const response=await fetch('/stop-all',{method:'POST'});
    const data=await response.json();
    if(!response.ok)throw Error(data.error||'Stop failed');
    show(data);
    status.textContent='All released.';
  }catch(error){
    status.textContent=`Stop failed: ${error.message}`;
  }finally{stopBtn.disabled=false;}
}
async function centerAll(){
  centerBtn.disabled=true;
  try{
    const response=await fetch('/center',{method:'POST'});
    const data=await response.json();
    if(!response.ok)throw Error(data.error||'Center failed');
    show(data);
    status.textContent='All centered at 0°. Servos are holding — hit Stop to release.';
  }catch(error){
    status.textContent=`Center failed: ${error.message}`;
  }finally{centerBtn.disabled=false;}
}
async function remap(leg,joint,channel){
  if(busy)return;
  busy=true;
  try{
    const response=await fetch('/remap',{
      method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({leg,joint,channel})
    });
    const data=await response.json();
    if(!response.ok)throw Error(data.error||'Remap failed');
    show(data);
    status.textContent=`${leg} ${joint} → ch${channel}. Saved to hardware.py.`;
  }catch(error){
    status.textContent=`Remap failed: ${error.message}`;
    try{
      const r=await fetch('/state',{cache:'no-store'});
      if(r.ok){panelKey='';show(await r.json());}
    }catch(_){}
  }finally{busy=false;}
}
ampSlider.addEventListener('input',()=>{ampValue.textContent=`Amplitude: ${ampSlider.value}°`;});
periodSlider.addEventListener('input',()=>{periodValue.textContent=`Period: ${Number(periodSlider.value).toFixed(2)} s`;});
ampSlider.addEventListener('change',sendParams);
periodSlider.addEventListener('change',sendParams);
stopBtn.addEventListener('click',stopAll);
centerBtn.addEventListener('click',centerAll);
(async()=>{
  try{
    const response=await fetch('/state',{cache:'no-store'});
    if(!response.ok)throw Error('Could not load state');
    show(await response.json());
    status.textContent='Ready. Start one servo, read the meter, add the next.';
  }catch(error){status.textContent=error.message;}
})();
setInterval(async()=>{
  try{
    const response=await fetch('/state',{cache:'no-store'});
    if(response.ok)show(await response.json());
  }catch(_){/* keep polling */}
},1000);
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
