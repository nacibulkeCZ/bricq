"""Hold-pose calibration: per-leg offsets on top of STAND_POSE.

Even with `bricq calibrate` pinning each servo's zero, mechanical asymmetry
(leg length, linkage slop) means one chosen STAND_POSE won't land all four
feet at the same height. This mode holds the stand pose and lets you nudge
each leg's thigh and knee by a small body-frame offset until the body sits
level on all four feet. Copy the final dict into hardware.LEG_OFFSETS so
`bricq walktest` oscillates around a pose that actually stands."""
import json
import math
import os
import signal
import sys
import time
from threading import Lock

from flask import Flask, Response, jsonify, request

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import hardware  # noqa: E402


OFFSET_RANGE = (-20, 20)

# Match walktest: one leg at a time so 8 inrush spikes don't brown out the PSU.
LEG_ENGAGE_ORDER = ('front-left', 'back-right', 'front-right', 'back-left')
LEG_ENGAGE_DELAY = 0.15


def create_app(bus):
    legs = {name: hardware.resolve_leg(name) for name in hardware.LEG_SIGNS}
    offsets = {name: dict(hardware.LEG_OFFSETS.get(name, {'thigh': 0, 'knee': 0}))
               for name in legs}
    engaged = {'value': False}
    lock = Lock()

    app = Flask(__name__)
    app.config['MAX_CONTENT_LENGTH'] = 2048
    app.config['HOLDCAL_BUS'] = bus
    app.config['HOLDCAL_LEGS'] = legs
    app.config['HOLDCAL_OFFSETS'] = offsets
    app.config['HOLDCAL_ENGAGED'] = engaged
    app.config['HOLDCAL_LOCK'] = lock

    def clamp(angle):
        lo, hi = hardware.ANGLE_RANGE
        return max(lo, min(hi, angle))

    def write_leg(name):
        """Send the current (STAND_POSE + offset) to one leg's two servos."""
        sign = hardware.LEG_SIGNS[name]
        channels = legs[name]
        base = hardware.stand_pose_for(name)
        bus.set_angle(channels['thigh'], clamp(sign * base['thigh']))
        bus.set_angle(channels['knee'],  clamp(sign * base['knee']))

    def engage_staged():
        for name in LEG_ENGAGE_ORDER:
            write_leg(name)
            if LEG_ENGAGE_DELAY > 0:
                time.sleep(LEG_ENGAGE_DELAY)
        engaged['value'] = True

    def snapshot():
        return {
            'offset_range': list(OFFSET_RANGE),
            'stand_pose': dict(hardware.STAND_POSE),
            'engaged': engaged['value'],
            'legs': [
                {'leg': name,
                 'sign': hardware.LEG_SIGNS[name],
                 'thigh_channel': channels['thigh'],
                 'knee_channel': channels['knee'],
                 'thigh_offset': offsets[name]['thigh'],
                 'knee_offset': offsets[name]['knee']}
                for name, channels in legs.items()
            ],
            'offsets_dict_literal': _format_offsets_dict(offsets),
        }

    def parse_offset(value):
        lo, hi = OFFSET_RANGE
        if (isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or not lo <= value <= hi):
            raise ValueError('Offset must be between %d and %d degrees.' % (lo, hi))
        return int(round(value))

    @app.errorhandler(ValueError)
    def _invalid(error):
        return jsonify(error=str(error)), 400

    @app.get('/state')
    def _get_state():
        with lock:
            return jsonify(snapshot())

    @app.post('/engage')
    def _engage():
        with lock:
            engage_staged()
            return jsonify(snapshot())

    @app.post('/offset')
    def _set_offset():
        data = request.get_json(silent=True)
        if not isinstance(data, dict):
            raise ValueError('Expected a JSON object.')
        leg = data.get('leg')
        joint = data.get('joint')
        if leg not in offsets:
            raise ValueError('Unknown leg.')
        if joint not in ('thigh', 'knee'):
            raise ValueError('Joint must be "thigh" or "knee".')
        value = parse_offset(data.get('offset'))
        with lock:
            offsets[leg][joint] = value
            hardware.LEG_OFFSETS[leg][joint] = value
            if engaged['value']:
                write_leg(leg)
            return jsonify(snapshot())

    @app.post('/release')
    def _release():
        with lock:
            for channels in legs.values():
                bus.release(channels['thigh'])
                bus.release(channels['knee'])
            engaged['value'] = False
            return jsonify(snapshot())

    @app.get('/health')
    def _health():
        return jsonify({'healthy': True, 'armed': engaged['value'], 'mode': 'holdcal'})

    @app.get('/')
    def _index():
        return Response(_PAGE, mimetype='text/html')

    return app


def release_all(app):
    bus = app.config['HOLDCAL_BUS']
    legs = app.config['HOLDCAL_LEGS']
    engaged = app.config['HOLDCAL_ENGAGED']
    lock = app.config['HOLDCAL_LOCK']
    with lock:
        for channels in legs.values():
            bus.release(channels['thigh'])
            bus.release(channels['knee'])
        engaged['value'] = False


def _format_offsets_dict(offsets):
    """Pretty-print the LEG_OFFSETS dict for copy-paste into hardware.py."""
    lines = ['LEG_OFFSETS = {']
    for name in ('front-left', 'front-right', 'back-left', 'back-right'):
        entry = offsets.get(name, {'thigh': 0, 'knee': 0})
        lines.append("    '%s': {'thigh': %d, 'knee': %d}," %
                     (name, entry['thigh'], entry['knee']))
    lines.append('}')
    return '\n'.join(lines)


_PAGE = r'''<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>BRICQ holdcal</title>
<style>
:root{color-scheme:dark}*{box-sizing:border-box}body{font:16px system-ui;background:#101827;color:#edf2fa;max-width:760px;margin:36px auto;padding:0 20px}p{color:#bac8da;line-height:1.5}section{background:#1c293c;border:1px solid #34455d;border-radius:16px;padding:20px;margin:16px 0}h2{margin-top:0}h3{margin:12px 0 4px}output{display:inline-block;font-size:18px;font-weight:700;margin:4px 0}input[type=range]{width:100%;margin:6px 0 2px;accent-color:#60a5fa}.ends{display:flex;justify-content:space-between;color:#bac8da;font-size:12px}button{font:inherit;background:#2563eb;color:white;border:0;border-radius:9px;padding:12px 20px;margin-top:12px;margin-right:8px;cursor:pointer}button.danger{background:#b91c1c}:disabled{opacity:.5}#status{min-height:1.5em}pre{background:#0b1220;padding:12px;border-radius:8px;overflow-x:auto;font-size:13px;user-select:all}.hint{font-size:14px}.joint{margin:10px 0 14px}
</style>
<h1>Hold-pose calibration</h1>
<p>Click <b>Engage stand pose</b> — the robot holds <code id="pose"></code> on all four legs. Then nudge each leg's thigh/knee until the body sits level. Copy the dict at the bottom into <code>hardware.LEG_OFFSETS</code>.</p>
<p id="status" role="status">Connecting…</p>
<section>
<button id="engage-btn" type="button">Engage stand pose</button>
<button id="release-btn" class="danger" type="button">Release (E-STOP)</button>
</section>
<main id="legs"></main>
<section>
<h2>Current offsets dict</h2>
<pre id="dict-output">LEG_OFFSETS = {...}</pre>
<p class="hint">Triple-click the block to select it, then paste into <code>firmware/hardware.py</code>.</p>
</section>
<script>
const status=document.getElementById('status');
const dictOutput=document.getElementById('dict-output');
const engageBtn=document.getElementById('engage-btn');
const releaseBtn=document.getElementById('release-btn');
const poseEl=document.getElementById('pose');
const LEG_ORDER=['front-left','front-right','back-left','back-right'];
let built=false;
let busy=false;
function fmt(a){return `${a>0?'+':''}${a}°`}
function show(data){
  poseEl.textContent=`thigh ${fmt(data.stand_pose.thigh)}, knee ${fmt(data.stand_pose.knee)}`;
  dictOutput.textContent=data.offsets_dict_literal;
  engageBtn.disabled=false;
  engageBtn.textContent=data.engaged?'Re-engage stand pose':'Engage stand pose';
  for(const leg of data.legs){
    for(const joint of ['thigh','knee']){
      const key=leg.leg+'-'+joint;
      const slider=document.getElementById('slider-'+key);
      const label=document.getElementById('value-'+key);
      if(document.activeElement!==slider){
        slider.value=leg[joint+'_offset'];
      }
      label.textContent=fmt(leg[joint+'_offset']);
    }
  }
}
async function setOffset(leg,joint){
  if(busy)return;
  busy=true;
  try{
    const offset=Number(document.getElementById('slider-'+leg+'-'+joint).value);
    const response=await fetch('/offset',{
      method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({leg,joint,offset})
    });
    const data=await response.json();
    if(!response.ok)throw Error(data.error||'Offset update failed');
    show(data);
    status.textContent=`${leg} ${joint} = ${fmt(offset)}.`;
  }catch(error){
    status.textContent=`Offset failed: ${error.message}`;
  }finally{busy=false;}
}
async function post(path,label){
  if(busy)return;
  busy=true;
  engageBtn.disabled=true;releaseBtn.disabled=true;
  try{
    const response=await fetch(path,{method:'POST'});
    const data=await response.json();
    if(!response.ok)throw Error(data.error||`${label} failed`);
    show(data);
    status.textContent=data.engaged?'Holding stand pose. Adjust sliders live.':'Servos released.';
  }catch(error){
    status.textContent=`${label} failed: ${error.message}`;
  }finally{releaseBtn.disabled=false;busy=false;}
}
function buildPanels(data){
  const container=document.getElementById('legs');
  for(const leg of LEG_ORDER){
    const entry=data.legs.find(l=>l.leg===leg);
    if(!entry)continue;
    const section=document.createElement('section');
    section.innerHTML=`<h2>${leg}</h2>
      <p class="hint">Thigh ch${entry.thigh_channel} · Knee ch${entry.knee_channel} · sign ${entry.sign>0?'+1':'−1'}</p>`;
    for(const joint of ['thigh','knee']){
      const key=leg+'-'+joint;
      const div=document.createElement('div');
      div.className='joint';
      div.innerHTML=`<h3>${joint} offset <output id="value-${key}" for="slider-${key}">0°</output></h3>
        <input id="slider-${key}" aria-label="${leg} ${joint} offset" type="range" min="${data.offset_range[0]}" max="${data.offset_range[1]}" step="1" value="0">
        <div class="ends"><span>${data.offset_range[0]}°</span><span>0°</span><span>+${data.offset_range[1]}°</span></div>`;
      section.appendChild(div);
      div.querySelector('input').addEventListener('change',()=>setOffset(leg,joint));
    }
    container.appendChild(section);
  }
  built=true;
}
engageBtn.addEventListener('click',()=>post('/engage','Engage'));
releaseBtn.addEventListener('click',()=>post('/release','Release'));
(async()=>{
  try{
    const response=await fetch('/state',{cache:'no-store'});
    if(!response.ok)throw Error('Could not load state');
    const data=await response.json();
    buildPanels(data);
    show(data);
    status.textContent='Ready. Click "Engage stand pose" to hold.';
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

    print('holdcal running — reach it from your laptop at:', flush=True)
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
        print('holdcal:', error, file=sys.stderr)
        sys.exit(1)
