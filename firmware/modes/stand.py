"""Stand pose tuning: find a stable whole-body crouch before coordinated motion.

Two sliders (thigh, knee) drive all four legs at once. Left-side legs receive a
sign flip so the mirrored servos agree with the commanded body angle. Each
slider commit writes the new pose to hardware.CONFIG_PATH — the calibration
file lives outside the release dir, so it survives `bricq update` and is
available to the next-launched mode. Per-leg leveling offsets are saved
separately and used by stand and walking planners."""
import math
import os
import signal
import sys
from threading import Lock

from flask import Flask, Response, jsonify, request

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import hardware  # noqa: E402


def create_app(bus, save=None, save_offsets=None):
    legs = {name: hardware.resolve_leg(name) for name in hardware.LEG_SIGNS}
    pose = dict(hardware.STAND_POSE)
    offsets = {name: dict(hardware.LEG_OFFSETS[name]) for name in legs}
    engaged = False
    lock = Lock()

    app = Flask(__name__)
    app.config['MAX_CONTENT_LENGTH'] = 2048
    app.config['STAND_BUS'] = bus
    app.config['STAND_LEGS'] = legs
    app.config['STAND_POSE'] = pose
    app.config['STAND_LOCK'] = lock
    app.config['STAND_SAVE'] = save

    def snapshot():
        return {
            'pose': dict(pose),
            'offsets': {name: dict(value) for name, value in offsets.items()},
            'offset_range': list(hardware.LEG_OFFSET_RANGE),
            'engaged': engaged,
            'legs': [
                {'leg': name,
                 'sign': hardware.LEG_SIGNS[name],
                 'thigh_channel': channels['thigh'],
                 'knee_channel': channels['knee']}
                for name, channels in legs.items()
            ],
        }

    def commands(candidate_pose, candidate_offsets):
        result = []
        lo, hi = hardware.ANGLE_RANGE
        for name, channels in legs.items():
            sign = hardware.LEG_SIGNS[name]
            for joint, channel in channels.items():
                angle = sign * (candidate_pose[joint] + candidate_offsets[name][joint])
                trimmed = angle + hardware.SERVO_TRIMS.get(channel, 0)
                if not lo <= angle <= hi or not lo <= trimmed <= hi:
                    raise ValueError('%s %s: pose + offset + servo trim exceeds servo range.' % (name, joint))
                result.append((channel, angle))
        return result

    def apply_pose():
        nonlocal engaged
        for channel, angle in commands(pose, offsets):
            bus.set_angle(channel, angle)
        engaged = True

    def parse_angle(key, value):
        lo, hi = hardware.ANGLE_RANGE
        if (isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or not lo <= value <= hi):
            raise ValueError(
                '%s angle must be between %d and +%d degrees.' % (key, lo, hi))
        return int(round(value))

    @app.errorhandler(ValueError)
    def _invalid(error):
        return jsonify(error=str(error)), 400

    @app.get('/state')
    def _get_state():
        with lock:
            return jsonify(snapshot())

    @app.post('/pose')
    def _set_pose():
        data = request.get_json(silent=True)
        if not isinstance(data, dict):
            raise ValueError('Expected a JSON object.')
        updates = {key: parse_angle(key, data[key])
                   for key in ('thigh', 'knee') if key in data}
        with lock:
            candidate = dict(pose, **updates)
            commands(candidate, offsets)
            if save is not None:
                try:
                    save(candidate)
                except OSError as error:
                    raise ValueError('Could not save pose: ' + str(error))
            pose.update(candidate)
            apply_pose()
            return jsonify(snapshot())

    @app.post('/offset')
    def _set_offset():
        data = request.get_json(silent=True)
        if not isinstance(data, dict):
            raise ValueError('Expected a JSON object.')
        name, joint, value = data.get('leg'), data.get('joint'), data.get('offset')
        if not isinstance(name, str) or name not in offsets or joint not in ('thigh', 'knee'):
            raise ValueError('Unknown leg or joint.')
        lo, hi = hardware.LEG_OFFSET_RANGE
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value) or not lo <= value <= hi):
            raise ValueError('Offset must be between %d and %d degrees.' % (lo, hi))
        with lock:
            candidate = {leg: dict(entry) for leg, entry in offsets.items()}
            candidate[name][joint] = int(round(value))
            commands(pose, candidate)
            if save_offsets is not None:
                try:
                    save_offsets(candidate)
                except OSError as error:
                    raise ValueError('Could not save offsets: ' + str(error))
            offsets.update(candidate)
            if engaged:
                apply_pose()
            return jsonify(snapshot())

    @app.post('/release')
    def _release():
        nonlocal engaged
        with lock:
            for channels in legs.values():
                bus.release(channels['thigh'])
                bus.release(channels['knee'])
            engaged = False
            return jsonify(snapshot())

    @app.get('/health')
    def _health():
        return jsonify({'healthy': True, 'armed': True, 'mode': 'stand'})

    @app.get('/')
    def _index():
        return Response(_PAGE, mimetype='text/html')

    return app


def release_all(app):
    bus = app.config['STAND_BUS']
    legs = app.config['STAND_LEGS']
    lock = app.config['STAND_LOCK']
    with lock:
        for channels in legs.values():
            bus.release(channels['thigh'])
            bus.release(channels['knee'])


_PAGE = r'''<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>BRICQ stand pose</title>
<style>
:root{color-scheme:dark}*{box-sizing:border-box}body{font:16px system-ui;background:#101827;color:#edf2fa;max-width:720px;margin:36px auto;padding:0 20px}p{color:#bac8da;line-height:1.5}section{background:#1c293c;border:1px solid #34455d;border-radius:16px;padding:24px;margin:20px 0}h2{margin-top:0}output{display:block;font-size:36px;font-weight:700;margin:18px 0}input[type=range]{width:100%;margin:18px 0;accent-color:#60a5fa}.ends{display:flex;justify-content:space-between;color:#bac8da}button{font:inherit;background:#2563eb;color:white;border:0;border-radius:9px;padding:12px 24px;margin-top:20px;cursor:pointer}button.danger{background:#b91c1c}:disabled{opacity:.5}#status{min-height:1.5em}.hint{font-size:14px}code{background:#0b1220;padding:2px 6px;border-radius:4px}table{width:100%;border-collapse:collapse;margin-top:12px}th,td{text-align:left;padding:6px 8px;border-bottom:1px solid #34455d;font-size:14px}
</style>
<h1>Stand pose</h1>
<p>Drag the sliders to find a stable crouch. Both angles apply to all four legs at once; left-side legs are automatically sign-flipped. Each commit saves to the calibration file (outside the release dir) — survives <code>bricq update</code>.</p>
<p id="status" role="status">Connecting…</p>
<button id="engage-btn" type="button">Apply saved stand pose</button>
<section>
<h2>Thigh</h2>
<output id="thigh-value" for="thigh-slider">0°</output>
<input id="thigh-slider" aria-label="Thigh angle" type="range" min="-90" max="90" step="1" value="0">
<div class="ends"><span>−90°</span><span>0°</span><span>+90°</span></div>
<p class="hint">Positive swings the leg forward. Stand pose usually wants this near 0.</p>
</section>
<section>
<h2>Knee</h2>
<output id="knee-value" for="knee-slider">0°</output>
<input id="knee-slider" aria-label="Knee angle" type="range" min="-90" max="90" step="1" value="0">
<div class="ends"><span>−90°</span><span>0°</span><span>+90°</span></div>
<p class="hint">Positive tucks the knee under the body (lifting the foot). Stand pose wants this positive to crouch.</p>
</section>
<section>
<h2>Level each leg</h2>
<p>Place the robot on a flat surface and apply the stand pose. Adjust one leg at a time in small steps until all feet touch and share the weight. Thigh and knee offsets use the same direction convention on both sides.</p>
<p class="hint">Each adjustment saves automatically and carries into crawl and trot. Offsets are added to the two whole-body angles above. After Release, adjustments save without moving servos; apply the stand pose to resume.</p>
<div id="leveling"></div>
</section>
<section>
<h2>Servos</h2>
<table id="legs"><thead><tr><th>Leg</th><th>Sign</th><th>Thigh ch</th><th>Knee ch</th></tr></thead><tbody></tbody></table>
<button id="release-btn" class="danger" type="button">Release all servos</button>
</section>
<script>
const status=document.getElementById('status');
const thighSlider=document.getElementById('thigh-slider');
const kneeSlider=document.getElementById('knee-slider');
const thighValue=document.getElementById('thigh-value');
const kneeValue=document.getElementById('knee-value');
const releaseBtn=document.getElementById('release-btn');
const engageBtn=document.getElementById('engage-btn');
let busy=false;
let panelsBuilt=false;
function fmt(a){return `${a>0?'+':''}${a}°`}
function show(data){
  if(!panelsBuilt){
    const container=document.getElementById('leveling');
    for(const leg of data.legs){
      const panel=document.createElement('div');
      const heading=document.createElement('h3');heading.textContent=leg.leg;panel.appendChild(heading);
      for(const joint of ['thigh','knee']){
        const key=leg.leg+'-'+joint;
        const row=document.createElement('div');
        row.innerHTML=`<label for="offset-${key}">${joint} offset: <span id="offset-value-${key}"></span></label>
          <input id="offset-${key}" type="range" min="${data.offset_range[0]}" max="${data.offset_range[1]}" step="1">
          <button type="button" aria-label="Decrease ${leg.leg} ${joint}">−1°</button>
          <button type="button" aria-label="Increase ${leg.leg} ${joint}">+1°</button>
          <button type="button">Reset ${joint}</button>`;
        const slider=row.querySelector('input');
        const commit=value=>send({leg:leg.leg,joint,offset:value},'Leveling','/offset');
        slider.addEventListener('input',()=>{document.getElementById('offset-value-'+key).textContent=fmt(Number(slider.value))+' (preview)';});
        slider.addEventListener('change',()=>commit(Number(slider.value)));
        const buttons=row.querySelectorAll('button');
        buttons[0].onclick=()=>commit(Math.max(data.offset_range[0],Number(slider.value)-1));
        buttons[1].onclick=()=>commit(Math.min(data.offset_range[1],Number(slider.value)+1));
        buttons[2].onclick=()=>commit(0);
        panel.appendChild(row);
      }
      container.appendChild(panel);
    }
    panelsBuilt=true;
  }
  for(const [leg,joints] of Object.entries(data.offsets)){
    for(const [joint,value] of Object.entries(joints)){
      document.getElementById('offset-'+leg+'-'+joint).value=value;
      document.getElementById('offset-value-'+leg+'-'+joint).textContent=fmt(value);
    }
  }
  if(document.activeElement!==thighSlider){thighSlider.value=data.pose.thigh;}
  if(document.activeElement!==kneeSlider){kneeSlider.value=data.pose.knee;}
  thighValue.textContent=fmt(data.pose.thigh);
  kneeValue.textContent=fmt(data.pose.knee);
  const tbody=document.querySelector('#legs tbody');
  tbody.innerHTML='';
  for(const leg of data.legs){
    const row=document.createElement('tr');
    row.innerHTML=`<td>${leg.leg}</td><td>${leg.sign>0?'+1':'−1'}</td><td>${leg.thigh_channel}</td><td>${leg.knee_channel}</td>`;
    tbody.appendChild(row);
  }
}
function preview(){
  thighValue.textContent=`${fmt(Number(thighSlider.value))} (preview)`;
  kneeValue.textContent=`${fmt(Number(kneeSlider.value))} (preview)`;
}
async function send(payload,label,path='/pose'){
  if(busy)return;
  busy=true;
  thighSlider.disabled=true;kneeSlider.disabled=true;releaseBtn.disabled=true;
  document.querySelectorAll('#leveling input,#leveling button,#engage-btn').forEach(el=>el.disabled=true);
  try{
    const response=await fetch(path,{
      method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify(payload)
    });
    const data=await response.json();
    if(!response.ok)throw Error(data.error||'Pose rejected');
    show(data);
    status.textContent=data.engaged?'Saved and applied. All legs holding the fitted pose.':'Offsets saved. Servos remain released.';
  }catch(error){
    status.textContent=`${label} failed: ${error.message}`;
    try{const response=await fetch('/state',{cache:'no-store'});if(response.ok)show(await response.json());}catch(_){}
  }finally{
    thighSlider.disabled=false;kneeSlider.disabled=false;releaseBtn.disabled=false;busy=false;
    document.querySelectorAll('#leveling input,#leveling button,#engage-btn').forEach(el=>el.disabled=false);
  }
}
thighSlider.addEventListener('input',preview);
engageBtn.addEventListener('click',()=>send({},'Stand pose'));
kneeSlider.addEventListener('input',preview);
thighSlider.addEventListener('change',()=>send({thigh:Number(thighSlider.value)},'Thigh'));
kneeSlider.addEventListener('change',()=>send({knee:Number(kneeSlider.value)},'Knee'));
releaseBtn.addEventListener('click',async()=>{
  if(busy)return;
  busy=true;releaseBtn.disabled=true;
  try{
    const response=await fetch('/release',{method:'POST'});
    const data=await response.json();
    if(!response.ok)throw Error(data.error||'Release failed');
    show(data);
    status.textContent='All servos released. Robot has no holding torque.';
  }catch(error){
    status.textContent=`Release failed: ${error.message}`;
  }finally{releaseBtn.disabled=false;busy=false;}
});
(async()=>{
  try{
    const response=await fetch('/state',{cache:'no-store'});
    if(!response.ok)throw Error('Could not load state');
    show(await response.json());
    status.textContent='Ready. Move a slider to commit the pose.';
  }catch(error){status.textContent=error.message;}
})();
</script>
</html>'''


def main():
    bus = hardware.default_bus()
    app = create_app(bus, save=hardware.write_stand_pose,
                     save_offsets=hardware.write_leg_offsets)

    def _cleanup(*_):
        release_all(app)
        sys.exit(0)

    signal.signal(signal.SIGINT, _cleanup)
    signal.signal(signal.SIGTERM, _cleanup)

    print('stand running — reach it from your laptop at:', flush=True)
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
        print('stand:', error, file=sys.stderr)
        sys.exit(1)
