"""BRICQ walklab: slow, repeatable, straight-crawl test service.

Launch
------
    bricq walklab          # default: fake bus, no hardware writes ever
    bricq walklab real     # explicit opt-in: real servo bus

The opt-in is the only way to touch hardware. Preview + arm + run are all
gated behind an explicit sequence even in real mode: a preview binds a plan
to a fingerprint, arming requires the matching plan_id with an unchanged
fingerprint, and run launches the single worker thread.

The brief (BRICQ-walklab.md) drives this module; see _walklab_planner for
trajectory details and _walklab_runner for the state machine.
"""
import math
import os
import signal
import sys
from threading import Lock

from flask import Flask, Response, jsonify, request

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import hardware  # noqa: E402
from modes import _walklab_planner as planner  # noqa: E402
from modes import _walklab_runner as runner  # noqa: E402


# Plan factory registry: plan name → (constructor, allowed param keys).
_PLAN_FACTORIES = {
    'reference_hold':   (planner.reference_hold,   ('seconds',)),
    'unloaded_line':    (planner.unloaded_line,    ('leg', 'length_mm', 'seconds')),
    'body_shift':       (planner.body_shift,       ('forward_mm', 'seconds')),
    'lift_and_replace': (planner.lift_and_replace, ('leg', 'lift_mm', 'speed')),
    'single_placement': (planner.single_placement, ('leg', 'forward_mm', 'speed')),
    'one_cycle':        (planner.one_cycle,        ('forward_mm', 'speed')),
}


def _coerce_finite_number(value, label):
    if isinstance(value, bool):
        raise ValueError('%s must be a number, got bool.' % label)
    if not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError('%s must be a finite number.' % label)
    return float(value)


def _coerce_leg(value):
    if value not in hardware.LEG_SIGNS:
        raise ValueError(
            'leg must be one of %s' % sorted(hardware.LEG_SIGNS))
    return value


def _build_plan(spec):
    if not isinstance(spec, dict):
        raise ValueError('Expected a JSON object.')
    name = spec.get('plan')
    if name not in _PLAN_FACTORIES:
        raise ValueError('plan must be one of %s' % sorted(_PLAN_FACTORIES))
    factory, allowed = _PLAN_FACTORIES[name]
    params = spec.get('params', {}) or {}
    if not isinstance(params, dict):
        raise ValueError('params must be a JSON object.')
    kwargs = {}
    for key in allowed:
        if key in params:
            if key == 'leg':
                kwargs[key] = _coerce_leg(params[key])
            else:
                kwargs[key] = _coerce_finite_number(params[key], key)
    return factory(**kwargs)


def create_app(bus):
    """Build the Flask app. `bus` must be a ServoBus. For fake mode, pass
    `hardware.FakeServoBus()` explicitly — this module does not default to
    the real hardware under any circumstance."""
    run = runner.Runner(bus)
    lock = Lock()

    app = Flask(__name__)
    app.config['MAX_CONTENT_LENGTH'] = 4096
    app.config['WALKLAB_BUS'] = bus
    app.config['WALKLAB_RUNNER'] = run
    app.config['WALKLAB_LOCK'] = lock

    def _snapshot():
        snap = run.state()
        snap['plan_catalog'] = sorted(_PLAN_FACTORIES)
        snap['legs'] = sorted(hardware.LEG_SIGNS)
        snap['hips'] = {k: list(v) for k, v in planner.HIPS.items()}
        snap['ref_toe'] = {k: list(v) for k, v in planner.REF_TOE.items()}
        snap['required_margin'] = planner.stability_required_margin()
        return snap

    @app.errorhandler(ValueError)
    def _invalid(error):
        return jsonify(error=str(error)), 400

    @app.errorhandler(planner.PlanError)
    def _plan_error(error):
        # Concurrent-motion attempt is a 409; everything else is a 400.
        text = str(error)
        status = 409 if 'running' in text.lower() or 'already' in text.lower() else 400
        return jsonify(error=text), status

    @app.get('/health')
    def _health():
        return jsonify({'healthy': True, 'armed': run.state()['armed'],
                        'mode': 'walklab'})

    @app.get('/state')
    def _get_state():
        return jsonify(_snapshot())

    @app.post('/preview')
    def _preview():
        data = request.get_json(silent=True)
        plan = _build_plan(data if isinstance(data, dict) else {})
        plan_id = run.preview(plan)
        margins = _polygon_margin_samples(plan)
        return jsonify({
            'plan_id': plan_id,
            'plan': plan.name,
            'frames': len(plan.frames),
            'duration_seconds': plan.frames[-1].t if plan.frames else 0.0,
            'min_polygon_margin': min(margins) if margins else None,
            'state': _snapshot(),
        })

    @app.post('/arm')
    def _arm():
        data = request.get_json(silent=True)
        if not isinstance(data, dict) or 'plan_id' not in data:
            raise ValueError('Expected a JSON object with a "plan_id" field.')
        run.arm(data['plan_id'])
        return jsonify(_snapshot())

    @app.post('/run')
    def _run():
        data = request.get_json(silent=True) or {}
        heartbeat = data.get('heartbeat_seconds')
        if heartbeat is not None:
            heartbeat = _coerce_finite_number(heartbeat, 'heartbeat_seconds')
            if heartbeat <= 0:
                raise ValueError('heartbeat_seconds must be > 0.')
        run.run(heartbeat_seconds=heartbeat)
        return jsonify(_snapshot())

    @app.post('/heartbeat')
    def _heartbeat():
        run.heartbeat()
        return jsonify(_snapshot())

    @app.post('/stop')
    def _stop():
        run.stop()
        return jsonify(_snapshot())

    @app.post('/release')
    def _release():
        run.release()
        return jsonify(_snapshot())

    @app.get('/csv')
    def _csv():
        return Response(run.csv_log(), mimetype='text/csv',
                        headers={'Content-Disposition':
                                 'attachment; filename=walklab_last_plan.csv'})

    @app.get('/')
    def _index():
        return Response(_PAGE, mimetype='text/html')

    return app


def _polygon_margin_samples(plan, sample_count=12):
    """Sample a few frames and compute their support-polygon margin. Used by
    /preview to surface stability info before the operator arms."""
    if not plan.frames:
        return []
    step = max(1, len(plan.frames) // sample_count)
    margins = []
    for i in range(0, len(plan.frames), step):
        frame = plan.frames[i]
        planted = {}
        for leg, cmd in frame.legs.items():
            x_hip, z_hip = planner.reconstruct_hip_toe(leg, cmd)
            # Flag the leg as planted iff its hip-frame z is within 1 mm of
            # the standing height.
            if abs(z_hip - planner.REF_TOE[leg][1]) < 1.0:
                planted[leg] = (planner.HIPS[leg][0] + x_hip, planner.HIPS[leg][1])
        if len(planted) >= 3:
            try:
                margins.append(planner.polygon_margin(planted, planner.BODY_COM_XY))
            except planner.PlanError:
                margins.append(float('-inf'))
    return margins


def release_all(app):
    run = app.config['WALKLAB_RUNNER']
    run.release()


_PAGE = r'''<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>BRICQ walklab</title>
<style>
:root{color-scheme:dark}*{box-sizing:border-box}body{font:15px system-ui;background:#101827;color:#edf2fa;max-width:960px;margin:28px auto;padding:0 18px}p{color:#bac8da;line-height:1.5}section{background:#1c293c;border:1px solid #34455d;border-radius:14px;padding:20px;margin:16px 0}h2{margin:0 0 10px}label{display:block;margin:10px 0 4px;color:#bac8da;font-size:13px}input,select{width:100%;padding:8px 10px;background:#0b1220;border:1px solid #34455d;border-radius:6px;color:#edf2fa;font:inherit}.row{display:flex;gap:12px;flex-wrap:wrap}.row>*{flex:1;min-width:160px}button{font:inherit;background:#2563eb;color:white;border:0;border-radius:8px;padding:10px 18px;margin:8px 8px 0 0;cursor:pointer}button.danger{background:#b91c1c}button.ok{background:#15803d}:disabled{opacity:.5;cursor:not-allowed}#status{min-height:1.5em;color:#fde68a}table{width:100%;border-collapse:collapse;margin-top:10px;font-size:13px}th,td{padding:4px 8px;border-bottom:1px solid #34455d;text-align:left}code{background:#0b1220;padding:2px 6px;border-radius:4px;font-size:12px}
.pill{display:inline-block;background:#0b1220;border:1px solid #34455d;padding:3px 10px;border-radius:999px;margin:0 6px 0 0;font-size:12px}
.pill.ok{color:#86efac;border-color:#15803d}
.pill.bad{color:#fca5a5;border-color:#b91c1c}
svg{background:#0b1220;border:1px solid #34455d;border-radius:8px;display:block;margin-top:10px}
</style>
<h1>walklab</h1>
<p>Supported trials only. Keep a physical catch under the robot and an accessible power cutoff. Every motion is a deliberate preview → arm → run.</p>
<p id="status" role="status">Loading…</p>

<section>
<h2>State</h2>
<div id="pills"></div>
<div style="margin-top:10px"><code id="fp">—</code></div>
<button id="release-btn" class="danger" type="button">Release (E-STOP, latched)</button>
</section>

<section>
<h2>1. Preview</h2>
<label for="plan-select">Plan</label>
<select id="plan-select">
  <option value="reference_hold">Reference hold</option>
  <option value="unloaded_line">Unloaded line (body supported)</option>
  <option value="body_shift">Body shift (four feet down)</option>
  <option value="lift_and_replace">Lift and replace</option>
  <option value="single_placement">Single placement</option>
  <option value="one_cycle">One full cycle</option>
</select>
<div id="params" class="row"></div>
<button id="preview-btn" type="button">Preview</button>
<div id="preview-out" style="margin-top:12px"></div>
<svg id="topview" viewBox="-250 -250 500 500" width="100%" height="320"></svg>
</section>

<section>
<h2>2. Arm &amp; Run</h2>
<label for="heartbeat">Heartbeat timeout (seconds, blank = none)</label>
<input id="heartbeat" type="number" step="0.1" min="0.1" value="2.0">
<button id="arm-btn" type="button" disabled>Arm</button>
<button id="run-btn" class="ok" type="button" disabled>Run</button>
<button id="stop-btn" type="button">Stop</button>
<a id="csv-link" href="/csv" style="margin-left:10px;color:#60a5fa">Download CSV</a>
</section>

<section>
<h2>Leg commands (last written frame)</h2>
<table id="legs"><thead><tr><th>Leg</th><th>Thigh ch</th><th>Knee ch</th><th>Thigh°</th><th>Knee°</th></tr></thead><tbody></tbody></table>
</section>

<script>
const PARAM_SCHEMAS={
  reference_hold:[{k:'seconds',label:'Seconds',default:1.0,step:0.1}],
  unloaded_line:[{k:'leg',label:'Leg',default:'front-left',kind:'leg'},{k:'length_mm',label:'Length (mm)',default:20,step:1},{k:'seconds',label:'Seconds',default:1.5,step:0.1}],
  body_shift:[{k:'forward_mm',label:'Forward (mm)',default:10,step:1},{k:'seconds',label:'Seconds',default:0.6,step:0.1}],
  lift_and_replace:[{k:'leg',label:'Leg',default:'front-left',kind:'leg'},{k:'lift_mm',label:'Lift height (mm)',default:15,step:1},{k:'speed',label:'Speed ×',default:1.0,step:0.1,min:0.5,max:3.0,kind:'slider'}],
  single_placement:[{k:'leg',label:'Leg',default:'front-left',kind:'leg'},{k:'forward_mm',label:'Advance (mm)',default:20,step:1},{k:'speed',label:'Speed ×',default:1.0,step:0.1,min:0.5,max:3.0,kind:'slider'}],
  one_cycle:[{k:'forward_mm',label:'Stride (mm)',default:15,step:1},{k:'speed',label:'Speed ×',default:1.0,step:0.1,min:0.5,max:3.0,kind:'slider'}],
};
const planSelect=document.getElementById('plan-select');
const paramsEl=document.getElementById('params');
const previewBtn=document.getElementById('preview-btn');
const previewOut=document.getElementById('preview-out');
const armBtn=document.getElementById('arm-btn');
const runBtn=document.getElementById('run-btn');
const stopBtn=document.getElementById('stop-btn');
const releaseBtn=document.getElementById('release-btn');
const pills=document.getElementById('pills');
const fpEl=document.getElementById('fp');
const statusEl=document.getElementById('status');
const legsTbody=document.querySelector('#legs tbody');
const heartbeatInput=document.getElementById('heartbeat');
const topview=document.getElementById('topview');
let currentPlanId=null;
let lastState=null;
let legsList=[];

function renderParams(){
  const schema=PARAM_SCHEMAS[planSelect.value];
  paramsEl.innerHTML='';
  for(const field of schema){
    const wrap=document.createElement('div');
    const lbl=document.createElement('label');lbl.textContent=field.label;
    wrap.appendChild(lbl);
    let inp;
    if(field.kind==='leg'){
      inp=document.createElement('select');
      for(const leg of legsList){
        const opt=document.createElement('option');opt.value=leg;opt.textContent=leg;
        if(leg===field.default)opt.selected=true;
        inp.appendChild(opt);
      }
    }else if(field.kind==='slider'){
      inp=document.createElement('input');
      inp.type='range';inp.min=field.min;inp.max=field.max;inp.step=field.step;inp.value=field.default;
      const readout=document.createElement('span');readout.style.marginLeft='10px';readout.textContent=Number(field.default).toFixed(1);
      lbl.appendChild(readout);
      inp.addEventListener('input',()=>{readout.textContent=Number(inp.value).toFixed(1);});
    }else{
      inp=document.createElement('input');
      inp.type='number';inp.step=field.step;inp.value=field.default;
    }
    inp.dataset.key=field.k;
    wrap.appendChild(inp);
    paramsEl.appendChild(wrap);
  }
}
planSelect.addEventListener('change',renderParams);

function collectParams(){
  const out={};
  for(const el of paramsEl.querySelectorAll('[data-key]')){
    out[el.dataset.key]=(el.tagName==='SELECT')?el.value:Number(el.value);
  }
  return out;
}

function renderState(s){
  lastState=s;
  legsList=s.legs||[];
  if(paramsEl.children.length===0)renderParams();
  pills.innerHTML='';
  const addPill=(text,cls)=>{const p=document.createElement('span');p.className='pill'+(cls?' '+cls:'');p.textContent=text;pills.appendChild(p);};
  addPill('state: '+s.state,s.state==='running'?'ok':(s.state==='released'||s.fault)?'bad':'');
  if(s.plan)addPill('plan: '+s.plan);
  if(s.armed)addPill('armed','ok');
  if(s.released)addPill('released','bad');
  if(s.fault)addPill('fault: '+s.fault,'bad');
  addPill('frames: '+s.frames_written);
  addPill('overruns: '+(s.overruns?s.overruns.length:0),(s.overruns&&s.overruns.length)?'bad':'');
  if(s.stop_reason)addPill('stop: '+s.stop_reason);
  fpEl.textContent='fingerprint '+(s.current_fingerprint||'—')+(s.plan_fingerprint&&s.plan_fingerprint!==s.current_fingerprint?' (bound '+s.plan_fingerprint+' is STALE)':'');
  armBtn.disabled=!currentPlanId||s.released||s.running;
  runBtn.disabled=!s.armed||s.running||s.released;
  stopBtn.disabled=!s.running;
  releaseBtn.disabled=s.released;
  legsTbody.innerHTML='';
  const positions=s.positions||{};
  for(const leg of legsList){
    const ch=null;
    const row=document.createElement('tr');
    row.innerHTML='<td>'+leg+'</td><td colspan=2>—</td><td>'+(positions[0]!==undefined?'':'')+'</td><td></td>';
    legsTbody.appendChild(row);
  }
  drawTopView(s);
}

function drawTopView(s){
  topview.innerHTML='';
  const ns='http://www.w3.org/2000/svg';
  // Axes
  const g=document.createElementNS(ns,'g');
  g.setAttribute('stroke','#34455d');g.setAttribute('fill','none');
  const ax=document.createElementNS(ns,'line');ax.setAttribute('x1',-240);ax.setAttribute('x2',240);ax.setAttribute('y1',0);ax.setAttribute('y2',0);g.appendChild(ax);
  const ay=document.createElementNS(ns,'line');ay.setAttribute('x1',0);ay.setAttribute('x2',0);ay.setAttribute('y1',-240);ay.setAttribute('y2',240);g.appendChild(ay);
  topview.appendChild(g);
  // Hips + REF toes
  const hips=s.hips||{};
  const toes=s.ref_toe||{};
  for(const leg in hips){
    const [hx,hy]=hips[leg];
    const tx=hx+(toes[leg]?toes[leg][0]:0);
    const ty=hy;
    const hip=document.createElementNS(ns,'circle');
    hip.setAttribute('cx',hx);hip.setAttribute('cy',hy);hip.setAttribute('r',4);
    hip.setAttribute('fill','#60a5fa');topview.appendChild(hip);
    const foot=document.createElementNS(ns,'circle');
    foot.setAttribute('cx',tx);foot.setAttribute('cy',ty);foot.setAttribute('r',6);
    foot.setAttribute('fill','#86efac');topview.appendChild(foot);
    const link=document.createElementNS(ns,'line');
    link.setAttribute('x1',hx);link.setAttribute('x2',tx);link.setAttribute('y1',hy);link.setAttribute('y2',ty);
    link.setAttribute('stroke','#34455d');topview.appendChild(link);
  }
  // CoM marker (body origin)
  const com=document.createElementNS(ns,'circle');
  com.setAttribute('cx',0);com.setAttribute('cy',0);com.setAttribute('r',3);com.setAttribute('fill','#fbbf24');
  topview.appendChild(com);
}

async function get(path){
  const r=await fetch(path,{cache:'no-store'});
  const data=await r.json();
  if(!r.ok)throw Error(data.error||'request failed');
  return data;
}
async function post(path,body){
  const r=await fetch(path,{method:'POST',headers:body?{'Content-Type':'application/json'}:{},body:body?JSON.stringify(body):null});
  const data=await r.json();
  if(!r.ok)throw Error(data.error||'request failed');
  return data;
}

previewBtn.addEventListener('click',async()=>{
  previewOut.textContent='';
  try{
    const result=await post('/preview',{plan:planSelect.value,params:collectParams()});
    currentPlanId=result.plan_id;
    const margin=result.min_polygon_margin;
    previewOut.innerHTML='Plan <code>'+result.plan_id+'</code> — '+result.frames+' frames over '+result.duration_seconds.toFixed(2)+'s. Min polygon margin: '+(margin===null?'n/a':margin.toFixed(1)+' mm');
    renderState(result.state);
    statusEl.textContent='Preview OK. Arm when ready.';
  }catch(e){statusEl.textContent='Preview failed: '+e.message;}
});
armBtn.addEventListener('click',async()=>{
  try{
    const s=await post('/arm',{plan_id:currentPlanId});
    renderState(s);
    statusEl.textContent='Armed. Press Run to start the worker.';
  }catch(e){statusEl.textContent='Arm failed: '+e.message;}
});
runBtn.addEventListener('click',async()=>{
  try{
    const hb=Number(heartbeatInput.value);
    const payload=hb>0?{heartbeat_seconds:hb}:{};
    const s=await post('/run',payload);
    renderState(s);
    statusEl.textContent='Running. Send a heartbeat or press Stop before the timeout.';
  }catch(e){statusEl.textContent='Run failed: '+e.message;}
});
stopBtn.addEventListener('click',async()=>{
  try{renderState(await post('/stop',null));statusEl.textContent='Stopped.';}catch(e){statusEl.textContent='Stop failed: '+e.message;}
});
releaseBtn.addEventListener('click',async()=>{
  try{renderState(await post('/release',null));statusEl.textContent='Released. Restart the mode to re-enable writes.';}catch(e){statusEl.textContent='Release failed: '+e.message;}
});

setInterval(async()=>{
  try{renderState(await get('/state'));}catch(_){ }
},500);
(async()=>{
  try{renderState(await get('/state'));statusEl.textContent='Ready. Pick a plan and preview.';}catch(e){statusEl.textContent=e.message;}
})();
</script>
</html>'''


def main(mode_arg=None):
    """Entry point. `mode_arg` comes from `bricq walklab <arg>`:
       - None  → fake bus (default, zero hardware interaction)
       - 'real' → real servo bus (opt-in; still requires per-run arming)
    """
    if mode_arg in (None, 'fake'):
        bus = hardware.FakeServoBus()
        banner = 'FAKE bus — no hardware writes'
    elif mode_arg == 'real':
        bus = hardware.default_bus()
        banner = 'REAL bus — arming will drive the servos'
    else:
        print('walklab: unknown mode %r (use "real" or omit)' % mode_arg,
              file=sys.stderr)
        sys.exit(2)

    app = create_app(bus)

    def _cleanup(*_):
        release_all(app)
        sys.exit(0)

    signal.signal(signal.SIGINT, _cleanup)
    signal.signal(signal.SIGTERM, _cleanup)

    print('walklab running (%s) — open:' % banner, flush=True)
    print('  USB   http://10.12.194.1:5000', flush=True)
    print('  Wi-Fi http://bricq.local:5000', flush=True)
    try:
        app.run(host='0.0.0.0', port=5000, threaded=True, debug=False)
    finally:
        release_all(app)


if __name__ == '__main__':
    arg = sys.argv[1] if len(sys.argv) > 1 else None
    main(arg)
