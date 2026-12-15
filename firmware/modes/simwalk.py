"""BRICQ Simwalk. Unity foot paths relative to the calibrated Pi stand."""
import math
import os
import secrets
import signal
import sys
import time
from threading import Event, RLock, Thread

from flask import Flask, jsonify, request

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import hardware
from modes import music
from modes import _walklab_planner as planner

LEGS = ('front-left', 'front-right', 'back-left', 'back-right')
OFFSETS = {'trot': (0, .5, .5, 0), 'crawl': (.25, .75, 0, .5)}
TIMEOUT = .60
HZ = 40


def foot(i, gait, phase, stride, lift, shift=9):
    """Gait.cs Foot with the tuned WalkLab swing fractions, in mm."""
    swing = .32 if gait == 'trot' else .18
    t = (phase - OFFSETS[gait][i]) % 1
    y = 0
    if t < swing:
        u = t / swing
        x = stride * ((planner.quintic(u) - swing*u)/(1-swing) - .5)
        y = lift * 16*u*u*(1-u)**2
    else:
        x = stride * (.5 - (t-swing)/(1-swing))
    if gait == 'crawl':
        x -= shift * math.cos(4*math.pi*(phase-.5*swing))
    return x, y


def number(data, key, low, high):
    v = data.get(key)
    if type(v) not in (int, float) or not low <= v <= high:
        raise ValueError(f'{key} must be between {low} and {high}')
    return v


def targets(settings, phase, forward, turn, blend, sway=0):
    gait, stride, lift, period = settings
    result = {}
    for i, leg in enumerate(LEGS):
        inner = (turn > 0) == leg.endswith('right')
        distance = stride * forward * (1-abs(turn) if inner else 1)
        dx, dy = foot(i, gait, phase, distance, lift)
        x, z = planner.REF_TOE[leg]
        side = 1 if leg.endswith('left') else -1
        cmd = planner.leg_command(leg, x + dx*blend, z - dy*blend - side*sway)
        for joint, angle in [('thigh', cmd.thigh_deg), ('knee', cmd.knee_deg)]:
            channel = hardware.resolve_leg(leg)[joint]
            if channel in result or not 0 <= channel < 16:
                raise ValueError('Check servo wiring for ' + leg)
            result[channel] = hardware.LEG_SIGNS[leg] * angle
    return result


def preflight(data):
    gait = data.get('gait')
    if gait not in ('trot', 'crawl'):
        raise ValueError('Select trot or crawl')
    settings = (gait, number(data, 'stride', 4, 80), number(data, 'lift', 2, 10),
                number(data, 'period', .5 if gait == 'trot' else .4, 3))
    # Sample both directions and the stationary inside pair. Live frames
    # are checked again by leg_command, including the current channel trims.
    for direction in (-1, 0, 1):
        for i in range(100):
            targets(settings, i/100, direction, 0, 1)
    return settings


class Driver:
    def __init__(self, bus):
        self.bus = bus
        self.lock = RLock()
        self.owner = None
        self.generation = secrets.token_hex(12)
        self.state = 'Released'
        self.positions = {}
        self.rest = {}
        self.last = None
        self.limited_until = 0

    def snapshot(self):
        return dict(state=self.state, armed=bool(self.owner), generation=self.generation,
                    limited=bool(self.owner and time.monotonic() < self.limited_until))

    def write(self, angles):
        for ch, angle in angles.items():
            previous = self.positions.get(ch)
            if previous is not None:
                # Bound changes even after a late frame or a joystick reversal.
                if abs(angle-previous) > 5 and self.state in ('Crawl', 'Trot', 'One cycle'):
                    self.limited_until = time.monotonic() + .6
                angle = max(previous-5, min(previous+5, angle))
            if angle != previous:
                self.bus.set_angle(ch, angle)
                self.positions[ch] = angle

    def halt(self, release=False, reason='Stopped'):
        self.owner = None
        self.generation = secrets.token_hex(12)
        self.state = reason
        if release:
            self.rest = {}
            self.positions.clear()
            failed = []
            for ch in hardware_channels():
                try:
                    self.bus.release(ch)
                except Exception:
                    failed.append(ch)
            self.state = 'Release failed on ' + str(failed) if failed else 'Released'

    def command(self, data, now):
        if not isinstance(data, dict):
            raise ValueError('Expected JSON object')
        op = data.get('op')
        if op in ('stop', 'release'):
            self.halt(op == 'release')
            return
        if self.owner and now-self.seen >= TIMEOUT:
            self.halt(reason='Link lost')
        if op == 'arm':
            if self.owner or data.get('generation') != self.generation:
                raise ValueError('Refresh status before starting')
            self.settings = preflight(data)
            self.limited_until = 0
            self.rest = targets(self.settings, 0, 0, 0, 0)
            self.forward = self.turn = self.phase = self.blend = 0
            self.single = False
            self.seq = 0
            self.seen = time.monotonic()
            self.owner = secrets.token_hex(16)
            self.state = 'Starting'
            return
        if not self.owner or data.get('token') != self.owner:
            raise ValueError('Press Stand to reconnect')
        seq = number(data, 'seq', 1, 2**53)
        if seq <= self.seq:
            raise ValueError('Stale input')
        if op in ('cycle', 'wiggle'):
            if self.single or self.forward or self.blend or self.positions != self.rest:
                raise ValueError('Wait for stand')
            if op == 'wiggle':
                for n in range(97):
                    targets(self.settings, 0, 0, 0, 0, 8*math.sin(4*math.pi*n/96))
            self.phase = 0
            self.single = op
            self.turn = 0
            self.state = 'Wiggle' if op == 'wiggle' else 'One cycle'
        elif op == 'drive':
            forward = number(data, 'forward', -1, 1)
            turn = number(data, 'turn', -1, 1)
            if not self.single:
                self.forward, self.turn = forward, turn
        else:
            raise ValueError('Invalid command')
        self.seq, self.seen = seq, now

    def tick(self, now):
        dt = 0 if self.last is None else min(.05, max(0, now-self.last))
        self.last = now
        if self.owner and now-self.seen >= TIMEOUT:
            self.halt(reason='Link lost')
        if not self.owner or not (self.single or self.forward):
            self.blend = self.phase = 0
            if self.rest:
                self.write(self.rest)
            if self.owner:
                self.state = 'Standing' if self.positions == self.rest else 'Returning'
            return
        self.phase += dt / (2.4 if self.single == 'wiggle' else self.settings[3])
        if self.single and self.phase >= 1:
            self.single = False
            self.phase = self.blend = 0
            self.state = 'Returning'
            self.write(self.rest)
            return
        self.phase %= 1
        if self.single == 'wiggle':
            sway = 8*math.sin(4*math.pi*self.phase)
            self.write(targets(self.settings, 0, 0, 0, 0, sway))
            return
        self.blend = min(1, self.blend + dt/.45)
        amount = 1 if self.single else self.forward
        self.state = 'One cycle' if self.single else self.settings[0].title()
        self.write(targets(self.settings, self.phase, amount, self.turn, self.blend))

    def run(self, done):
        while not done.is_set():
            start = time.monotonic()
            with self.lock:
                try:
                    self.tick(time.monotonic())
                except Exception as exc:
                    self.halt(True)
                    self.state = 'Fault: ' + str(exc) + ' / ' + self.state
            done.wait(max(.001, 1/HZ - (time.monotonic()-start)))


def hardware_channels():
    return {ch for leg in LEGS for ch in hardware.resolve_leg(leg).values()}


def create_app(driver, player=None):
    app = Flask(__name__)
    music.register(app, player or music.Player())
    app.config['MAX_CONTENT_LENGTH'] = 1024

    @app.get('/')
    def index():
        return PAGE, {'Cache-Control': 'no-store'}

    @app.get('/state')
    def state():
        with driver.lock:
            return jsonify(driver.snapshot()), {'Cache-Control': 'no-store'}

    @app.post('/command')
    def command():
        data = request.get_json()
        with driver.lock:
            try:
                driver.command(data, time.monotonic())
            except ValueError as exc:
                return jsonify(error=str(exc)), 409
            result = driver.snapshot()
            if data['op'] == 'arm':
                result['token'] = driver.owner
            return jsonify(result)
    return app


def main():
    hardware_channels()
    bus = hardware.default_bus()
    if isinstance(bus, hardware.FakeServoBus):
        raise RuntimeError('No real servo driver available. Check ServoKit installation.')
    driver = Driver(bus)
    player = music.Player()
    app = create_app(driver, player)
    done = Event()
    thread = Thread(target=driver.run, args=(done,), daemon=True)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    thread.start()
    print('Simwalk | http://bricq.local:5000 | USB http://10.12.194.1:5000', flush=True)
    music.announce(app.config['PLAYER_CODE'])
    try:
        app.run(host='0.0.0.0', port=5000, threaded=True, debug=False)
    finally:
        done.set()
        thread.join()
        driver.halt(True)
        player.stop()


PAGE = r"""<!doctype html>
<html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<title>BRICQ · Simwalk</title>
<style>
*{box-sizing:border-box}body{background:#0b141a;color:#ecf4f4;font:16px system-ui;margin:0 auto;
max-width:820px;padding:12px;user-select:none;overscroll-behavior:none}
header,.row,label{display:flex;align-items:center;gap:9px;justify-content:space-between}
header{margin-bottom:12px;font-weight:700;letter-spacing:1px}
#status{color:#8ae5cd;font-size:14px;letter-spacing:0;text-align:right}
button,select{background:#233640;color:inherit;border:1px solid #405662;border-radius:12px;
font:bold 15px system-ui;min-height:48px;flex:1;touch-action:manipulation}
button:disabled,select:disabled{opacity:.5}
#arm{background:#8ae5cd;color:#102624}#stop{background:#ff655c;color:#220805;font-size:19px;flex:1.55}
.pads{display:flex;justify-content:space-around;gap:14px;margin:12px 0}
.pad{width:min(43vw,39vh,260px);aspect-ratio:1;border:1px solid #395260;border-radius:50%;
position:relative;background:radial-gradient(#253f49,#111e26);touch-action:none}
.pad:before{content:"";position:absolute;background:#50727b;inset:15% 49.5%;border-radius:8px}
#turn:before{inset:49.5% 15%}
i{background:#91f0d7;width:31%;height:31%;border-radius:50%;position:absolute;
left:34.5%;top:34.5%;box-shadow:0 4px 14px #0006;pointer-events:none}
section{text-align:center;color:#aac1cf;font-size:13px;font-weight:600;line-height:2}
fieldset{border:0;padding:0;margin:8px 0}label{min-height:42px}
input{flex:1;min-width:0;accent-color:#86e9cf}output{min-width:72px;text-align:right}
small{color:#abc0c8;display:block;margin:10px 0}
@media(max-height:460px){.pads{margin:3px 0}header{margin-bottom:4px}button,select{min-height:40px}}
#songs{min-width:0;flex:2}#now{overflow-wrap:anywhere}
#cycle,#wiggle,#gait,#arm{min-width:0;padding:3px}
</style>
<header>BRICQ / SIMWALK <span id="status">Connecting…</span></header>
<div class="row"><select id="gait" aria-label="Gait"><option value="trot">Trot</option>
<option value="crawl">Crawl</option></select><button id="arm" disabled>Stand</button>
<button id="cycle" disabled>1 cycle</button><button id="wiggle" disabled>Wiggle</button></div>
<div class="pads"><section>DRIVE ↕<div class="pad" id="drive"><i></i></div></section>
<section>STEER ↔<div class="pad" id="turn"><i></i></div></section></div>
<div class="row"><button id="stop">STOP</button><button id="release">Release servos</button></div>
<small>Stop holds stand. Release cuts holding torque and the robot may drop. Support it first.</small>
<div class="row"><select id="songs" aria-label="Song"><option value="">No songs</option></select>
<button id="play" disabled>Play</button><button id="silence">Stop song</button></div>
<small id="now" role="status"></small>
<label id="pairAudio" hidden style="display:none">Music code
<input id="audioCode" type="text" maxlength="10" autocomplete="off" placeholder="From the Pi terminal"></label>
<a href="/player" target="_blank" rel="noopener" style="color:#8ae5cd">Open music library &amp; volume</a>
<fieldset id="tuning">
<label>Stride<input id="stride" type="range" min="4" max="80" value="12"><output></output></label>
<label>Lift<input id="lift" type="range" min="2" max="10" value="6"><output></output></label>
<label>Cycle<input id="period" type="range" min="0.5" max="3" step="0.05" value="1.2"><output></output></label>
<small id="pace"></small>
<small>Shorter cycles are faster. If rate limited, shorten stride, lower lift or increase cycle time.</small>
</fieldset>
<small>Stop to tune. Hold the left stick to walk. One cycle moves forward automatically. Use on a trusted network.</small>
<script>
const el=id=>document.getElementById(id), statusText=s=>el('status').textContent=s;
let token=null,generation=null,seq=0,epoch=0,busy=false,ready=false,arming=false,one=false,canDrive=false;
const axes={drive:0,turn:0},reset=[];
function tune(){
  for(const id of ['stride','lift','period']){
    const e=el(id);e.nextElementSibling.value=e.value+(id==='period'?' s':' mm');
  }
  const period=+el('period').value, stance=el('gait').value==='trot' ? 0.68 : 0.82;
  const speed=+el('stride').value/(10*period*stance);
  el('pace').textContent=(1/period).toFixed(2)+' cycles/s · Ideal full-stick speed '+speed.toFixed(1)+' cm/s';
}
el('gait').onchange=()=>{
  const trot=el('gait').value==='trot';
  el('period').min=trot ? 0.5 : 0.4;el('period').value=trot?1.2:2.4;tune();
};
el('tuning').oninput=tune;tune();
function display(s){
  generation=s.generation;
  statusText(s.state+(s.limited?' · Rate limited':''));
  el('arm').disabled=s.armed;
  el('tuning').disabled=el('gait').disabled=s.armed;
  ready=!!token && s.state==='Standing';
  canDrive=!!token && ['Standing','Trot','Crawl','Returning'].includes(s.state);
  if(ready && !one)el('cycle').disabled=!!axes.drive;
  else el('cycle').disabled=true;
  el('wiggle').disabled=el('cycle').disabled;
}
async function send(data){
  const res=await fetch('/command',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify(data),keepalive:true});
  const s=await res.json();if(!res.ok)throw Error(s.error||'Command rejected');return s;
}
async function refresh(){
  const n=epoch;
  try{const s=await (await fetch('/state',{cache:'no-store'})).json();
    if(n===epoch && !token && !arming)display(s);
  }catch{statusText('Offline')}
}
function clearPads(){reset.forEach(f=>f())}
async function halt(op='stop'){
  const n=++epoch;token=null;ready=arming=one=busy=false;clearPads();
  el('wiggle').disabled=el('cycle').disabled=el('arm').disabled=true;statusText('Stopping…');
  try{const s=await send({op});if(n===epoch)display(s)}
  catch{statusText('Link lost • check robot')}
}
el('arm').onclick=async()=>{
  const n=++epoch;arming=true;el('arm').disabled=true;
  try{
    const s=await send({op:'arm',generation,gait:el('gait').value,stride:+el('stride').value,
      lift:+el('lift').value,period:+el('period').value});
    if(n!==epoch)return;
    arming=false;token=s.token;seq=0;display(s);pulse();
  }catch(e){if(n===epoch){arming=false;statusText(e.message);el('arm').disabled=false}}
};
async function pulse(op='drive'){
  if(!token || busy)return;
  if(one){op=one;one=false}
  const n=epoch;busy=true;
  try{
    const s=await send({op,token,seq:++seq,forward:axes.drive,turn:axes.turn});
    if(n===epoch)display(s);
  }catch(e){if(n===epoch){one=false;token=null;clearPads();statusText(e.message);refresh()}}
  finally{if(n===epoch)busy=false}
}
for(const action of ['cycle','wiggle'])el(action).onclick=()=>{
  if(ready && !axes.drive && !one){
    one=action;clearPads();el('wiggle').disabled=el('cycle').disabled=true;pulse();
  }
};
el('stop').onclick=()=>halt();el('release').onclick=()=>halt('release');
for(const id of ['drive','turn']){
  const pad=el(id), knob=pad.firstElementChild, vertical=id==='drive';
  let pointer=null;
  function set(v){
    axes[id]=Math.abs(v)<.09?0:v;
    knob.style.transform=vertical?'translateY('+(-v*110)+'%)':'translateX('+(v*110)+'%)';
  }
  function move(e){
    if(e.pointerId!==pointer)return;
    const r=pad.getBoundingClientRect();
    const v=vertical?r.top+r.height/2-e.clientY:e.clientX-r.left-r.width/2;
    set(Math.min(1,Math.max(-1,v/(r.width*.34))));
  }
  function zero(){pointer=null;set(0)}
  reset.push(zero);
  pad.onpointerdown=e=>{
    if(!token || one || pointer!==null || !canDrive)return;
    pointer=e.pointerId;pad.setPointerCapture(pointer);move(e);pulse();
  };
  pad.onpointermove=move;
  pad.onlostpointercapture=pad.onpointercancel=pad.onpointerup=e=>{
    if(pointer===e.pointerId){zero();pulse()}
  };
}
function leave(){if(token || arming)halt()}
window.onpagehide=window.onblur=leave;
document.onvisibilitychange=()=>{if(document.hidden)leave()};
let songList='',audioRequest=0;
async function audio(op){
  const box=el('songs'), id=++audioRequest;
  const code=el('audioCode').value.trim().toLowerCase()||sessionStorage.bricqCode||'';
  try{
    const r=await fetch('/music',op?{method:'POST',headers:{'Content-Type':'application/json','X-Bricq-Code':code},
      body:JSON.stringify({op,name:box.value})}:{cache:'no-store'});
    if(op==='play' && r.status===403){
      el('pairAudio').hidden=false;el('pairAudio').style.display='flex';
      throw Error('Enter the music pairing code and press Play again.');
    }
    const s=await r.json();if(id!==audioRequest)return;
    if(!r.ok)throw Error(s.error||'Audio command failed');
    if(op==='play'){
      sessionStorage.bricqCode=code;el('audioCode').value='';
      el('pairAudio').hidden=true;el('pairAudio').style.display='none';
    }
    const key=JSON.stringify(s.songs);
    if(songList!==key){
      const old=box.value;
      box.replaceChildren(...s.songs.map(name=>new Option(name,name)));
      if(!s.songs.length)box.add(new Option('No songs',''));
      else if(s.songs.includes(old))box.value=old;
      songList=key;
    }
    el('play').disabled=!box.value;
    el('now').textContent=s.error||(s.playing?'Playing '+s.playing:
      s.songs.length?'Music stopped':'Upload from your PC with bricq music');
  }catch(e){if(id===audioRequest)el('now').textContent=e.message}
}
el('play').onclick=()=>audio('play');
el('silence').onclick=()=>audio('stop');
setInterval(()=>{if(!document.hidden)audio()},4000);
audio();
setInterval(()=>pulse(),100);
setInterval(()=>{if(!token && !document.hidden)refresh()},2000);
refresh();
</script></html>"""


if __name__ == '__main__':
    main()
