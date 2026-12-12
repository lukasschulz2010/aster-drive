'use strict';
/*NETWORK*/
(async function () {
  const $ = id => document.getElementById(id);
  const text = (id, value) => { if ($(id).textContent !== String(value)) $(id).textContent = value; };
  const pressed = (id, on) => $(id).setAttribute('aria-pressed', String(on));
  const screen = $('screen'), ctx = screen.getContext('2d', {alpha:false});
  const controls = [...document.querySelectorAll('button,select')];
  const lock = value => controls.forEach(b => b.disabled = value);
  lock(true);
  if (!ctx || !window.WebAssembly) throw new Error('Open this file in Safari or Chrome with WebAssembly enabled.');
  const sim = await createAster();
  let paused = matchMedia('(prefers-reduced-motion: reduce)').matches, manual = false, dirty = true, loading = false;
  let angle = .32, distance = 8, down = null, width = 800, mean = 30, count = 0;
  let last = 0, accumulator = 0, finished = 0, sound = false, audio, nextAudio = 0;
  let active = new Set(), keys = new Set(), touches = new Set();
  const held = key => keys.has(key) || touches.has(key);
  const getInput = () => [+manual,+held('ArrowLeft')-held('ArrowRight'),held('ArrowDown') ? -1 : +held('ArrowUp')];
  const observer = attachObserver(sim,$,text,getInput);
  /*LAB*/
  const play = '<svg viewBox="0 0 24 24"><path fill="currentColor" d="M6 4 20 12 6 20Z"/></svg>';
  const pause = '<svg viewBox="0 0 24 24"><path d="M8 5v14m8-14v14" style="stroke-width:4"/></svg>';
  function silence() {
    for (const a of active) { try { a.stop(); } catch {} }
    active.clear();
    nextAudio = 0;
  }
  function pump() {
    if (!audio || audio.state !== 'running' || !sound || paused) return;
    const rate = Number($('rate').value);
    if (nextAudio > audio.currentTime + .22) return;
    const p = sim._audio_tick() / 4;
    const buf = audio.createBuffer(1, 2400, 48000);
    buf.copyToChannel(sim.HEAPF32.subarray(p,p+2400), 0);
    const source = audio.createBufferSource();
    source.buffer = buf;
    source.playbackRate.value = rate;
    source.connect(audio.destination);
    if (nextAudio < audio.currentTime) nextAudio = audio.currentTime + .08;
    source.start(nextAudio);
    nextAudio += .05 / rate;
    active.add(source);
    source.onended = () => active.delete(source);
  }
  function state() {
    $('go').innerHTML = paused ? play : pause;
    $('go').setAttribute('aria-label',finished ? 'Restart' : paused ? 'Play' : 'Pause');
    const reason = ['', 'Finished', 'Drive stopped', 'Grade too steep'][finished];
    text('mode',reason || (paused ? 'Paused' : manual ? 'Manual' : heldBy ? 'Expert assist' : neural ? 'Neural' : 'Rules driver'));
    $('lamp').style.background = paused ? '#ffb669' : manual ? '#9accff' : '#89e4aa';
    text('manual',manual ? (parking?'Resume parking':neural?'Resume neural':'Rules driver') : 'Take over');
    pressed('manual',manual);pressed('neural',neural&&!manual);pressed('expert',!neural&&!manual);
    $('pad').hidden = !manual;
    text('gasButton',parking?'Reverse':'Accelerate');
    text('help',manual ? 'Arrow keys to drive · M to resume' :
      $('camera').selectedIndex ? 'C to switch views · T for telemetry' : 'Drag to orbit · Scroll to zoom · C to switch views');
    if (paused) silence();
    observer.state(paused,manual,loading);
  }
  function release() {
    keys.clear();
    touches.clear();
    document.querySelectorAll('[data-key]').forEach(b => b.classList.remove('down'));
  }
  function sync() {
    const d=f32(sim._stats(),17);
    const secs = Math.floor(d[0]);
    observer.update(d[0]);
    text('clock',String(Math.floor(secs/60)).padStart(2,'0')+':'+String(secs%60).padStart(2,'0'));
    text('speed',Math.round(Math.abs(d[3])));
    text('gear', d[4] < 0 ? 'R' : d[4] || 'N');
    text('rpm',Math.round(d[5]).toLocaleString('en-US'));
    text('limit',Math.round(d[7]));
    text('distance',(d[1]/1000).toFixed(2)+' / '+(d[2]/1000).toFixed(2)+' km');
    text('segment', ['Bridge','Tunnel','Roadworks','Rough pavement','Unmarked','Unpaved','Ramp'].find((_,i)=>d[16] & (1<<i)) || 'Route progress');
    $('progress').style.transform = 'scaleX('+Math.max(0, Math.min(1,d[1]/d[2]))+')';
    text('steer',d[8].toFixed(1)+'°');
    text('gas',Math.round(d[9]*100)+'%');
    text('stop',Math.round(d[10]*100)+'%');
    text('grade',d[11].toFixed(1)+'%');
    text('events',d[12]);
    text('grip',d[14].toFixed(2));
    text('resolution',screen.width+' × '+screen.height);
    labSync(d);
    if (d[13] && !finished) { finished = d[13]; paused = true; state(); }
  }
  function render() {
    const start = performance.now(), h = width*9/16;
    const ptr = sim._picture(width, $('camera').selectedIndex, angle, distance);
    if (!ptr) throw new Error('Frame generation failed.');
    if (screen.width !== width) {screen.width = width; screen.height = h;}
    framePtr=ptr;
    const bytes = new Uint8ClampedArray(sim.HEAPU8.buffer,ptr,width*h*4);
    ctx.putImageData(new ImageData(bytes,width,h),0,0);
    dirty = false;
    sync();
    mean = mean*.9 + .1*(performance.now()-start);
    if (++count >= 24 && !paused) {
      if (mean > 43 && width > 480) width -= 160;
      else if (mean < 21 && width < 960) width += 160;
      count = 0;
    }
  }
  function reset(warm = false, weatherOnly = false) {
    if (loading) return;
    stopReplay();
    loading = true;
    lock(true);
    release();
    silence();
    $('busy').hidden = false;
    requestAnimationFrame(()=>requestAnimationFrame(()=>{
      try {
        const k = $('weather').selectedIndex;
        if (weatherOnly) {
          if (!sim._climate(k)) throw new Error('Weather unavailable.');
        } else {
          if (!sim._start_drive($('route').selectedIndex,city()?+$('citySeed').value:1054,k)) throw new Error('Course unavailable.');
          manual = false;
          finished = 0;
          angle = .32;
          distance = 8;
          initLab();
          if (warm && !city()) for (let i=0; i<171; ++i) sim._tick(0,0,0);
        }
        screen.setAttribute('aria-label',$('route').value+' course in '+$('weather').value.toLowerCase()+' weather');
        observer.reset();
        state();
        render();
        loading = false;
        lock(false);editStops();
        $('scenario').querySelector('[value="5"]').disabled=!city();
        for(const k of [4,7])$('scenario').querySelector('[value="'+k+'"]').disabled=$('route').selectedIndex!==2;
        if($('scenario').selectedOptions[0]?.disabled)$('scenario').value='1';
        $('busy').hidden = true;
        last = performance.now();
        accumulator = 0;
      } catch (error) { text('busy',error.message); }
    }));
  }
  function loop(now) {
    if (!loading) {
      if (!paused) {
        accumulator += Math.min(150,Math.max(0,now-last))*Number($('rate').value);
        while (accumulator >= 50) {
          sim._tick(...getInput());
          accumulator -= 50;
          dirty = true;
          pump();
        }
      }
      last = now;
      if (dirty) render();
    }
    requestAnimationFrame(loop);
  }
  $('go').onclick = () => {
    if(!$('replay').hidden) { $('live').click(); return; }
    if (finished) { paused = false; reset(); return; }
    paused = !paused;
    state();
  };
  $('reset').onclick = () => reset();
  $('route').onchange = () => reset();
  for (const menu of document.querySelectorAll('select')) {
    menu.addEventListener('change',()=>menu.blur());
  }
  $('weather').onchange = () => reset(false,true);
  $('camera').onchange = () => {dirty = true;state();};
  $('rate').onchange = silence;
  $('manual').onclick = () => {stopReplay();manual = !manual;release();state();};
  $('data').onclick = () => {$('debug').hidden = !$('debug').hidden;pressed('data',!$('debug').hidden);};
  $('sound').onclick = async () => {
    try {
      if (!audio) audio = new AudioContext();
      await audio.resume();
      sound = !sound;
      pressed('sound',sound);
      if (!sound) silence();
      $('waves').setAttribute('d',sound ? 'M16 8q4 4 0 8M19 5q7 7 0 14' : 'm16 9 6 6m0-6-6 6');
    } catch { text('issue','Audio unavailable in this browser.'); }
  };
  if (!document.fullscreenEnabled) $('full').hidden = true;
  $('full').onclick = async () => {
    try { if(document.fullscreenElement) await document.exitFullscreen(); else await document.documentElement.requestFullscreen(); }
    catch {text('issue','Fullscreen unavailable in this window.');}
  };
  document.addEventListener('keydown',e => {
    if(!$('replay').hidden && e.key==='Escape'){$('live').click();return}
    if (!$('replay').hidden)return;
    if (e.target.tagName==='INPUT' || loading || e.metaKey || e.ctrlKey || e.altKey || e.target.tagName === 'SELECT') return;
    if (e.key.startsWith('Arrow')) {
      e.preventDefault();
      keys.add(e.key);
      if (!manual && !finished) { manual = true; state(); }
      return;
    }
    if (e.repeat) return;
    if (e.code === 'Space' && e.target.tagName === 'BUTTON' && e.target.matches(':focus-visible')) return;
    const action = {Space:'go',KeyN:'networkToggle',KeyT:'data',KeyS:'sound',KeyR:'reset',KeyM:'manual'}[e.code];
    if (action) { e.preventDefault(); $(action).click(); }
    else if (e.code === 'KeyC') { $('camera').selectedIndex = ($('camera').selectedIndex+1)%4; $('camera').onchange(); }
    else if (e.code === 'KeyW') { $('weather').selectedIndex = ($('weather').selectedIndex+1)%8; reset(false,true); }
  });
  document.addEventListener('keyup',e=>keys.delete(e.key));
  document.addEventListener('visibilitychange',()=>{if(document.hidden){paused=true;release();state();}});
  window.addEventListener('blur',release);
  for (const b of document.querySelectorAll('[data-key]')) {
    b.onpointerdown = e => {
      e.preventDefault();
      b.setPointerCapture(e.pointerId);
      touches.add(b.dataset.key);
      b.classList.add('down');
    };
    b.onlostpointercapture = b.onpointerup = b.onpointercancel = () => {
      touches.delete(b.dataset.key);
      b.classList.remove('down');
    };
  }
  screen.onpointerdown = e => {
    if ($('camera').selectedIndex !== 0) return;
    document.activeElement.blur();
    screen.setPointerCapture(e.pointerId);
    down = [e.clientX,angle];
  };
  screen.onpointermove = e => { if(down) { angle=down[1]+(e.clientX-down[0])*5/screen.clientWidth;dirty=true; } };
  screen.onpointerup = screen.onpointercancel = screen.onlostpointercapture = () => {down=null;};
  screen.onwheel = e => {
    if($('camera').selectedIndex !== 0 || e.ctrlKey) return;
    e.preventDefault();
    distance=Math.max(5,Math.min(18,distance+e.deltaY*.009));
    dirty=true;
  };
  if(document.body.hasAttribute('data-city')) $('route').selectedIndex=6;
  reset(true);
  requestAnimationFrame(loop);
})().catch(error=>{document.getElementById('busy').textContent=error.message;});
