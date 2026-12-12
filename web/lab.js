// Runs in the controls closure. Map coordinates are metres, north up.
const city=()=>$('route').selectedIndex===6;
const f32=(ptr,n)=>sim.HEAPF32.slice(ptr/4,ptr/4+n);
const locations={3:'South gate',7:'Station',8:'Market',9:'Shipyard',10:'Docks',12:'West circle',13:'West end',14:'Central',15:'Theatre',16:'Quay',19:'Park',20:'Finance',21:'Museum',22:'East end',23:'East gate',25:'Gardens',26:'North end',27:'Campus',28:'Library',32:'North gate'};
const coord=[0,180,260,340,420,600], point=id=>[coord[id%6],600-coord[Math.floor(id/6)]];
const labelOf=id=>locations[id]||'Ring '+(id+1);
for(let i=1010;i<1020;i++){
  const opt=document.createElement('option');opt.textContent='Seed '+i;opt.value=i;$('citySeed').append(opt);
}
$('citySeed').value='1011';
$('citySeed').onchange=()=>{if(city())reset()};
$('policyMode').value=document.body.hasAttribute('data-neural')?'2':'0';
$('policyMode').onchange=()=>{neural=true;paused=false;reset()};
const modelData=Uint8Array.from(atob('/*ROUTE_MODEL*/'),ch=>ch.charCodeAt(0));
const defaultStops=[14,20,23,32,26,22];
const reasons=['','Incident cooldown','Off centre or misaligned','Pedestrian ahead','Signal ahead','Closing on traffic','Braking needed','Predicted lane departure','Destination stop','Slow to move','Hold at stop','Stopped · take over or restart','Highway pass'];
let parking=false,neural=document.body.hasAttribute('data-city'),heldBy=0,lastMap=-5,draft=null,routeIds=[],passed=0,pins=[],selectedTrip=null;
let collisionFrames=null,collisionTitle='',replaySelection=[];
let replayFrames=[],incident=[],lastCapture=-1,lastCount=0,incidentTitle='',replayTimer=0,wasPlaying=false;
const map=$('cityMap'),panel=$('planner');
function shape(parent,tag,attrs,content) {
  const e=document.createElementNS('http://www.w3.org/2000/svg',tag);
  for(const [k,x] of Object.entries(attrs)) e.setAttribute(k,x);
  if(content!=null) e.textContent=content;
  parent.append(e);return e;
}
shape(map,'rect',{x:0,y:0,width:600,height:600,rx:62,fill:'#182126',stroke:'#52606b','stroke-width':18});
shape(map,'rect',{x:0,y:0,width:600,height:600,rx:62,fill:'none',stroke:'#242e37','stroke-width':10});
shape(map,'rect',{x:187,y:186,width:66,height:68,rx:5,fill:'#305644'});
for(const n of coord.slice(1,5)) for(let k=0;k<2;k++)
  shape(map,'path',{d:k?'M180 '+n+'H420':'M'+n+' 180V420',stroke:'#596572','stroke-width':11});
shape(map,'path',{d:'M260 0V180M340 600V420M0 340H180M420 260H600',stroke:'#596572','stroke-width':11});
for(const [x,y,t] of [[388,75,'NORTH LOOP'],[222,525,'SOUTH LOOP'],[102,215,'Park'],[494,165,'Campus'],[300,128,'Gardens'],[489,389,'Docks'],[149,470,'Station']])
  shape(map,'text',{x,y},t);
shape(map,'circle',{cx:0,cy:340,r:17,stroke:'#73818a','stroke-width':9,fill:'#182126'});
const path=shape(map,'polyline',{fill:'none',stroke:'#89d9f0','stroke-linecap':'round','stroke-linejoin':'round','stroke-width':9});
const dots=shape(map,'path',{stroke:'#e5e7ee','stroke-width':7,'stroke-linecap':'round'});
const walkers=shape(map,'path',{stroke:'#9ad9a5','stroke-width':4,'stroke-linecap':'round'});
const pointer=shape(map,'path',{d:'M21 0 -13 -13 -7 0 -13 13Z',fill:'#ff8952',stroke:'#331f1c','stroke-width':3});
for(let id=0;id<36;id++) {
  const [x,y]=point(id);
  if((x===0||x===600)&&(y===0||y===600)) continue;
  const g=shape(map,'g',{transform:'translate('+x+' '+y+')',class:'stop',role:'button',tabindex:0,'aria-label':'Add '+labelOf(id)});
  shape(g,'title',{},labelOf(id));shape(g,'circle',{r:32,fill:'transparent'});
  const pin=shape(g,'circle',{r:9,fill:'#142028',class:'pin',stroke:'#97a5b3','stroke-width':3});
  const num=shape(g,'text',{y:9});
  pins.push({id,pin,num});
  g.onclick=()=>addPoint(id);
  g.onkeydown=ev=>{if(ev.key==='Enter'||ev.key===' '){ev.preventDefault();ev.stopPropagation();addPoint(id)}};
  const o=document.createElement('option');o.value=id;o.textContent=labelOf(id);$('location').append(o);
}
map.append(pointer);
$('location').value='27';
function editStops() {
  const list=draft||routeIds;
  $('stopList').replaceChildren();
  for(const {id,pin,num} of pins){
    const j=list.indexOf(id);
    pin.setAttribute('r',j===-1?9:21);
    pin.setAttribute('fill',j===-1?'#142028':draft?'#ffb18b':j<passed?'#73919b':'#89d9f0');
    num.textContent=j===-1?'':String(j+1);
  }
  list.forEach((id,i)=>{
    const btn=document.createElement('button');
    btn.textContent=(i+1)+' '+labelOf(id)+' ×';
    btn.setAttribute('aria-label','Remove '+labelOf(id));
    if(!draft && i<passed) btn.className='visited';
    btn.onclick=()=>{draft=list.slice();draft.splice(i,1);editStops()};
    $('stopList').append(btn);
  });
  text('instructions',draft?'Editing stops. The blue line shows the active route until you choose Drive route.':'Choose junctions or add a district. The first choice starts a new route.');
  $('applyRoute').disabled=!draft?.length;
  $('undoStop').disabled=!draft?.length;
}
function addPoint(id) {
  const list=draft||[];
  if(list.length>=12 || list.at(-1)===id) {text('navMessage','Choose another junction or remove a stop. Limit 12.');return}
  draft=[...list,id];editStops();text('navMessage','');
}
$('addStop').onclick=()=>addPoint(+$('location').value);
$('undoStop').onclick=()=>{if(draft?.length){draft.pop();editStops()}};
$('clearStops').onclick=()=>{draft=[];editStops();text('navMessage','')};
$('defaultTrip').onclick=()=>{draft=[...defaultStops];editStops()};
function submit(ids) {
  sim.HEAPF32.set(ids,sim._nav_buffer()/4);
  if(!sim._navigate(ids.length)) return false;
  selectedTrip=[...ids]; draft=null;finished=0;lastMap=-5;dirty=true;observer.reset();
  readMap(0,true);editStops();
  return true;
}
$('applyRoute').onclick=()=>{
  if(!draft?.length) return;
  stopReplay();
  if(!submit(draft)){text('navMessage','Route unavailable. Choose another junction.');return}
  text('navMessage','Route set. Restart repeats these stops.');
  manual=false;release();paused=false;state();
};
function showPanel(which) {
  const useMap=which==='map',net=which==='net';
  panel.hidden=!useMap;
  $('mapToggle').setAttribute('aria-expanded',String(useMap));
  observer.expand(net);
  $('app').classList.toggle('observing',net||useMap);
  $('app').classList.toggle('planning',useMap);
  if(useMap){readMap(0,true);editStops()}
  if(net){const p=sim._stats();if(p) observer.update(sim.HEAPF32[p/4],true)}
}
$('networkToggle').onclick=()=>showPanel($('network').hidden?'net':city()?'map':'');
$('hideMap').onclick=()=>showPanel('');
$('mapToggle').onclick=()=>{
  if(parking){reset();return}
  if(!city()) {$('route').selectedIndex=6;reset();return}
  showPanel(panel.hidden?'map':'');
};
function readMap(t,force=false) {
  if(parking || !city() || (!force && (panel.hidden || t-lastMap<.24))) return;
  const ptr=sim._navigation();if(!ptr)return;
  const [x,y,yaw,k,n,l,m,w]=f32(ptr,8), a=f32(ptr,8+n+l*2+m*2+w*4);
  lastMap=t;
  if(force || k!==passed){routeIds=Array.from(a.slice(8,8+n));passed=k;editStops()}
  let j=8+n;
  function pair(){return (a[j++]+180).toFixed(1)+','+(420-a[j++]).toFixed(1)}
  path.setAttribute('points',Array.from({length:l},pair).join(' '));
  dots.setAttribute('d',Array.from({length:m},()=> 'M'+pair()+'h.1').join(''));
  walkers.setAttribute('d',Array.from({length:w},()=> 'M'+pair()+'L'+pair()).join(''));
  pointer.setAttribute('transform','translate('+(x+180)+' '+(420-y)+') rotate('+(-yaw*180/Math.PI)+')');
  text('next',k<n?(k+1)+' / '+n+' · '+labelOf(routeIds[k]):'Arrived');
}
function setDriver(on) {
  stopReplay();
  if(!sim._set_driver(+on)) {text('issue','Checkpoint unavailable.');return}
  neural=on;manual=false;heldBy=0;release();state();dirty=true;
}
$('neural').onclick=()=>setDriver(true);
$('expert').onclick=()=>setDriver(false);
$('difficulty').onchange=()=>sim._risk_level($('difficulty').selectedIndex);
$('trigger').onclick=()=>{
  stopReplay();
  if(parking){text('issue','Restart to leave the parking lot.');return}
  const k=+$('scenario').value;
  if(finished) {text('issue','Restart or choose another destination.');return}
  if(k===5 && !city()){text('issue','Select City for the parking lot.');return}
  if(k===6 && Math.abs(f32(sim._stats(),4)[3])>1){text('issue','Stop first, or pause and restart to set up this drill.');return}
  if(!sim._drill(k)) {text('issue',(k===4||k===7)?'Choose Highway in dry conditions. Wait for a clear passing lane away from ramps or roadworks.':'No clear space ahead. Try again after the junction.');return}
  if(k===7 || k===6) {manual=false;release()}
  if(k===6)setDriver(true);
  if(k===5){
    parking=true;$('policyLabel').hidden=$('policyNote').hidden=true;manual=false;release();$('camera').selectedIndex=0;
    showPanel('');$('parkingHelp').hidden=false;replayFrames=[];incident=[];lastCapture=-1;
    $('lastEvent').hidden=true;$('lastCrash').hidden=true;
  }
  text('issue','');dirty=true;observer.reset();paused=false;state();
};
function initLab() {
  parking=false;lastImpacts=0;$('parkingHelp').hidden=true;
  observer.load(city());
  $('policyLabel').hidden=$('policyNote').hidden=!city();
  if(city()){
    const mode=+$('policyMode').value;
    sim.HEAPU8.set(modelData,sim._route_weights());
    if(!sim._policy(mode))throw Error('City network unavailable.');
    text('policyNote',(mode===1||mode===2?'Route net uses simulated road geometry and traffic. ':'Camera CNN uses two images, speed and turn intent. ')+
        (mode>=2?'Solo runs stop on failure. No expert takeover.':'The expert steps in during risky maneuvers.')+' Switching models restarts the drive.');
  }
  if(!sim._set_driver(+neural)) throw Error('Driver could not start.');
  sim._risk_level($('difficulty').selectedIndex);
  heldBy=0;lastMap=-5;draft=null;passed=0;
  replayFrames=[];incident=[];lastCapture=-1;lastCount=0;
  stopReplay();$('lastEvent').hidden=true;collisionFrames=null;$('lastCrash').hidden=true;
  text('issue','');text('navMessage','');text('driveSeed',city()?+$('citySeed').value:1054);
  if(city() && selectedTrip) submit(selectedTrip);
  showPanel(city()?'map':'net');
}
function recordFrame(t,count,why) {
  if(count>lastCount && replayFrames.length) {
    incident=replayFrames.slice(-21);incidentTitle=why+' · '+t.toFixed(1)+' s';
    $('lastEvent').hidden=false;
    if(why==='Collision'){
      collisionFrames=incident;collisionTitle=incidentTitle;$('lastCrash').hidden=false;
    }
  }
  if(t-lastCapture<.19 && count===lastCount)return;
  lastCapture=t;lastCount=count;
  const rgba=new Uint8ClampedArray(320*180*4);
  const buf=new Uint32Array(rgba.buffer), src=new Uint32Array(sim.HEAPU8.buffer,framePtr,screen.width*screen.height);
  const scale=screen.width/320;
  for(let j=0;j<180;j++)for(let i=0;i<320;i++)buf[j*320+i]=src[Math.floor(j*scale)*screen.width+Math.floor(i*scale)];
  replayFrames.push(rgba);if(replayFrames.length>26)replayFrames.shift();
  if(incident.length && incident.at(-1)===replayFrames.at(-2))incident.push(rgba);
  if(incident.length>27) incident.length=27;
}
function stopReplay() {
  clearInterval(replayTimer);replayTimer=0;$('replay').hidden=true;
}
function drawReplay() {
  const frame=replaySelection[+$('scrub').value];if(frame)$('review').getContext('2d').putImageData(new ImageData(frame,320,180),0,0);
}
$('lastEvent').onclick=()=>playReview(incident,incidentTitle);
$('lastCrash').onclick=()=>playReview(collisionFrames,collisionTitle);
function playReview(frames,title){
  if(!frames?.length)return;
  replaySelection=frames;
  stopReplay();wasPlaying=!paused;paused=true;state();
  $('replay').hidden=false;text('replayTitle',title);$('scrub').max=frames.length-1;
  $('scrub').value=0;drawReplay();
  if(!matchMedia('(prefers-reduced-motion: reduce)').matches) replayTimer=setInterval(()=>{
    if(+$('scrub').value>=frames.length-1){clearInterval(replayTimer);return}
    $('scrub').value=+$('scrub').value+1;drawReplay();
  },200);
};
$('scrub').oninput=()=>{clearInterval(replayTimer);drawReplay()};
$('live').onclick=()=>{stopReplay();paused=!wasPlaying||!!finished;state()};
function labSync(d) {
  const a=f32(sim._pilot_stats(),30);
  text('applied',a[16].toFixed(1)+'° · '+a[17].toFixed(1)+' m/s²');
  text('incidentBreakdown',a[18]+' manual takeovers · '+a[19]+' red lights · '+(a[6]>=25?(a[1]*1000/a[6]).toFixed(1)+' assists / km':'measuring distance'));
  heldBy=manual||!neural?0:a[0];
  if(parking){
    const status=d[13]===1?'Parked':d[13]?'Outside bay':manual?'Manual reverse':'Parking controller';
    if(!paused)text('mode',status);
    text('pilotStatus',status);text('explain',Math.abs(d[15]).toFixed(2)+' m from centre · '+Math.abs(14-d[1]).toFixed(2)+' m to target');
    text('applied','Reverse exercise');text('segment','Practice lot');return;
  }
  if(!paused&&!finished)text('mode',heldBy===11?'Hold brake':manual?'Manual':heldBy?'Expert assist':neural?'Neural':'Rules driver');
  $('lamp').style.background=paused||heldBy?'#ffb669':manual?'#9accff':'#89e4aa';
  const why=a[28]&&!manual?['','Changing lanes','Passing','Merging back'][a[28]]:reasons[heldBy];
  const solo=city()&&+$('policyMode').value>=2;
  const incident=d[13]===2&&city();
  text('pilotStatus',incident?'Trial stopped':d[13]===1&&city()?'Arrived':manual?'Manual control':heldBy?'Expert assist':neural?(solo?'Neural · solo':'Neural driving'):'Expert driving');
  $('pilotStatus').dataset.help=String(!!heldBy);
  const cause=incident?(a[4]?'Collision':a[19]?'Red light':a[5]?'Lane exit':'Outside driving limits'):why;
  text('explain',(cause?cause+' · ':'')+Math.abs(a[9]).toFixed(2)+' m off centre · '+a[8]+' traffic drills'+(a[29]?' · '+a[29]+' passes':''));
  for(const [key,x] of Object.entries({assists:a[1],returns:a[2],tows:a[3],impacts:a[4],exits:a[5],share:a[12]?Math.round(a[11]*100/a[12])+'%':'N/A'}))text(key,x);
  if(city()) {
    readMap(d[0]);
    text('direction',incident?'Stopped':d[13]?'Destination':(a[22]?'Ring road':'City')+' · '+['Turn left','Straight','Turn right'][a[21]]);
    text('segment',incident?'Incomplete':d[13]?'Arrived':a[22]?'Ring road':'City route');
  }
  const impact=a[4]>lastImpacts;
  recordFrame(d[0],a[1]+d[12]+a[3]+a[4],impact?'Collision':why||'Driving incident');lastImpacts=a[4];
}
let framePtr=0,lastImpacts=0,job=null,trained=null;
$('cancelTrain').onclick=()=>{if(job)job.aborted=true};
$('train').onclick=async()=>{
  if(job)return;
  job={aborted:false};paused=true;state();$('train').hidden=true;$('cancelTrain').hidden=false;
  $('exports').hidden=true;$('scores').replaceChildren();
  try {
    const goals=city()?routeIds.slice():[...defaultStops];
    const weather=$('weather').selectedIndex;
    trained=await trainCity(createAster,observer.cityWeights(),msg=>text('trainState',msg),job,goals,weather,$('duration').selectedIndex===1);
    const r=trained.record,b=r.baseline,c=r.candidate;
    text('trainState',r.labels+' labels · '+r.difficult+' difficult frames · live model unchanged');
    const table=document.createElement('table');
    for(const [key,k,digits] of [['Metric'],['Arrivals / 2','arrivals'],['Distance (m)','metres',1],['Takeovers','assists'],['Takeovers / km','perKm',2],['Crashes','collisions'],['Lane exits','departures'],['Tows','tows'],['Red lights','redLights'],['Neural share (%)','neuralShare',1],['Command change (m/s³)','controlChange',2]]) {
      const tr=table.insertRow();
      for(const cell of [key,...(!k?['Original','Candidate']:[b,c].map(o=>o[k]==null?'N/A':(o[k]*(k==='neuralShare'?100:1)).toFixed(digits||0)))]) {
        const td=document.createElement(k?'td':'th');td.textContent=cell;tr.append(td);
      }
    }
    $('scores').append(table);$('exports').hidden=false;
  } catch(err){text('trainState',err.message)}
  finally{job=null;$('train').hidden=false;$('cancelTrain').hidden=true}
};
function save(name,parts) {
  const url=URL.createObjectURL(new Blob(parts)),a=document.createElement('a');a.href=url;a.download=name;a.click();
  setTimeout(()=>URL.revokeObjectURL(url),3000);
}
$('saveLog').onclick=()=>save('city-evaluation.json',[JSON.stringify(trained.record,null,2)]);
$('saveNet').onclick=()=>{
  const h=new Uint8Array(16);h.set(new TextEncoder().encode('FSDNET1'));new DataView(h.buffer).setUint32(8,174972,true);
  save('city-candidate.bin',[h,trained.candidate]);
};
