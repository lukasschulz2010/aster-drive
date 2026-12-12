// Local DAgger demonstration. A separate engine owns its optimiser and scratch weights.
// Every update uses the expert label on an observation visited by the supervised policy.
async function trainCity(create,weights,report,signal,waypoints,weather=0,long=false) {
  const s=await create();
  const pause=async()=> {
    if(signal.aborted) throw Error('Training stopped. Live weights unchanged.');
    await new Promise(r=>setTimeout(r,0));
  };
  const metrics=()=>{const p=s._pilot_stats()/4;return Array.from(s.HEAPF32.slice(p,p+27))};
  const install=bytes=>{
    s.HEAPU8.set(bytes,s._model_buffer());
    if(!s._model_ready(bytes.length/4)) throw Error('Invalid city model.');
  };
  const started=Date.now();
  const duration=long?7200:320, seeds=[41,67,93], checks=[1011,1012];
  s._clear_samples();
  install(weights);
  async function drive(seed,collect,label) {
    if(!(collect?s._collect_city(seed,weather):s._start_drive(6,seed,weather))) throw Error('Invalid simulation seed.');
    if(waypoints?.length) {
      s.HEAPF32.set(waypoints,s._nav_buffer()/4);
      if(!s._navigate(waypoints.length)) throw Error('No route to these waypoints.');
    }
    if(!s._set_driver(1)) throw Error('Driver unavailable.');
    const drills=[];
    if(long)s._risk_level(1);
    for(let i=0;i<duration;i++) {
      if(i===48 || i===196) {
        const type=i===48?(seed%2?1:-1):(seed%2?2:3);
        drills.push({time:i*.05,type,placed:!!s._drill(type)});
      }
      s._tick(0,0,0);
      if(s.HEAPF32[s._stats()/4+13])break;
      if(i%5===0) {
        report(label+' · seed '+seed+' · '+Math.floor(i/20)+' / '+(duration/20)+' s');
        await pause();
      }
    }
    const a=metrics();
    return {seed,drills,arrived:!!s.HEAPF32[s._stats()/4+13],trafficDrills:a[8],metres:a[6],assists:a[1],resumed:a[2],tows:a[3],collisions:a[4],departures:a[5],redLights:a[19],
      controlChange:a[7],neuralTicks:a[11],ticks:a[12]};
  }
  function aggregate(runs) {
    const sum=k=>runs.reduce((x,r)=>x+r[k],0);
    return {arrivals:sum('arrived'),metres:sum('metres'),assists:sum('assists'),perKm:sum('metres')>0?sum('assists')*1000/sum('metres'):null,
      collisions:sum('collisions'),departures:sum('departures'),tows:sum('tows'),redLights:sum('redLights'),
      neuralShare:sum('neuralTicks')/sum('ticks'),controlChange:sum('controlChange')/runs.length,runs};
  }
  const train=[],loss=[];
  for(let j=0;j<seeds.length;j++) {
    train.push(await drive(seeds[j],true,'Collect '+(j+1)+' / '+seeds.length));
    const n=metrics()[23];
    if(!n) throw Error('No expert examples.');
    let error=0;
    for(let i=0;i<n;i+=8) {
      const size=Math.min(n-i,8),x=s._fit_batch(i,size);
      if(!Number.isFinite(x) || x<0) throw Error('Training failed.');
      error+=x*size;
      report('Update '+(j+1)+' / 3 · '+(i+size)+' / '+n+' labels');
      await pause();
    }
    loss.push(error/n);
  }
  const a=metrics(), p=s._model_buffer(), candidate=s.HEAPU8.slice(p,p+weights.length);
  const before=[],after=[];
  for(const [bytes,runs,name] of [[weights,before,'Baseline'],[candidate,after,'Candidate']]) {
    install(bytes);
    for(const seed of checks) runs.push(await drive(seed,false,name));
  }
  return {candidate,record:{training:train,weather,waypoints,secondsPerDrive:duration*.05,labels:a[23],difficult:a[24],
    loss,baseline:aggregate(before),candidate:aggregate(after),elapsed:(Date.now()-started)/1000}};
}
if(typeof module!=='undefined' && module.exports) module.exports=trainCity;
