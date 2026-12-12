const create=require('../build-dev/web/drive.js'),fs=require('fs'),assert=require('node:assert/strict')
const html=fs.readFileSync('build-dev/web/Aster-City.html','utf8')
const city=Buffer.from(html.match(/const cityPacked=atob\('([^']+)/)[1],'base64')
const road=Buffer.from(html.match(/const packed=atob\('([^']+)/)[1],'base64')
async function tests(){
  const s=await create(), f=(p,n)=>Array.from(s.HEAPF32.slice(p/4,p/4+n)),stats=()=>f(s._pilot_stats(),27)
  const drive=(n,manual=0,x=0,y=0)=>{for(let i=0;i<n;i++)s._tick(manual,x,y)}
  function start(route,seed,climate=0){
    s.HEAPU8.set(route===6?city:road,s._model_buffer());assert(s._model_ready(174972))
    assert(s._start_drive(route,seed,climate));assert(s._set_driver(1))
  }
  assert.equal(s._set_driver(1),0)
  assert.equal(s._start_drive(6,1048,0),0)
  start(6,1011)
  assert.equal(s._collect_city(1011,0),0)
  assert.equal(s._fit_batch(0,1),-1)
  const route=ids=>{s.HEAPF32.set(ids,s._nav_buffer()/4);return s._navigate(ids.length)}
  assert.equal(route([36]),0);assert.equal(route([-1]),0);assert.equal(route([]),0);
  for(let i=0;i<36;i++)assert.equal(route([i]),1)
  assert(route([14,20,23,32,26,22]));assert(f(s._stats(),17)[2]>1400)
  drive(40);assert(stats()[11]>0)
  assert(route([20,26]));assert.equal(f(s._navigation(),8)[4],2)
  const a=stats();drive(3,1,0,-1);assert.equal(stats()[11],a[11]);assert.equal(stats()[18],1)
  for(const type of [1,-1,2,3,4]){
    let course=type===4?2:6;
    start(course,course===6?1011:1054);s._set_driver(0)
    drive(course===6?63:150)
    assert(s._drill(type),'drill '+type)
    const startAt=stats();s._set_driver(1)
    drive(1);const first=stats()
    let max=Math.abs(first[9]),brake=0,wasHeld=false,handback=false,final
    for(let i=0;i<240;i++){
      drive(1);final=stats();max=Math.max(max,Math.abs(final[9]));brake=Math.min(brake,final[17]);
      if(final[0])wasHeld=true;
      if(wasHeld && final[0]===0)handback=true;
      if(i%50===0){assert(s._inspect_net(0,0,0));for(let k=0;k<2;k++)assert(Math.max(...f(s._heatmap(k),4096))>.5);assert(f(s._sensitivity(),2).every(Number.isFinite))}
    }
    console.log(JSON.stringify({type,first:first[0],max,brake,wasHeld,handback,returns:final[2],tows:final[3],crashes:final[4],exits:final[5],finalLat:final[9]}))
    if(Math.abs(type)===1){
      assert(Math.abs(startAt[9])>1 && first[0]===2);assert(final[3]===0 && final[4]===0);assert(handback && Math.abs(final[9])<.8)
    }
    else {assert.equal(final[8],1);assert(brake<-.1)}
    assert.equal(final[23],0)
  }
  for(let seed of [1011,1012,1013,1014]) {
    start(6,seed);s._risk_level(2)
    drive(700);const a=stats();assert(a[8]>0)
    console.log('Stress',seed,'drills',a[8],'assists',a[1],'crashes',a[4],'tows',a[3],'exits',a[5])
  }
  if(process.env.CITY_LONG){
    for(const seed of [1010,1011,1012,1013]) {
      start(6,seed)
      let highway=false,steps=0
      for(;steps<11000 && !f(s._stats(),17)[13];steps++) {
        drive(1);if(stats()[22])highway=true
      }
      const a=stats()
      console.log('Route result',JSON.stringify({seed,seconds:steps/20,metres:a[6],stops:a[20],assists:a[1],handbacks:a[2],share:a[11]/a[12],tows:a[3],crashes:a[4],exits:a[5],red:a[19]}))
      assert(highway && a[20]===6 && a[11]>0)
    }
  }
  console.log('PASS. City planning, controls, saliency, drills and seed boundaries.')
}
tests().catch(e=>{console.error(e);process.exitCode=1})
