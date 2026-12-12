const fs=require('node:fs'),assert=require('node:assert/strict')
const load=require('../build-dev/web/drive.js')
const resources='unity/Aster/Assets/Resources/'
const checkpoint=fs.readFileSync(resources+'Camera.bytes'),weights=fs.readFileSync(resources+'Policy.bytes')
;(async()=>{
 const s=await load()
 s.HEAPU8.set(checkpoint,s._model_buffer());assert(s._model_ready(174972))
 s.HEAPU8.set(weights,s._route_weights())
 const read=(p,n)=>s.HEAPF32.slice(p/4,p/4+n)
 for(const seed of process.argv.slice(2).map(Number)){
  for(const mode of (process.env.MODES||'1,2').split(',').map(Number)){
   const weather=Number(process.env.WEATHER||0),risk=Number(process.env.RISK||0)
   const goals=process.env.GOALS?.trim()?process.env.GOALS.split(',').map(Number):undefined
   assert(s._start_drive(6,seed,weather));assert(s._policy(mode));assert(s._set_driver(1))
   if(goals){s.HEAPF32.set(goals,s._nav_buffer()/4);assert(s._navigate(goals.length))}
   s._risk_level(risk)
   if(process.env.DRILL)assert(s._drill(Number(process.env.DRILL)))
   const ticks=Array(13).fill(0),events=ticks.slice()
   let total=0,d=0,prev=0,reason=0,b,t
   for(let i=0;i<11000;i++){
    s._tick(0,0,0);b=read(s._pilot_stats(),30);t=read(s._stats(),17)
    assert(b.every(Number.isFinite));assert(t.every(Number.isFinite))
    const k=b[0];ticks[k]++;if(k===0)d+=b[6]-prev;if(!reason&&k)events[k]++
    prev=b[6];reason=k;total++
    if(t[13])break
   }
   if(mode>=2)assert(!b[1] && b[11]===b[12] && !b[18] && !b[25] && !b[26])
   if(process.env.REQUIRE_ARRIVAL)assert(t[13]===1 && b[20]===(goals?.length||6) && !b[3] && !b[4] && !b[5] && !b[19])
   console.log(JSON.stringify({seed,mode,weather,risk,goals,drill:Number(process.env.DRILL||0),faults:b[8],finish:t[13],time:t[0],stops:b[20],km:b[6]/1000,assists:b[1],share:b[11]/b[12],distanceShare:d/b[6],tow:b[3],crash:b[4],exit:b[5],red:b[19],ticks,events}))
  }
 }
})().catch(e=>{console.error(e);process.exitCode=1})
