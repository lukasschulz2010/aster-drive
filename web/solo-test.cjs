// Compare applied vs predicted steering and acceleration during displaced starts.
// Also verify that opening both model inspectors leaves the trajectory unchanged.
const fs=require('node:fs'),assert=require('node:assert/strict')
const load=require('../build-dev/web/drive.js')
const assets='unity/Aster/Assets/Resources/'
;(async()=>{
 const s=await load()
 const read=(ptr,n)=>Array.from(s.HEAPF32.slice(ptr/4,ptr/4+n))
 s.HEAPU8.set(fs.readFileSync(assets+'Camera.bytes'),s._model_buffer())
 assert(s._model_ready(174972))
 s.HEAPU8.set(fs.readFileSync(assets+'Policy.bytes'),s._route_weights())
 function start(mode){
   assert(s._start_drive(6,1011,0));assert(s._policy(mode));assert(s._set_driver(1))
 }
 function tick(){
   s._tick(0,0,0)
   const a=read(s._pilot_stats(),30)
   assert.equal(a[14],a[16]);assert.equal(a[15],a[17])
   assert.equal(a[1]+a[2]+a[18],0);assert.equal(a[11],a[12])
   assert(a.every(Number.isFinite))
   return a
 }
 for(const drift of [-1,1]){
   const paths=[]
   for(const inspect of [false,true]){
     start(2)
     const frames=[]
     for(let j=0;j<280;j++){
       if(j===50)assert(s._drill(drift))
       if(inspect && j%10===0) {
         s._inspect_net(0,0,0)
         const obs=read(s._policy_view(),134)
         assert(obs.every(Number.isFinite));assert(obs.slice(14).some(x=>x>0))
       }
       const state=tick()
       frames.push([...state,...read(s._stats(),17)])
       assert.equal(frames.at(-1)[43],0)
     }
     assert(Math.abs(frames.at(-1)[9])<.35)
     console.log('Drift',drift,'inspector',inspect,'final lateral offset',frames.at(-1)[9],'m')
     paths.push(frames)
   }
   assert.deepEqual(paths[0],paths[1])
 }
 start(3)
 for(let i=0;i<60;i++)tick()
 start(2);assert(s._drill(6));s._tick(0,0,0)
 const stopped=read(s._stats(),17)
 assert.equal(stopped[13],2)
 assert(s._climate(1));s._tick(0,0,0)
 assert.equal(read(s._stats(),17)[13],2)
 assert.equal(read(s._stats(),17)[0],stopped[0])
 console.log('PASS direct commands, no intervention, two drift recoveries, observer neutrality and terminal failure')
})().catch(e=>{console.error(e);process.exitCode=1})
