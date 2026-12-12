const create=require('../build-dev/web/drive.js')
const fs=require('node:fs'),assert=require('node:assert/strict'),crypto=require('node:crypto')
async function test(){
 const wasm=await create()
 const tick=(n,manual=0,steer=0,pedal=0)=>{for(let k=0;k<n;k++)wasm._tick(manual,steer,pedal)}
 const read=()=>{let p=wasm._stats()/4;return Array.from(wasm.HEAPF32.slice(p,p+17))}
 const pixels=(view,width=640)=>{
   const p=wasm._picture(width,view,.32,8)
   assert(p>0)
   const frame=Buffer.from(wasm.HEAPU8.slice(p,p+width*width*9/4))
   const unique=new Set()
   for(let i=0;i<frame.length;i+=404){unique.add(frame.readUInt32LE(i));assert.equal(frame[i+3],255)}
   assert(unique.size>75)
   return frame
 }
 const digest=frame=>crypto.createHash('sha256').update(frame).digest('hex')
 assert.equal(wasm._start_drive(0,1047,0),0)
 assert.equal(wasm._start_drive(0,1054,0),1)
 tick(260)
 const first=read(),firstFrame=pixels(0,960)
 if(process.env.FRAME_OUT) fs.writeFileSync(process.env.FRAME_OUT,firstFrame,{flag:'wx'})
 console.log('At 13 seconds',first.slice(0,9))
 assert(first[0]>12.99 && first[0]<13.01 && first[1]>70 && first[3]>10)
 const views=new Set([0,1,2,3].map(v=>digest(pixels(v))))
 assert.equal(views.size,4)
 assert.deepEqual(first,read())
 const audio=wasm._audio_tick()/4
 const wave=wasm.HEAPF32.slice(audio,audio+2400)
 assert(wave.every(Number.isFinite)&&wave.some(n=>Math.abs(n)>.01))
 const start=performance.now()
 for(let i=0;i<30;i++){tick(1);wasm._picture(640,0,.32,8)}
 console.log('Mean render + step at 640x360',((performance.now()-start)/30).toFixed(2),'ms')
 assert.equal(wasm._start_drive(0,1054,0),1)
 tick(260)
 assert.deepEqual(first,read())
 assert.equal(digest(firstFrame),digest(pixels(0,960)))
 tick(6,1,.55,-1)
 const braked=read()
 assert(braked[3]<first[3]&&braked[8]>0)
 for(let w=0;w<8;w++){
   assert.equal(wasm._climate(w),1)
   assert.equal(read()[0],braked[0])
   pixels(0,480)
 }
 for(let r=0;r<6;r++){
   assert.equal(wasm._start_drive(r,1054,0),1)
   tick(100)
   assert(read().every(Number.isFinite))
   assert(read()[1]>20)
   pixels(0,480)
 }
 console.log('PASS. Six routes, eight weather states, four views, audio, manual braking and steering, deterministic restart.')
}
test().catch(e=>{console.error(e);process.exitCode=1})
