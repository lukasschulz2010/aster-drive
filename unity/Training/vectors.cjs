const fs=require('fs')
const base='unity/Aster/Assets/Resources/'
require('../../build-dev/web/drive.js')().then(s=>{
  s.HEAPU8.set(fs.readFileSync(base+'Camera.bytes'),s._model_buffer())
  if(!s._model_ready(174972))throw Error('weights')
  s.HEAPU8.set(fs.readFileSync(base+'Policy.bytes'),s._route_weights())
  s._start_drive(6,1011,0)
  s._policy(1);s._set_driver(1)
  const bytes=[]
  for(let i=0;i<1750;i++){
    if(i===55)s._drill(1)
    if(i%125===0){
      let p=s._inspect_net(0,0,0)/4
      const ref=Array.from(s.HEAPF32.slice(p,p+8))
      let turn=s.HEAPF32[s._pilot_stats()/4+21]
      let r=s._policy_view()/4
      const a=new Float32Array([ref[5]/3.6,turn,ref[1],ref[2],...s.HEAPF32.slice(r,r+14)])
      bytes.push(Buffer.from(a.buffer))
      let img=s._sensor_pair()
      bytes.push(Buffer.from(s.HEAPU8.slice(img,img+12288)))
    }
    s._tick(0,0,0)
  }
  fs.writeFileSync('build-dev/verify.bytes',Buffer.concat(bytes))
})
