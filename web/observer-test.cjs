// Run after building the browser. Repeat the same inputs with inspection on/off.
const fs = require('node:fs')
const crypto = require('node:crypto')
const assert = require('node:assert/strict')
const create = require('../build-dev/web/drive.js')
const html = fs.readFileSync('build-dev/web/Aster-Sim.html', 'utf8')
const model = Buffer.from(html.match(/const packed=atob\('([a-zA-Z0-9+/=]+)'\)/)[1],'base64')
const digest = b=>crypto.createHash('sha256').update(b).digest('hex')
const head = Buffer.from('4653444e455431007cab020000000000','hex')
assert.equal(digest(Buffer.concat([head,model])), '494e0a38dacef5089db7e02ffe7c444eabc594840e91caf18f04819ca7348518')

async function test() {
  const sim=await create()
  assert.equal(sim._inspect_net(0,0,0),0)
  sim.HEAPU8.set(model,sim._model_buffer())
  assert.equal(sim._model_ready(0),0)
  assert.equal(sim._model_ready(174972),1)
  const shapes=[[32,32,24],[16,16,36],[8,8,48],[4,4,64],[1,1,30],[1,1,16],[1,1,2]]
  shapes.forEach((s,i)=>assert.deepEqual([0,1,2].map(a=>sim._layer_shape(i,a)),s))
  assert.equal(sim._layer_data(7),0)
  const floats=(p,n)=>Array.from(sim.HEAPF32.slice(p/4,p/4+n))
  const stats=()=>floats(sim._stats(),17)
  let samples=0, elapsed=0
  function trail(on) {
    assert(sim._start_drive(0,1054,0))
    const results=[]
    for(let i=0;i<360;i++) {
      const controls=i>=268&&i<275?[1,.33,-1]:[0,0,0]
      if(i===294) assert(sim._climate(1))
      const before=stats()
      if(on && (i%10===0 || i===171 || i===269)){
        const start=performance.now()
        const p=sim._inspect_net(...controls)
        assert(p)
        const trace=floats(p,8)
        assert.deepEqual(before,stats())
        assert.equal(trace[0],before[0])
        assert.equal(trace[6],controls[0])
        assert.equal(trace[7],174972)
        if(controls[0]) assert.equal(trace[4],-6)
        assert(trace.every(Number.isFinite))
        for(let j=0;j<7;j++) {
          const n=shapes[j].reduce((a,b)=>a*b)
          const arr=floats(sim._layer_data(j),n)
          assert(arr.every(x=>Number.isFinite(x) && (j===6 || x>=0)))
        }
        const rgb=sim._sensor_pair()
        if (process.env.SAMPLE_OUT && [171,260,320].includes(i)) {
          fs.writeFileSync(process.env.SAMPLE_OUT+'/sensor-'+i+'.rgb',sim.HEAPU8.slice(rgb,rgb+64*64*3))
          fs.writeFileSync(process.env.SAMPLE_OUT+'/observer-'+i+'.json',JSON.stringify(trace))
        }
        samples++
        elapsed+=performance.now()-start
      }
      sim._tick(...controls)
      results.push(stats())
    }
    return results
  }
  const a=trail(false), b=trail(true)
  assert.deepEqual(a,b)
  console.log('PASS: '+samples+' real inferences. All 17 telemetry fields identical over 360 ticks with the inspector on and off.')
  console.log('Mean inference + captures + validation '+(elapsed/samples).toFixed(1)+' ms')
  for(let r=0;r<6;r++){
    assert(sim._start_drive(r,1054,r))
    for(let i=0;i<50;i++)sim._tick(0,0,0)
    assert(floats(sim._inspect_net(0,0,0),8).every(Number.isFinite))
  }
  console.log('PASS: every route returned finite model commands.')
}
test().catch(e=>{console.error(e);process.exitCode=1})
