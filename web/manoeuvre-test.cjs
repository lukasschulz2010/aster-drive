const create=require('../build-dev/web/drive.js'),fs=require('fs'),assert=require('assert/strict')
const html=fs.readFileSync('build-dev/web/Aster-City.html','utf8')
const city=Buffer.from(html.match(/const cityPacked=atob\('([^']+)/)[1],'base64')
create().then(s=>{
  const f=(p,n)=>Array.from(s.HEAPF32.slice(p/4,p/4+n))
  const frame=name=>{
    if(!process.env.CITY_FRAMES)return
    const ptr=s._picture(960,name==='circle'?3:0,.32,8)
    fs.writeFileSync(process.env.CITY_FRAMES+'/'+name+'.raw',s.HEAPU8.slice(ptr,ptr+960*540*4))
  }
  s.HEAPU8.set(city,s._model_buffer());assert(s._model_ready(174972))
  for(const climate of [0,1,2,3,4,5,6,7]){
    assert(s._start_drive(6,1011,climate));assert(s._drill(5))
    let a
    for(let i=0;i<1000;i++){
      s._tick(0,0,0);a=f(s._stats(),17)
      if(a[13])break
    }
    console.log('Reverse',climate,a[13],a[0],(a[1]-14).toFixed(2),a[15].toFixed(2))
    assert.equal(a[4],-1);assert.equal(a[13],1);assert(Math.abs(a[1]-14)<.4 && Math.abs(a[15])<.15)
    if(!climate)frame('bay')
  }
  assert(s._start_drive(6,1011,0));assert(s._drill(6));assert(s._set_driver(1))
  for(let i=0;i<160;i++)s._tick(0,0,0)
  const v=f(s._pilot_stats(),28)
  console.log('Misaligned at rest',v[0],v[6],v[10])
  assert(v[0]===11 && v[6]<.2 && !v[3])
  assert(s._start_drive(6,1011,0));s.HEAPF32.set([14,8,7,13,12,32],s._nav_buffer()/4);assert(s._navigate(6))
  let crossing=false
  for(let i=0;i<9200;i++){
    s._tick(0,0,0)
    if(i%10===0){
      const [x,y]=f(s._navigation(),2)
      if(!crossing && Math.hypot(x+180,y-80)<14){frame('circle');crossing=true}
      if(f(s._stats(),17)[13])break
    }
  }
  const a=f(s._pilot_stats(),28)
  console.log('Roundabout',crossing,'stops',a[20],'assists',a[1],'tows',a[3],'collisions',a[4],'exits',a[5])
  assert(crossing&&a[20]===6&&!a[3]&&!a[4])
  const weights=Buffer.from(html.match(/const packed=atob\('([^']+)/)[1],'base64')
  s.HEAPU8.set(weights,s._model_buffer());assert(s._model_ready(174972))
  for(let seed=1054;seed<=1056;seed++) {
    assert(s._start_drive(2,seed,0));assert(s._set_driver(1));assert(s._drill(7))
    let phases=new Set()
    for(let i=0;i<430;i++){
      s._tick(0,0,0)
      const b=f(s._pilot_stats(),30)
      phases.add(b[28])
      if(b[29])break
    }
    const b=f(s._pilot_stats(),30)
    console.log('Passing',seed,'completed',b[29],'crashes',b[4],'lane exits',b[5],'tows',b[3])
    assert(phases.size===4 && b[29]===1 && !b[3] && !b[4] && !b[5])
  }
}).catch(e=>{console.error(e);process.exitCode=1})
