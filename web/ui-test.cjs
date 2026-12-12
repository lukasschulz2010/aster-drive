// Offline DOM smoke test. Stubs only the display surface, time source and media queries.
// The entire inline WebAssembly module, pixel array and controls run as shipped.
const fs=require('node:fs'), assert=require('node:assert/strict')
const {JSDOM}=require('jsdom')
const solo=!!process.env.NEURAL_UI,city=solo||!!process.env.CITY_UI
const html=fs.readFileSync('build-dev/web/Aster-'+(solo?'Neural':city?'City':'Sim')+'.html','utf8')
const dom=new JSDOM(html,{runScripts:'outside-only',url:'https://localhost.invalid/'})
const w=dom.window, doc=w.document, $=id=>doc.getElementById(id)
let now=0, pending=[], draws=0, latest
Object.defineProperty(w.performance,'now',{value:()=>now})
w.requestAnimationFrame=f=>pending.push(f)
w.matchMedia=()=>({matches:false})
w.TextDecoder=TextDecoder; w.TextEncoder=TextEncoder
w.ImageData=class {constructor(data,x,y){assert.equal(data.length,x*y*4);this.data=data}}
const surfaces={}
w.HTMLCanvasElement.prototype.getContext=function(){
  const id=this.id
  return {putImageData(im){
    if(id==='screen'){draws++;latest=im.data}
    else surfaces[id]=im.data
  }}
}
const step=(n=1)=>{for(let i=0;i<n;i++){now+=50;let q=pending;pending=[];q.forEach(f=>f(now))}}
const key=(code,k,kind='keydown')=>doc.dispatchEvent(new w.KeyboardEvent(kind,{code,key:k||code,bubbles:true}))
async function run(){
  const scripts=[...doc.querySelectorAll('script')]
  assert.equal(scripts.length,2)
  w.eval(scripts[0].textContent+'\nwindow.createAster = createAster;')
  w.eval(scripts[1].textContent)
  for(let i=0; i<100 && $('go').disabled;i++) {
    await new Promise(r=>setTimeout(r,10))
    step()
  }
  assert.equal($('busy').hidden,true,$('busy').textContent)
  assert(draws && latest.length)
  if(solo){
    assert.equal($('policyMode').value,'2')
    assert.equal($('pilotStatus').textContent,'Neural · solo')
    step(24);$('networkToggle').click();step(6)
    assert(!$('routeTrace').hidden && $('netError').hidden,$('netError').textContent)
    assert.equal(doc.querySelectorAll('#routeTrace i').length,120)
    assert($('routeAccel').textContent.includes('m/s²'))
    assert.equal($('assists').textContent,'0')
    assert.equal($('share').textContent,'100%')
    for(const v of ['3','1','0','2']){
      $('policyMode').value=v;$('policyMode').onchange();step(4)
      $('networkToggle').click();step(2)
      assert.equal($('routeTrace').hidden,v==='0'||v==='3')
    }
    $('reset').click();step(2)
    $('scenario').value='6';$('trigger').click();step(4)
    assert.equal($('pilotStatus').textContent,'Trial stopped')
    assert.equal($('assists').textContent,'0')
    assert.equal($('segment').textContent,'Incomplete')
    console.log('PASS solo UI, four model settings, actual hidden layers, incident stop')
    dom.window.close();return
  }
  if(city){
    assert.equal($('route').selectedIndex,6)
    assert.equal($('neural').getAttribute('aria-pressed'),'true')
    assert(!$('planner').hidden && $('network').hidden)
    assert.equal($('modelName').textContent,'DAgger4')
    assert.equal($('stopList').children.length,6)
    assert.equal($('cityMap').querySelectorAll('.stop').length,32)
    assert($('cityMap').querySelector('polyline').getAttribute('points').length>2000)
    if(process.env.MAP_OUT) fs.writeFileSync(process.env.MAP_OUT,$('cityMap').outerHTML)
    $('clearStops').click()
    $('location').value='27';$('addStop').click()
    $('location').value='26';$('addStop').click()
    $('undoStop').click()
    assert.equal($('stopList').children.length,1)
    $('applyRoute').click();step(3);assert($('next').textContent.includes('Campus'))
    $('reset').click();step(4);assert($('next').textContent.includes('Campus'))
    $('defaultTrip').click();$('applyRoute').click();step(14)
    $('networkToggle').click()
    assert(!$('network').hidden && $('planner').hidden)
    assert($('netError').hidden,$('netError').textContent)
    const w1=surfaces.wide
    $('saliency').selectedIndex=1;$('saliency').onchange()
    assert.notDeepEqual(w1,surfaces.wide)
    $('unit').value='2,0';$('unit').onchange()
    $('rotateNet').value='40';$('rotateNet').oninput()
    assert(Number.isFinite(parseFloat($('unitValue').textContent)))
    assert($('sensitivity').textContent.includes('max shift'))
    $('expert').click();step(1);assert.equal($('mode').textContent,'Rules driver')
    $('trigger').click();$('neural').click();step(2)
    assert.equal($('mode').textContent,'Expert assist')
    assert(!$('lastEvent').hidden);$('lastEvent').click()
    assert(!$('replay').hidden && surfaces.review.length)
    $('live').click();assert($('replay').hidden)
    key('ArrowDown','ArrowDown');step(4);key('ArrowDown','ArrowDown','keyup')
    assert.equal($('mode').textContent,'Manual');key('KeyM');step(1)
    assert.equal($('neural').getAttribute('aria-pressed'),'true')
    $('mapToggle').click()
    assert(!$('planner').hidden && $('network').hidden)
    $('route').selectedIndex=1;$('route').onchange();step(4)
    assert.equal($('modelName').textContent,'Course4')
    $('mapToggle').click();step(4)
    assert.equal($('modelName').textContent,'DAgger4')
    assert.equal($('clock').textContent,'00:00')
    $('citySeed').value='1013';$('citySeed').onchange();step(4)
    assert.equal($('driveSeed').textContent,'1013')
    $('scenario').value='5';$('trigger').click();step(5);
    assert(!$('parkingHelp').hidden)
    assert.equal($('pilotStatus').textContent,'Parking controller')
    $('reset').click();step(4)
    assert($('parkingHelp').hidden && !$('planner').hidden)
    if(process.env.TRAIN_UI){
      await $('train').onclick()
      assert(!$('exports').hidden,$('trainState').textContent)
      assert($('scores').querySelectorAll('tr').length>=8)
      console.log('PASS. Isolated browser training and score table.', $('trainState').textContent)
    }
    console.log('PASS. City edition, waypoints, route persistence, camera gradients, neuron inspector, manual override, replay and model switching.')
    return
  }
  assert.equal($('mode').textContent,'Rules driver')
  console.log('Initial HUD', $('speed').textContent,$('distance').textContent)
  assert(Number($('speed').textContent)>50)
  assert($('netError').hidden,$('netError').textContent)
  assert.equal($('network').hidden,false)
  assert.equal($('networkToggle').getAttribute('aria-expanded'),'true')
  assert.equal($('circuit').querySelectorAll('circle').length,48)
  assert($('circuit').querySelectorAll('path').length>5)
  assert.equal($('netAccel').textContent,'−1.34')
  assert.equal($('actualAccel').textContent,'+2.00')
  for(const [k,width] of [32,16,8,4].entries()) {
    assert.equal(surfaces['conv'+k].length,width*width*4)
    assert(new Set(surfaces['conv'+k]).size>5)
  }
  assert.notDeepEqual(surfaces.wide,surfaces.narrow)
  const before=surfaces.wide
  if(process.env.INSPECT_OUT){
    for(const [id,buf] of Object.entries(surfaces))
      fs.writeFileSync(process.env.INSPECT_OUT+'/'+id+'.rgba',buf)
    fs.writeFileSync(process.env.INSPECT_OUT+'/circuit.svg',$('circuit').outerHTML)
  }
  $('layer2').click()
  assert.equal($('filter').max,'48')
  assert.equal($('channel').hidden,false)
  $('filter').value=27
  $('filter').oninput()
  assert.equal($('channelTitle').textContent,'Filter 27 / 48')
  $('mean').click()
  assert($('channel').hidden)
  const time=$('clock').textContent
  step(23)
  assert.notEqual($('clock').textContent,time)
  assert.notDeepEqual(surfaces.wide,before)
  $('go').click()
  const snapshot=surfaces.wide
  const frozen=draws
  step(21)
  assert.equal(draws,frozen)
  assert.equal($('mode').textContent,'Paused')
  key('KeyC'); step();assert.equal($('camera').selectedIndex,1)
  assert.equal(draws,frozen+1)
  assert.equal(snapshot,surfaces.wide)
  key('KeyN');assert($('network').hidden)
  key('KeyN');assert(!$('network').hidden)
  assert.deepEqual(snapshot,surfaces.wide)
  key('KeyT');assert(!$('debug').hidden)
  $('go').click(); key('ArrowDown','ArrowDown'); step(6)
  assert.equal($('mode').textContent,'Manual')
  assert(!$('pad').hidden)
  assert.equal($('driverName').textContent,'Manual')
  assert.equal($('actualAccel').textContent,'−6.00')
  assert(parseFloat($('stop').textContent)>0)
  key('ArrowDown','ArrowDown','keyup')
  key('KeyM');assert($('pad').hidden)
  key('KeyW');step(3);assert.equal($('weather').selectedIndex,1)
  $('route').selectedIndex=3;$('route').onchange();step(3)
  assert.equal($('clock').textContent,'00:00')
  $('reset').click();step(3)
  assert(!$('go').disabled)
  assert($('netError').hidden,$('netError').textContent)
  console.log('PASS. Sampled cameras, four maps, channel selection, 48 dense nodes, comparison and N toggle.')
  console.log('PASS. Packaged module boots and draws. Play, pause, camera, telemetry, takeover, brake, weather, route and restart respond.')
}
run().catch(err=>{console.error(err);process.exitCode=1}).finally(()=>dom.window.close())
