// Inference, canvas previews and the dense graph share one immutable sample.
// The separate physics clock owns all control decisions.
function attachObserver(sim, $, text, getInput) {
  const panel=$('network'), toggle=$('networkToggle'), graph=$('circuit');
  const shapes=Array.from({length:7},(_,i)=>[0,1,2].map(j=>sim._layer_shape(i,j)));
  let loaded=false, last=-1, selected=-1, paused=false, failed=false;
  let maps=[], trace=null;
  let cityLoaded=null;
  function modelBytes(city) {
    const packed=atob('/*COURSE4*/');
    const cityPacked=atob('/*DAGGER4*/');
    return Uint8Array.from(city?cityPacked:packed,ch=>ch.charCodeAt(0));
  }
  function load(city=false){
    if(loaded && city===cityLoaded)return;
    const bytes=modelBytes(city);
    if(bytes.length!==174972*4) throw Error('Invalid model data.');
    sim.HEAPU8.set(bytes,sim._model_buffer());
    if(!sim._model_ready(bytes.length/4))throw Error('Model failed validation.');
    cityLoaded=city;
    text('modelName',city?'DAgger4':'Course4');text('modelCol',city?'DAgger4':'Course4');
    trace=null;failed=false;$('netError').hidden=true;loaded=true;

  }
  const formatAngle=x=>Math.abs(x)<.005?'0.00°':Math.abs(x).toFixed(2)+'° '+(x>0?'L':'R');
  const formatAccel=x=>Math.abs(x)<.005?'0.00':(x<0?'−':'+')+Math.abs(x).toFixed(2);
  const arr=(ptr,len)=>sim.HEAPF32.slice(ptr/4,ptr/4+len);
  function surface(node,w,h,rgba) {
    if(node.width!==w || node.height!==h) {node.width=w;node.height=h;}
    node.getContext('2d',{alpha:false}).putImageData(new ImageData(rgba,w,h),0,0);
  }
  function cameras() {
    const source=sim._sensor_pair();
    const mode=$('saliency').selectedIndex;
    const sensitivity=mode?arr(sim._heatmap(mode-1),4096):null;
    for(const [i,id] of ['wide','narrow'].entries()) {
      const rgba=new Uint8ClampedArray(64*32*4);
      let p=source+i*64*32*3;
      for(let j=0;j<rgba.length;j+=4) {
        rgba[j]=sim.HEAPU8[p++]; rgba[j+1]=sim.HEAPU8[p++]; rgba[j+2]=sim.HEAPU8[p++]; rgba[j+3]=255;
        if(sensitivity) {
          const alpha=sensitivity[i*2048+j/4]*.86;
          for(let c=0;c<3;c++)rgba[j+c]=rgba[j+c]*(1-alpha)+[255,95,22][c]*alpha;
        }
      }
      surface($(id),64,32,rgba);
    }
  }
  // Each overview uses the channel mean at every spatial location. Normalizing
  // each overview separately keeps different layers legible at their own scale.
  function heat(node,layer,channel=-1) {
    const [w,h,c]=shapes[layer], data=maps[layer], values=new Float32Array(w*h);
    let peak=0;
    for(let i=0;i<w*h;i++) {
      let x=0;
      if(channel<0) {
        for(let k=0;k<c;k++) x+=data[i*c+k];
        x/=c;
      } else x=data[i*c+channel];
      values[i]=x; peak=Math.max(peak,x);
    }
    const rgba=new Uint8ClampedArray(values.length*4);
    for(let i=0;i<values.length;i++) {
      const f=peak?Math.sqrt(values[i]/peak):0;
      const hot=Math.max(0,(f-.65)/.35);
      rgba[4*i]=19+Math.min(f/.65,1)*220+16*hot;
      rgba[4*i+1]=24+88*f+111*hot;
      rgba[4*i+2]=32+26*f+115*hot;
      rgba[4*i+3]=255;
    }
    surface(node,w,h,rgba);
    return peak;
  }
  function channel() {
    $('channel').hidden=selected<0;
    for(let i=0;i<4;i++) $('layer'+i).setAttribute('aria-pressed',String(i===selected));
    if(selected<0 || !maps.length) return;
    const [w,h,n]=shapes[selected], k=Number($('filter').value)-1;
    const peak=heat($('singleMap'),selected,k);
    text('channelTitle','Filter '+(k+1)+' / '+n);
    text('peak',w+' × '+h+'  ·  Peak '+peak.toFixed(3));
    $('filter').setAttribute('aria-valuetext',(k+1)+' of '+n);
  }
  function focusLayer(i) {
    selected=i===selected?-1:i;
    if(selected>=0&&maps.length) {
      const n=shapes[i][2], a=maps[i];
      let best=0;
      for(let j=1;j<a.length;j++) if(a[j]>a[best]) best=j;
      $('filter').max=n;
      $('filter').value=best%n+1;
    }
    channel();
  }
  for(let i=0;i<4;i++) {
    const b=document.createElement('button'), [w,h,n]=shapes[i];
    b.type='button';b.id='layer'+i;
    b.setAttribute('aria-pressed','false');
    b.setAttribute('aria-controls','channel');
    b.title='Conv '+(i+1)+' · '+w+' × '+h+' · '+n+' filters';
    b.innerHTML='<canvas id="conv'+i+'" width="'+w+'" height="'+h+'" aria-hidden="true"></canvas><span>Conv '+(i+1)+'</span>';
    b.onclick=()=>focusLayer(i);
    $('maps').append(b);
  }
  $('filter').oninput=channel;
  $('mean').onclick=()=>{const prior=selected;selected=-1;channel();$('layer'+prior)?.focus();};
  const ns='http://www.w3.org/2000/svg';
  function svg(parent,name,attrs,value) {
    const e=document.createElementNS(ns,name);
    for(const [key,v] of Object.entries(attrs)) e.setAttribute(key,v);
    if(value!==undefined) e.textContent=value;
    parent.append(e);
    return e;
  }
  const links=svg(graph,'g',{}), units=svg(graph,'g',{});
  const xs=[12,134,251], spans=[144,131,72];
  const nodes=shapes.slice(4).map(([, ,n],i)=>Array.from({length:n},(_,k)=>{
    const x=xs[i], y=77.5+spans[i]*(k/(n-1)-.5);
    const node=svg(units,'circle',{cx:x,cy:y,r:[1.95,3.1,5.5][i],fill:'#515963'});
    const title=svg(node,'title',{});
    if(i===2) svg(units,'text',{x:x+12,y:y+4,fill:'#e6e8ee'},k?'Accel.':'Steer');
    node.onclick=()=>{$('unit').value=i+','+k;circuit()};
    const opt=document.createElement('option');opt.value=i+','+k;
    opt.textContent=i===2?(k?'Acceleration':'Steering'):'Layer '+(i+1)+' · '+(k+1);
    $('unit').append(opt);
    return {x,y,node,title};
  }));
  const edges=[];
  // Use the actual dense matrix layout from Net<float>. Retain the largest
  // absolute products per destination, before the bias and ReLU.
  function circuit() {
    const activations=maps.slice(4);
    const [selectedLayer,selectedUnit]=$('unit').value.split(',').map(Number);
    const theta=+$('rotateNet').value*Math.PI/180;
    nodes.forEach((layer,i)=>layer.forEach((u,j)=>{
      // Rotate the dense units around the vertical axis using a staggered depth grid.
      const dx=xs[i]-134,z=i===2?0:((j%4)-1.5)*22;
      const depth=dx*Math.sin(theta)+z*Math.cos(theta);
      const scale=590/(590+depth);
      u.x=134+(dx*Math.cos(theta)-z*Math.sin(theta))*scale;
      u.y=77.5+spans[i]*(j/(layer.length-1)-.5)*scale;
      u.node.setAttribute('cx',u.x);u.node.setAttribute('cy',u.y);
      const active=i===selectedLayer && j===selectedUnit;
      u.node.setAttribute('stroke',active?'#fff':'none');
      u.node.setAttribute('r',(active?4.1:[1.95,3.1,5.5][i])*scale);
      if(i===2){let label=units.querySelectorAll('text')[j];label.setAttribute('x',u.x+11);label.setAttribute('y',u.y+4)}
    }));
    text('unitValue',activations[selectedLayer][selectedUnit].toFixed(5));
    let used=0;
    for(let i=0;i<3;i++) {
      const a=activations[i], peak=Math.max(.00001,...a.map(Math.abs));
      nodes[i].forEach(({node,title},j)=>{
        const f=Math.abs(a[j])/peak;
        node.setAttribute('fill',i===2?(a[j]<0?'#8ed6e9':'#ff965f'):f?'#ffb284':'#505964');
        node.setAttribute('opacity',i===2?1:.55+.45*Math.sqrt(f));
        title.textContent=(i<2?'Dense '+(i+1)+' · unit '+(j+1):j?'Acceleration':'Steering')+' · '+a[j].toFixed(4);
      });
      if(i===2) break;
      const n=nodes[i+1].length, weights=arr(sim._layer_weights(i+5),a.length*n);
      const lines=[];
      for(let j=0;j<n;j++) {
        const incoming=[];
        for(let k=0;k<a.length;k++) {
          const value=a[k]*weights[k*n+j];
          if(Math.abs(value)>.000001) incoming.push({from:nodes[i][k],to:nodes[i+1][j],value,j});
        }
        incoming.sort((a,b)=>Math.abs(b.value)-Math.abs(a.value));
        lines.push(...incoming.slice(0,i===0?3:5));
      }
      const max=Math.max(.000001,...lines.map(l=>Math.abs(l.value)));
      lines.sort((a,b)=>Math.abs(a.value)-Math.abs(b.value));
      for(const {from,to,value,j} of lines) {
        let line=edges[used];
        if(!line) {
          const path=svg(links,'path',{fill:'none'});
          line=edges[used]={path,title:svg(path,'title',{})};
        }
        used++;
        const mid=(from.x+to.x)/2, f=Math.sqrt(Math.abs(value)/max);
        line.path.setAttribute('d','M'+from.x+' '+from.y+' C'+mid+' '+from.y+' '+mid+' '+to.y+' '+to.x+' '+to.y);
        line.path.setAttribute('stroke',value>0?'#ff955f':'#8ed6e9');
        line.path.setAttribute('stroke-width',.55+f*1.5);
        line.path.setAttribute('opacity',(.2+.74*f)*(i===0&&activations[1][j]===0?.45:1));
        line.title.textContent='Weighted contribution '+value.toFixed(4);
      }
    }
    for(let i=used;i<edges.length;i++) edges[i].path.setAttribute('opacity',0);
  }
  $('unit').onchange=$('rotateNet').oninput=()=>{if(maps.length)circuit()};
  $('saliency').onchange=()=>{if(trace)cameras()};
  function projections() {
    const v=arr(sim._paths(),84);
    for(let k=0;k<2;k++){
      const xy=Array.from({length:21},(_,i)=>{
        const p=k*42+i*2;
        return (16+v[p]*4.6)+','+(39-v[p+1]*4.6);
      });
      $(k?'expertPath':'netPath').setAttribute('points',xy.join(' '));
    }
    const change=arr(sim._sensitivity(),2);
    text('sensitivity','Brightness ±9 / 255 · max shift '+change[0].toFixed(2)+'° / '+change[1].toFixed(2)+' m/s²');
  }
  function activations(id,sizes){
    return sizes.map(n=>{
      const row=document.createElement('div');$(id).append(row);
      return Array.from({length:n},()=>{const cell=document.createElement('i');row.append(cell);return cell});
    });
  }
  const layers=[...activations('steerActs',[24,16]),...activations('pedalActs',[48,32])];
  function routeInspector(a,manual){
    const ptr=sim._policy_view();
    $('routeTrace').hidden=!ptr;
    text('modelName',cityLoaded?(ptr?'DAgger4 · comparison':'DAgger4'):'Course4');
    if(!ptr)return;
    const values=arr(ptr,134);
    const gap=90*values[7]**2;
    text('whoDrives','The camera network below runs for comparison only.');
    text('routeDriver',manual?'Manual control':!a[13]?'Expert selected':a[0]?'Expert assistance active':$('policyMode').value==='2'?'Solo · no expert fallback':'Neural control · assistance available');
    text('routeRange','Target offset '+(values[1]*6).toFixed(2)+' m · Clear distance '+(gap>89.99?'90+':gap.toFixed(1))+' m');
    text('routeSteer',formatAngle(values[12]));text('routeAccel',formatAccel(values[13])+' m/s²');
    let k=14;
    for(const row of layers){
      const peak=Math.max(.0001,...values.subarray(k,k+row.length));
      for(const cell of row)cell.style.opacity=String(.1+.9*values[k++]/peak);
    }
  }
  function setDriver(manual) {
    text('driverName',manual?'Manual':'Rules driver');
    const a=arr(sim._pilot_stats(),28);
    text('whoDrives',manual?'You control the car.':a[27]?'Parking exercise. Network outputs are off duty.':a[13]?a[0]?'Expert assist active.':'Neural control active.':'The rules driver controls the car.');
    routeInspector(a,manual);
  }
  function timestamp() {
    if(trace) text('sampleTime',(paused?'Paused':'Live')+' · '+trace[0].toFixed(2)+' s');
  }
  function update(time,force=false) {
    if(panel.hidden || failed || time<0) return;
    if(!force && last>=0 && time>=last && time-last<.249) return;
    try {
      if(!loaded) load();
      const ptr=sim._inspect_net(...getInput());
      if(!ptr) throw new Error('No neural sample for this frame.');
      trace=arr(ptr,8);
      last=trace[0];
      maps=shapes.map(([w,h,c],i)=>arr(sim._layer_data(i),w*h*c));
      cameras(); projections();
      for(let i=0;i<4;i++) heat($('conv'+i),i);
      channel();
      circuit();
      text('netSteer',formatAngle(trace[1]));
      text('netAccel',formatAccel(trace[2]));
      text('actualSteer',formatAngle(trace[3]));
      text('actualAccel',formatAccel(trace[4]));
      setDriver(trace[6]);
      timestamp();
    } catch(err) {
      failed=true;
      $('netError').hidden=false;
      text('netError',err.message);
      text('sampleTime','Offline');
    }
  }
  function expand(on) {
    panel.hidden=!on;
    toggle.setAttribute('aria-expanded',String(on));
    $('app').classList.toggle('observing',on);
    last=-1;
  }
  // The selected drive chooses the initial panel after boot.
  expand(true);
  return {
    update,expand,load,cityWeights:()=>modelBytes(true),
    reset(){last=-1;},
    state(stop,manual,changing) {
      const refresh=(!paused && stop) || (trace && Boolean(trace[6])!==manual);
      paused=stop;
      timestamp();
      if(refresh && !panel.hidden && !changing) {
        const p=sim._stats();
        if(p) update(sim.HEAPF32[p/4],true);
      }
    }
  };
}
