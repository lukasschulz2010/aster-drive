// Render 20 seconds of live simulation. Requires Node, sharp and FFmpeg.
const create=require('../build-dev/web/drive.js'),fs=require('node:fs'),sharp=require('sharp')
const {spawn}=require('node:child_process'),{once}=require('node:events')
const html=fs.readFileSync('build-dev/web/Aster-City.html','utf8')
const city=Buffer.from(html.match(/const cityPacked=atob\('([^']+)/)[1],'base64')
const road=Buffer.from(html.match(/const packed=atob\('([^']+)/)[1],'base64')
const out=fs.mkdtempSync('runs/studio-film-city-'),width=1280,height=720
sharp.concurrency(2)
;(async()=>{
  const s=await create(),f=(p,n)=>Array.from(s.HEAPF32.slice(p/4,p/4+n))
  const encoder=spawn('ffmpeg',['-loglevel','error','-f','rawvideo','-pix_fmt','rgba','-s','1280x720','-r','20','-i','pipe:0','-an','-c:v','libx264','-pix_fmt','yuv420p','-crf','17','-threads','3','-preset','fast','-movflags','+faststart',out+'/Aster-Recovery.mp4'],{stdio:['pipe','ignore','inherit']})
  const done=once(encoder,'close')
  console.log(out)
  let count=0
  function start(r,seed,mode=1){
    s.HEAPU8.set(r===6?city:road,s._model_buffer())
    if(!s._model_ready(174972)||!s._start_drive(r,seed,0)||!s._set_driver(mode)) throw Error('Start failed')
  }
  function tick(n=1){for(let i=0;i<n;i++)s._tick(0,0,0)}
  function drill(id){if(!s._drill(id))throw Error('No room for '+id)}
  async function clip(index,title,view,n,stride=1){
    for(let i=0;i<n;i++) {
      tick(stride)
      const b=f(s._pilot_stats(),30),d=f(s._stats(),17)
      const ptr=s._picture(width,view,.32,8)
      const raw=Buffer.from(s.HEAPU8.buffer,ptr,width*height*4)
      const control=b[27]?'Parking controller':!b[13]?'Expert driver':b[0]?'Expert assist':'Neural driver'
      const secondary=b[27]?Math.abs(14-d[1]).toFixed(2)+' m to target':Math.abs(b[9]).toFixed(2)+' m off centre'
      const svg=Buffer.from(`<svg xmlns="http://www.w3.org/2000/svg" width="1280" height="720">
        <defs><linearGradient id="g" x1="0" x2="0" y1="0" y2="1"><stop offset="0" stop-color="#07101b" stop-opacity="0"/><stop offset="1" stop-color="#060b13" stop-opacity=".92"/></linearGradient></defs>
        <path d="M0 495h1280v225H0Z" fill="url(#g)"/>
        <g font-family="Helvetica Neue,Arial,sans-serif" fill="white">
        <rect x="46" y="38" width="334" height="52" rx="13" fill="#0d141c" fill-opacity=".91"/>
        <circle cx="72" cy="64" r="7" fill="${b[0]?'#ffac66':'#82e3be'}"/>
        <text x="93" y="72" font-size="23" font-weight="500">${control}</text>
        <text x="351" text-anchor="end" y="71" font-size="20" fill="#bcc5d2">${stride}×</text>
        <text x="47" y="595" font-size="19" letter-spacing="2" fill="#ffab7b" font-weight="600">ASTER  /  SIMULATION    0${index}</text>
        <text x="46" y="651" font-size="43" font-weight="600">${title}</text>
        <text x="1230" y="606" text-anchor="end" font-size="32" font-weight="600">${Math.abs(d[3]).toFixed(0)} km/h</text>
        <text x="1230" y="647" text-anchor="end" font-size="24" fill="#d7dfeb">${secondary}</text>
        <rect x="46" y="682" width="1184" height="3" fill="#ffffff" opacity=".25"/>
        <rect x="46" y="682" width="${1184*(count+1)/400}" height="3" fill="#ff935c"/></g></svg>`)
      const frame=await sharp(raw,{raw:{width,height,channels:4}}).composite([{input:svg}]).raw().toBuffer()
      if(!encoder.stdin.write(frame))await once(encoder.stdin,'drain')
      count++
    }
  }
  start(6,1011,0);tick(63);drill(1);s._set_driver(1)
  await clip(1,'Recovering from a lane drift',0,100)
  start(6,1011,0);tick(63);drill(2);s._set_driver(1)
  await clip(2,'Lead car brakes suddenly',3,80)
  start(2,1054);drill(7);tick(36)
  await clip(3,'Passing a slower car',3,100,3)
  start(6,1011,0);s.HEAPF32.set([14,8,7,13,12,32],s._nav_buffer()/4);s._navigate(6)
  for(let j=0;j<7500;j++){tick();const [x,y]=f(s._navigation(),2);if(Math.hypot(x+180,y-80)<16)break}
  await clip(4,'West Circle',3,60,2)
  start(6,1011,0);drill(5);tick(98)
  await clip(5,'Reversing into the bay',0,60,2)
  encoder.stdin.end()
  if((await done)[0]!==0 || count!==400) throw Error('Encoder failed')
  console.log('Complete',count)
})().catch(e=>{console.error(e);process.exit(1)})
