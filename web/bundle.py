"""Assemble the offline demo from the compiled simulator and bundled models."""
from pathlib import Path
import base64
import hashlib
import struct

def read_checkpoint(run):
    return (Path("models")/(run+".bin")).read_bytes()

raw = read_checkpoint('course4')
if (struct.unpack_from('<8sQ', raw) != (b'FSDNET1\0', 174972)
        or len(raw) != 16+174972*4
        or hashlib.sha256(raw).hexdigest() != '494e0a38dacef5089db7e02ffe7c444eabc594840e91caf18f04819ca7348518'):
    raise SystemExit('Expected the original Course4 model. The current bundle was left unchanged.')
city = read_checkpoint('dagger4')
if len(city)!=len(raw) or city[:16]!=raw[:16] or hashlib.sha256(city).hexdigest()!='bae161103e3d1447fc6be83e0fcd502c0bb267a184354f641938d5682dd546f7':
    raise SystemExit('Expected the original DAgger4 model.')
template = Path('web/index.html').read_text()
template = template.replace('/*NET_STYLE*/', Path('web/observer.css').read_text()+Path('web/lab.css').read_text())
for name in ['lab','planner']:
    template=template.replace('<!--'+name.upper()+'-->',Path('web/'+name+'.html').read_text())
template = template.replace('<!--NET_PANEL-->', Path('web/observer.html').read_text())
observer = Path('web/observer.js').read_text().replace('/*COURSE4*/', base64.b64encode(raw[16:]).decode('ascii'))
observer = observer.replace('/*DAGGER4*/', base64.b64encode(city[16:]).decode('ascii'))
controller = Path('web/controls.js').read_text().replace('/*NETWORK*/', observer+Path('web/training.js').read_text()).replace('/*LAB*/', Path('web/lab.js').read_text())
policy=Path('unity/Aster/Assets/Resources/Policy.bytes').read_bytes()
if len(policy)!=2618*4:
    raise SystemExit('Run unity/Training/train.py to produce the route model.')
controller=controller.replace('/*ROUTE_MODEL*/',base64.b64encode(policy).decode('ascii'))
for tag, code in [('ENGINE', Path('build-dev/web/drive.js').read_text()), ('CONTROLS',controller)]:
    assert '</script' not in code.lower()
    template = template.replace('/*'+tag+'*/', code)
for license in ('Emscripten','raylib','Runtime'):
    notice=Path('web/'+license+'-LICENSE.txt').read_text()
    assert '-->' not in notice
    template+='\n<!-- '+license+'\n'+notice+'\n-->\n'
Path('build-dev/web/Aster-Sim.html').write_text(template)

Path('build-dev/web/Aster-City.html').write_text(template.replace('<body>', '<body data-city>',1))

Path('build-dev/web/Aster-Neural.html').write_text(template.replace('<body>', '<body data-city data-neural>',1).replace('Aster · Driving simulator','Aster · Neural drive',1))

Path("Aster-Drive.html").write_bytes(Path("build-dev/web/Aster-Neural.html").read_bytes())
