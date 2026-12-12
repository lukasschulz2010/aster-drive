"""Convert the supplied Aster coupe into a compact set of Unity-local mesh buffers."""
import json,struct
from pathlib import Path
base=Path(__file__).resolve().parents[2]
source=(base/'assets/Aster-FSD.glb').read_bytes()
size=struct.unpack_from('<I',source,12)[0]
doc=json.loads(source[20:20+size])
def read(i,fmt):
    a=doc['accessors'][i];v=doc['bufferViews'][a['bufferView']]
    pos=28+size+v.get('byteOffset',0)+a.get('byteOffset',0)
    return list(struct.iter_unpack(fmt,source[pos:pos+a['count']*struct.calcsize(fmt)]))
with (base/'unity/Aster/Assets/Resources/Coupe.bytes').open('wb') as out:
    for name in ('body','wheel_FL','wheel_FR','wheel_RL','wheel_RR'):
        root=next(n for n in doc['nodes'] if n['name']==name)
        parts=[p for i in root['children'] for p in doc['meshes'][doc['nodes'][i]['mesh']]['primitives']]
        out.write(struct.pack('<i',len(parts)))
        for p in parts:
            vertices=read(p['attributes']['POSITION'],'<fff'); normals=read(p['attributes']['NORMAL'],'<fff')
            idx=read(p['indices'],'<H')
            out.write(struct.pack('<iii',p['material'],len(vertices),len(idx)))
            for (x,y,z),(nx,ny,nz) in zip(vertices,normals):
                out.write(struct.pack('<ffffff',z,y,x,nz,ny,nx))
            for k in range(0,len(idx),3):
                out.write(struct.pack('<HHH',idx[k][0],idx[k+2][0],idx[k+1][0]))
