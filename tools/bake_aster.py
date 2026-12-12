"""Compile our fixed, indexed Aster GLB into a C++ asset. No runtime paths or importer."""
import json
import struct
import sys
from pathlib import Path

src, output = map(Path, sys.argv[1:])
blob = src.read_bytes()
magic, version, length, size, typ = struct.unpack_from("<4sIII4s", blob)
assert (magic, version, length, typ) == (b"glTF", 2, len(blob), b"JSON")
doc = json.loads(blob[20:20 + size])
start = size + 28
assert blob[start-4:start] == b"BIN\0"


def values(i, vector):
    a = doc["accessors"][i]
    v = doc["bufferViews"][a["bufferView"]]
    assert not a.get("sparse") and v["buffer"] == 0
    assert (a["type"], a["componentType"]) == (("VEC3", 5126) if vector else ("SCALAR", 5123))
    fmt = "<3f" if vector else "<H"
    stride = struct.calcsize(fmt)
    assert v.get("byteStride", stride) == stride
    offset = start + v.get("byteOffset", 0) + a.get("byteOffset", 0)
    return list(struct.iter_unpack(fmt, blob[offset:offset + stride*a["count"]]))


def triple(v):
    return "{" + ",".join("%.9g" % x for x in v) + "}"


vertices, indices, pivots = [], [], []
nodes = {n["name"]: n for n in doc["nodes"]}
for group, name in enumerate(("body", "wheel_FL", "wheel_FR", "wheel_RL", "wheel_RR")):
    n = nodes[name]
    matrix = n.get("matrix", [1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1])
    assert matrix[:12] == [1,0,0,0,0,1,0,0,0,0,1,0]
    pivots.append(triple(matrix[12:15]))
    for child in n["children"]:
        part = doc["nodes"][child]
        assert set(part) == {"name", "mesh"}
        for p in doc["meshes"][part["mesh"]]["primitives"]:
            assert p["mode"] == 4 and 0 <= p["material"] < 8
            pos, norm = [values(p["attributes"][x], True) for x in ("POSITION", "NORMAL")]
            faces = values(p["indices"], False)
            assert len(pos) == len(norm) and len(faces) % 3 == 0
            assert all(0 <= i < len(pos) for i, in faces)
            indices.extend(str(i+len(vertices)) for i, in faces)
            vertices.extend("{%s,%s,%s,%s}" % (triple(x),triple(y),group,p["material"]) for x,y in zip(pos,norm))
assert len(vertices) < 65536
output.write_text("constexpr V pivots[] = {" + ",".join(pivots) +
                  "};\nconstexpr Source model[] = {\n" + ",\n".join(vertices) +
                  "};\nconstexpr unsigned short faces[] = {\n" +
                  "\n".join(",".join(indices[i:i+24])+"," for i in range(0,len(indices),24)) + "\n};\n")
