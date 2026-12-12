"""Validate model packaging and exercise the released simulator with Python and Node."""
from pathlib import Path
import base64
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
os.chdir(root)
if not shutil.which("node"):
    sys.exit("Install Node.js to run the offline tests.")
demo = Path("Aster-Drive.html").read_bytes()
resources = Path("unity/Aster/Assets/Resources")
for symbol, file in [(b"packed", "course4"), (b"cityPacked", "dagger4")]:
    payload = base64.b64decode(demo.split(b"const " + symbol + b"=atob('", 1)[1].split(b"'", 1)[0], validate=True)
    if payload != Path("models", file + ".bin").read_bytes()[16:]:
        sys.exit(file + " differs from the demo")
    if file == "dagger4" and payload != (resources / "Camera.bytes").read_bytes():
        sys.exit("Camera weights differ in Unity.")
city = json.loads((resources / "Metro.json").read_text())
if len(city["lanes"]) != 280 or len(city["traffic"]) != 42:
    sys.exit("Unexpected city layout.")
# Recreate the HTML in a temporary workspace. Never rewrite a contributor's build.
with tempfile.TemporaryDirectory() as folder:
    dest = Path(folder)
    for path in ("web", "models", "unity/Aster/Assets/Resources"):
        shutil.copytree(path, dest / path)
    build = dest / "build-dev/web"
    build.mkdir(parents=True)
    module = re.search(rb"<script>(.*?)</script>", demo, re.S)
    if module is None:
        sys.exit("Missing WebAssembly loader.")
    (build / "drive.js").write_bytes(module.group(1))
    subprocess.run([sys.executable, "web/bundle.py"], check=True, cwd=dest)
    if demo != (dest / "Aster-Drive.html").read_bytes():
        sys.exit("Stale release. Rebuild with bash tools/build-studio-web.sh.")
    print("PASS release packaging, embedded checkpoints and Unity map", flush=True)
    for test in ("test", "solo-test", "observer-test"):
        subprocess.run(["node", "web/" + test + ".cjs"], cwd=dest, check=True)
    env = os.environ.copy()
    for key in ("WEATHER", "RISK", "DRILL", "GOALS"):
        env.pop(key, None)
    env.update(REQUIRE_ARRIVAL="1", MODES="2")
    result = subprocess.run(["node", "web/policy-test.cjs", "1011"], cwd=dest, check=True,
                            env=env,
                            stdout=subprocess.PIPE, text=True)
    row = json.loads(result.stdout)
    if row["assists"] or row["stops"] != 6 or row["finish"] != 1:
        sys.exit("Unexpected solo drive result.")
    print("PASS solo trip on seed 1011, six stops and zero assists")
