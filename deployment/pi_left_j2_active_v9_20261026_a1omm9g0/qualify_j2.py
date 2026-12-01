"""Run CPU/SDK-only tests and bind their exact source hashes."""
import hashlib,json,subprocess,sys
from pathlib import Path
source=Path(__file__).parent
r=subprocess.run([sys.executable,'-m','unittest','discover','-s',str(source),'-p','test_*.py','-v'],cwd=source,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
with (source/'j2_tests.log').open('x') as f:f.write(r.stdout)
print(r.stdout,flush=True)
if r.returncode:raise SystemExit(r.returncode)
value=dict(passed=True,hardware_control=False,can_opened=False,source_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(source.glob('*.py'))})
with (source/'offline_qualification.json').open('x') as f:json.dump(value,f,indent=2)
