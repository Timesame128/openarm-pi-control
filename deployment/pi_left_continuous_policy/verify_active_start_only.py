"""Recheck a NEW start with unchanged tested program; no repeated test suite."""
import argparse,json
from pathlib import Path
from encode_only import forbid_hardware_io
from active_runtime import run_active_runtime
def main():
 a=argparse.ArgumentParser();a.add_argument('--preparation',required=True);a.add_argument('--output',required=True);x=a.parse_args()
 with forbid_hardware_io() as attempts:
  r=run_active_runtime(preparation=x.preparation,output=x.output)
  assert not attempts
 print(json.dumps(dict(passed=r['passed'],error=r['error'],hardware_control=False,actual_can_frames=0,
  existing_regression_reused=True,preparation_sha256=r['preparation_sha256'])))
 return 0 if r['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
