"""Keep only the four model poses needed by the evaluator, never publish to ROS."""
import json
import subprocess
import sys

NAMES = {'inspection_vehicle','cart_a','cart_b','roadblock'}
with subprocess.Popen(['ign','topic','-e','--json-output','-t','/world/flat_test/pose/info'],
                      stdout=subprocess.PIPE) as source:
    try:
        for line in source.stdout:
            if not line.startswith(b'{'):
                continue
            sample = json.loads(line)
            poses = [p for p in sample.get('pose',[]) if p['name'] in NAMES]
            if {p['name'] for p in poses} == NAMES:
                print(json.dumps({'header':sample['header'],'pose':poses},separators=(',',':')), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        if source.poll() is None:
            source.terminate()
            try:
                source.wait(timeout=3)
            except subprocess.TimeoutExpired:
                source.kill()
