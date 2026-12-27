"""Generate a self-contained review page using only recorded measurements."""
import csv
import json
import math
from pathlib import Path
import sys
import tempfile


def export(run):
    scene = json.loads((run/'layout.json').read_text())
    def logs(name):
        with (run/name).open() as f:
            for line in f:
                if line.startswith(('{','[')) and line.endswith('\n'):
                    yield json.loads(line)
    events = list(logs('events.jsonl'))
    plans = list(logs('plans.jsonl'))
    names = ['inspection_vehicle'] + [a['name'] for a in scene['actors']]
    def poses():
        for m in logs('world.jsonl'):
            by_name = {p['name']:p for p in m['pose']}
            stamp = m['header']['stamp']
            t = int(stamp.get('sec',0))+1.e-9*int(stamp.get('nsec',0))
            xy = []
            for name in names:
                p = by_name[name]['position']
                xy.extend([round(p.get(key,0.),4) for key in ('x','y')])
            q = by_name[names[0]]['orientation']
            yield t,xy,round(2*math.atan2(q.get('z',0.),q.get('w',1.)),4)
    stream = poses()
    before = after = next(stream)
    rows = []
    with (run/'drive.csv').open() as f:
        for d in csv.DictReader(f):
            t = float(d['t'])
            while after[0]<t:
                before = after
                after = next(stream,None)
                if after is None:
                    after = before
                    break
            sample = min((before,after),key=lambda p:abs(p[0]-t))
            if abs(t-sample[0])>.15:
                raise ValueError('Missing pose at '+str(t))
            values = [round(float(d[k]),4) if d[k] else None
                      for k in ('request','filtered','speed','steer','gap')]
            rows.append([round(t,3),int(d['leg']),d['mode'],sample[1],sample[2],
                         *values,d['cbf'],d['gate']])
    if not rows:
        raise ValueError('Missing telemetry')
    bundle = dict(name=run.name,scene=scene,events=events,plans=plans,rows=rows)
    template = Path(__file__).with_name('patrol_replay.html').read_text()
    page = template.replace('/*DATA*/',json.dumps(bundle,separators=(',',':'),allow_nan=False)
                            .replace('<',r'\u003c'))
    out = Path(tempfile.mkdtemp(prefix='replay_',dir=run))/'patrol.html'
    with out.open('x') as f:
        f.write(page)
    print(out,len(rows),'frames')


if __name__=='__main__':
    export(Path(sys.argv[1]).resolve())
