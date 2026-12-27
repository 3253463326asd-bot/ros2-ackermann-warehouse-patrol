"""Export focused event plots for an independently recorded warehouse run."""
import csv
import json
import math
import os
from pathlib import Path
import sys
import tempfile

import numpy as np


def explain(run):
    out = Path(tempfile.mkdtemp(prefix='decisions_',dir=run))
    os.environ['MPLCONFIGDIR'] = str(out/'matplotlib')
    os.environ['MPLBACKEND'] = 'Agg'
    from matplotlib import pyplot as plt
    from matplotlib.patches import Circle

    def records(name):
        with (run/name).open() as stream:
            for line in stream:
                if line.startswith(('{','[')) and line.endswith('\n'):
                    yield json.loads(line)
    events = list(records('events.jsonl'))
    plans = list(records('plans.jsonl'))
    scene = json.loads((run/'layout.json').read_text())
    with (run/'drive.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    def col(key):
        return np.asarray([float(r[key] or 'nan') for r in rows])
    t = col('t')
    world = []
    for message in records('world.jsonl'):
        models = {p['name']:p for p in message['pose']}
        robot = models['inspection_vehicle']
        stamp = message['header']['stamp']
        point = robot['position']
        q = robot['orientation']
        yaw = 2*math.atan2(q.get('z',0),q.get('w',1))
        x,y = point.get('x',0.),point.get('y',0.)
        cx,cy = x+.325*math.cos(yaw),y+.325*math.sin(yaw)
        gaps = []
        for actor in scene['actors']:
            pos = models[actor['name']]['position']
            gaps.append(math.hypot(cx-pos.get('x',0.),cy-pos.get('y',0.))-.62-actor['radius'])
        world.append([int(stamp.get('sec',0))+1e-9*int(stamp.get('nsec',0)),x,y,*gaps])
    world = np.array(world)
    fig, axes = plt.subplots(2,2,figsize=(13,7.3),layout='constrained',
                             gridspec_kw={'height_ratios':[1.2,1.]})
    for j,key in enumerate(('cart_a','cart_b')):
        event = next(e for e in events if e['detail']==key)
        when = event['t']
        ax = axes[0,j]
        scope = (t>=when-1)&(t<when+8)
        for name,color,title in [('request','#2f5577','Request'),('filtered','#da672b','Safety output'),
                                 ('speed','#008777','Feedback')]:
            ax.plot(t[scope],col(name)[scope],lw=2,color=color,label=title)
        marked = scope & np.array([r['cbf']=='infeasible' for r in rows])
        ax.scatter(t[marked],col('filtered')[marked],s=24,c='#b22739',zorder=5,label='QP infeasible')
        for e in events:
            if e['mode']=='BRAKE' and when<=e['t']<when+8:
                ax.axvline(e['t'],ls='--',color='#566370')
                ax.text(e['t']+.08,.11,'Action end',fontsize=9)
        ax.set_title(f'{j+1}   /   Crossing near '+event['goal'],loc='left',weight='bold')
        ax.set(xlabel='Simulation time (s)',ylabel='Speed (m/s)',ylim=(-.03,.24))
        ax.grid(alpha=.24)
        ax.legend(fontsize=8,ncol=4,loc='upper left')
    ax=axes[1,0]
    first = next(e['t'] for e in events if e['detail']=='cart_a')
    scope = (world[:,0]>first-1)&(world[:,0]<first+8)
    ax.plot(world[scope,0],world[scope,3],color='#007969',lw=2,label='Circle to cart A')
    ax.axhline(.05,color='#b22739',ls='--',label='0.05 m acceptance limit')
    ax.set(xlabel='Simulation time (s)',ylabel='Clearance (m)')
    ax.set_title('3   /   Independent world measurements',loc='left',weight='bold')
    ax.grid(alpha=.24)
    ax.legend(fontsize=9)
    ax=axes[1,1]
    paths = [p for p in plans if p[1]==4]
    for i,p in enumerate(paths):
        ax.plot(*zip(*p[2]),lw=1.9,ls='--',label=f'Plan {i+1}  ({p[0]:.1f} s)')
    start = next(e['t'] for e in events if e['goal']=='E')
    end = next(e['t'] for e in events if e['goal']=='E' and e['mode']=='ARRIVED')
    section = world[(world[:,0]>=start)&(world[:,0]<=end)]
    ax.plot(section[:,1],section[:,2],color='#007969',label='Rear axle',lw=2.5)
    block = scene['actors'][2]
    ax.add_patch(Circle(block['end'],block['radius'],fc='#ef9064',ec='#b64b36'))
    ax.set_aspect('equal')
    ax.set(xlim=(.6,10.5),ylim=(6.7,10.6),xlabel='World X (m)',ylabel='World Y (m)')
    ax.set_title('4   /   D to E   |   Route around roadblock',loc='left',weight='bold')
    ax.legend(fontsize=8,loc='upper left',ncol=3)
    ax.grid(alpha=.24)
    fig.savefig(out/'decisions.png',dpi=145)
    plt.close(fig)
    print(out)


if __name__=='__main__':
    explain(Path(sys.argv[1]).resolve())
