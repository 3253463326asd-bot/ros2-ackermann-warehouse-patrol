"""Reconcile the observed patrol with independent Fortress poses. No driving authority."""
from collections import Counter
import csv
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import numpy as np
from validate_stage_3 import WS, ground_truth, wrapped


def assess(folder):
    out = Path(tempfile.mkdtemp(prefix='assessment_',dir=folder))
    os.environ['MPLCONFIGDIR'] = str(out/'matplotlib')
    os.environ['MPLBACKEND'] = 'Agg'
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Circle
    layout = json.loads((folder/'layout.json' if (folder/'layout.json').exists() else WS/'maps/warehouse.json').read_text())
    goals = layout['stations']
    events = [json.loads(line) for line in (folder/'events.jsonl').read_text().splitlines()]
    rows = list(csv.DictReader((folder/'drive.csv').open()))
    def column(key):
        return np.array([float(r[key] or 'nan') for r in rows])
    truth = np.asarray(ground_truth(folder))
    if not rows or len(truth)<2:
        raise RuntimeError('Missing drive or world data')
    t,x,y,yaw = truth.T
    ts = column('t')
    nearest = np.searchsorted(t,ts).clip(1,len(t)-1)
    nearest -= (np.abs(t[nearest-1]-ts)<np.abs(t[nearest]-ts)).astype(int)
    err = np.hypot(x[nearest]-column('x'), y[nearest]-column('y'))
    speed = column('speed')
    report = []
    for event in events:
        if event['mode']!='ARRIVED':
            continue
        name,gx,gy,heading = next(g for g in goals if g[0]==event['goal'])
        i = np.argmin(abs(t-event['t']))
        j = np.argmin(abs(ts-event['t']))
        report.append(dict(goal=name, t=float(t[i]), sync_s=abs(t[i]-event['t']),
             error_m=math.hypot(x[i]-gx,y[i]-gy),yaw_error_rad=abs(wrapped(yaw[i]-heading)),
             speed_mps=float(speed[j]), speed_sync_s=abs(ts[j]-event['t'])))
    fig = plt.figure(figsize=(13,8.2),layout='constrained',facecolor='#f5f8fa')
    gs = fig.add_gridspec(3,2,width_ratios=[1.45,1.])
    ax = fig.add_subplot(gs[:,0])
    charts = [fig.add_subplot(gs[j,1]) for j in range(3)]
    ax.set_aspect('equal')
    ax.set(xlim=(-5,15),ylim=(-3,12),xlabel='World X  (m)',ylabel='World Y  (m)')
    ax.set_title('Warehouse   /   rear axle trajectory',loc='left',weight='bold')
    cx,cy = x+.325*np.cos(yaw),y+.325*np.sin(yaw)
    gap = np.full_like(x,np.inf)
    for box in layout['boxes']:
        px,py,_ = box['center']
        w,h,_ = box['size']
        d = np.hypot(np.maximum(abs(cx-px)-w/2,0),np.maximum(abs(cy-py)-h/2,0))
        gap = np.minimum(gap,d-.62)
        col = '#c58c50' if box['name'].startswith('crate') else '#485e70'
        ax.add_patch(Rectangle((px-w/2,py-h/2),w,h,color=col))
    moving = {a['name']:[] for a in layout['actors']}
    with (folder/'world.jsonl').open() as stream:
        for line in stream:
            if not line.startswith('{') or not line.endswith('\n'):
                continue
            for model in json.loads(line)['pose']:
                if model['name'] in moving:
                    pos = model['position']
                    moving[model['name']].append((pos.get('x',0.),pos.get('y',0.)))
    actor_metrics = {}
    for actor in layout['actors']:
        name = actor['name']
        if len(moving[name])==len(t):
            mx,my = np.asarray(moving[name]).T
            delta = np.hypot(cx-mx,cy-my)-actor['radius']-.62
            idx = int(delta.argmin())
            actor_metrics[name] = dict(min_circle_gap_m=float(delta[idx]), t=float(t[idx]),
                 start_error_m=math.dist((mx[0],my[0]),actor['center'][:2]),
                 end_error_m=math.dist((mx[-1],my[-1]),actor['end']))
        a,b = actor['center'][:2],actor['end']
        ax.annotate('',xy=b,xytext=a,arrowprops=dict(arrowstyle='->',color='#d57546',lw=1.6))
        ax.add_patch(Circle(b,actor['radius'],color='#e59868',alpha=.65))
    for name,px,py,_ in goals:
        ax.text(px,py+.45,name,ha='center',weight='bold',color='#165358',
                bbox=dict(facecolor='#d1f7ee',edgecolor='none',pad=1.6))
        ax.scatter([px],[py],color='#078d7d',s=33)
    ax.plot(x,y,color='#0a8a7c',lw=2.4,label='Gazebo')
    ax.plot(column('x'),column('y'),color='#153ca2',ls='--',lw=1,label='Estimated')
    ax.legend(loc='lower right')
    charts[0].plot(ts,column('request'),color='#697e92',label='Nav2',lw=1.5)
    charts[0].plot(ts,column('filtered'),color='#ea7239',label='After QP',lw=1.2)
    charts[0].plot(ts,speed,color='#0a8a7c',label='Measured',lw=1)
    charts[0].legend(ncol=3,fontsize=8,loc='lower center')
    charts[1].plot(ts,column('gap'),color='#00847b',lw=1.4)
    charts[1].axhline(0,color='#d04a30',lw=1)
    charts[2].plot(ts,err,color='#254892',lw=1.3)
    for chart,title in zip(charts,['Speed  (m/s)','LiDAR guard margin  (m)','Position error  (m)']):
        chart.set_title(title,loc='left',weight='bold')
        chart.grid(color='#d7dee5',lw=.6)
        for a in report:
            chart.axvline(a['t'],color='#718393',ls=':',lw=.7)
    charts[2].set_xlabel('Simulation time  (s)')
    fig.savefig(out/'trajectory.png',dpi=145)
    plt.close(fig)
    result = dict(run=folder.name, terminal=events[-1]['mode'], stations=report,
          elapsed_sim_s=t[-1]-t[0], path_length_m=np.hypot(np.diff(x),np.diff(y)).sum(),
          initial_xy_m=[x[0],y[0]], final_xy_m=[x[-1],y[-1]], max_world_dt=np.diff(t).max(),
          max_sync_s=abs(t[nearest]-ts).max(), position_rmse_m=np.sqrt(np.mean(err**2)),
          max_position_error_m=err.max(), static_circle_clearance_m=gap.min(),
          lidar_guard_min_m=float(np.nanmin(column('gap'))), peak_speed_mps=abs(speed).max(),
          qp_samples=Counter(r['cbf'] for r in rows),
          brake_reasons=Counter(e['detail'] for e in events if e['mode']=='BRAKE'),
          retries=sum(e['mode']=='RETRY' for e in events))
    result['observed_actors'] = actor_metrics
    result['actor_check'] = (len(actor_metrics)==len(layout['actors']) and all(
        m['min_circle_gap_m']>.05 and m['start_error_m']<.01 and m['end_error_m']<.01
        for m in actor_metrics.values()))
    result['route_pass'] = bool([a['goal'] for a in report]==[g[0] for g in goals]
        and all(a['error_m']<=.30 and a['yaw_error_rad']<=.45 and abs(a['speed_mps'])<=.015
                and a['speed_sync_s']<.15 and a['sync_s']<.1 for a in report)
        and result['terminal']=='DOCKED' and result['max_world_dt']<.25 and gap.min()>.05
        and math.hypot(x[0],y[0])<.05 and result['max_sync_s']<.20)
    result['acceptance'] = result['actor_check'] and result['route_pass']
    with (out/'report.json').open('x') as stream:
        json.dump(result,stream,indent=2,allow_nan=False)
    print(out, json.dumps(result,indent=2))
    return result['acceptance']


if __name__=='__main__':
    sys.exit(0 if assess(Path(sys.argv[1]).resolve()) else 1)
