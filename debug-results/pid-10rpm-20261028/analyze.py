import csv
import json
import sys
from pathlib import Path
root = Path(__file__).parent
sys.path.insert(0, str(root / 'plotdeps'))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

results = [json.loads(line) for line in (root/'results.jsonl').read_text().splitlines()]
analysis = []
fig, axes = plt.subplots(len(results), 2, figsize=(13, max(4, len(results)*2.5)), squeeze=False)
for (ax, cx), result in zip(axes, results):
    rows = list(csv.DictReader((root/(result['name']+'.csv')).open()))
    columns = {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}
    t, v = columns['host_s'], columns['rpm']
    steady = t >= t[-1]/2
    ts = (columns['tick_ms'] - columns['feedback_age_ms'])/1000
    ts -= ts[0]
    angle = columns['angle_raw']
    delta = (np.diff(angle)+4096)%8192-4096
    pos = np.r_[0,np.cumsum(delta)] /8192 /(3591/187)
    # Independent encoder-derived average speed over 100 ms, using sampled angles.
    grid = np.arange(max(0,ts[0]),ts[-1],.01)
    pos_uniform = np.interp(grid,ts,pos)
    angle_speed = (pos_uniform[10:]-pos_uniform[:-10]) * 600
    grid = grid[10:]
    s = angle_speed[grid >= grid[-1]/2]
    freq = np.fft.rfftfreq(sum(steady), np.median(np.diff(t)))
    power = abs(np.fft.rfft(v[steady]-np.mean(v[steady])))**2
    valid = freq > .3
    peak_hz = float(freq[valid][np.argmax(power[valid])])
    a = dict(result)
    a.update(p05_rpm=float(np.quantile(v[steady],.05)),p95_rpm=float(np.quantile(v[steady],.95)),
             encoder100ms_mean=float(np.mean(s)),encoder100ms_std=float(np.std(s)),
             encoder100ms_min=float(np.min(s)),encoder100ms_max=float(np.max(s)),
             dominant_speed_hz=peak_hz, max_sample_gap_ms=float(np.max(np.diff(t))*1000))
    analysis.append(a)
    ax.plot(t,v,color='#6598c9',lw=.6,alpha=.65,label='C620 RPM (raw)')
    ax.plot(grid,angle_speed,color='#d06b14',lw=1.2,label='encoder / 100 ms')
    ax.axhline(10,color='black',lw=.8,ls='--',label='target')
    ax.set(title=f"Kp {result['kp']:g}, Ki {result['ki']:g}, Kd {result['kd']:g} | RMS error {result['rmse_rpm']:.2f} rpm",ylabel='Output shaft rpm',ylim=(0,20))
    ax.grid(alpha=.2)
    if result is results[0]: ax.legend(fontsize=8,loc='upper right')
    cx.plot(t,columns['command_raw'],lw=.6,color='#4167b2',alpha=.65,label='command')
    cx.plot(t,columns['current_raw'],lw=.5,color='#d59c16',alpha=.65,label='feedback')
    cx.set(title=f"Current raw | std {result['current_std_raw']:.0f} | temperature {result['final_temperature_c']} C",ylabel='Current (raw units)')
    cx.grid(alpha=.2)
    if result is results[0]: cx.legend(fontsize=8,loc='upper right')
axes[-1,0].set_xlabel('Seconds after enable')
axes[-1,1].set_xlabel('Seconds after enable')
fig.suptitle('M3508 + C620 | suspended mecanum wheel | 10 rpm | 1 ms control | SWD capture ~100 Hz')
fig.tight_layout()
fig.savefig(root/'comparison.png',dpi=150)
(root/'analysis.json').write_text(json.dumps(analysis,indent=2))
for a in analysis:
    print(json.dumps({k:a[k] for k in ['name','std_rpm','p05_rpm','p95_rpm','encoder100ms_std','encoder100ms_min','encoder100ms_max','dominant_speed_hz','max_sample_gap_ms']}))
