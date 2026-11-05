import csv,json,sys
from pathlib import Path
root=Path(__file__).parent
sys.path.insert(0,str(root.parent/'pid_10rpm_20261028'/'plotdeps'))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
plt.rcParams['font.sans-serif']=['Microsoft YaHei','DejaVu Sans']
plt.rcParams['axes.unicode_minus']=False
results=[json.loads(x) for x in (root/'tuning_results.jsonl').read_text().splitlines()]
details=[]
for result in results:
    rows=list(csv.DictReader((root/(result['name']+'.csv')).open()))
    c={k:np.array([float(r[k]) for r in rows]) for k in rows[0]}
    # Drop the first 5 host seconds, including all USB receive backlog and gain transition.
    use=c['host_read_s']>=5
    v=c['output_rpm'][use];e=v-20
    stats=dict(result)
    stats.update(samples_steady=int(sum(use)),mean_rpm=float(np.mean(v)),std_rpm=float(np.std(v)),
                 rmse_rpm=float(np.sqrt(np.mean(e**2))),min_rpm=float(min(v)),max_rpm=float(max(v)),
                 p01_rpm=float(np.quantile(v,.01)),p99_rpm=float(np.quantile(v,.99)),
                 outside_3rpm_percent=float(np.mean(abs(e)>3)*100),outside_5rpm_percent=float(np.mean(abs(e)>5)*100),
                 current_std_raw=float(np.std(c['current_raw'][use])),command_std_raw=float(np.std(c['command_raw'][use])),
                 mean_current_raw=float(np.mean(c['current_raw'][use])),
                 saturation_percent=float(np.mean(abs(c['command_raw'][use])>=2999)*100))
    details.append(stats)
(root/'tuning_analysis.json').write_text(json.dumps(details,indent=2))
fig,axes=plt.subplots(len(details),2,figsize=(13,max(4,len(details)*2.1)),squeeze=False,constrained_layout=True)
for (ax,cx),stats in zip(axes,details):
    rows=list(csv.DictReader((root/(stats['name']+'.csv')).open()))
    c={k:np.array([float(r[k]) for r in rows]) for k in rows[0]}
    use=(c['host_read_s']>=5)&(c['host_read_s']<=20)
    t=c['host_read_s'][use]-5
    ax.plot(t,c['output_rpm'][use],lw=.6,color='#4c81bc')
    ax.axhline(20,color='black',ls='--',lw=.8)
    ax.set(xlim=(0,15),ylim=(5,35),ylabel='减速箱输出轴 rpm',
        title=f"P={stats['kp']:g}, I={stats['ki']:g}, D={stats['kd']:g}；标准差 {stats['std_rpm']:.2f} rpm，偏差>5 rpm 占 {stats['outside_5rpm_percent']:.2f}%")
    cx.plot(t,c['command_raw'][use],lw=.6,color='#4c81bc',alpha=.7,label='指令')
    cx.plot(t,c['current_raw'][use],lw=.5,color='#d7a338',alpha=.7,label='反馈')
    cx.set(xlim=(0,15),ylabel='电流原始值',title=f"电流反馈标准差 {stats['current_std_raw']:.0f}；限幅占比 {stats['saturation_percent']:.2f}%")
    for a in (ax,cx):a.grid(alpha=.2)
    if stats is details[0]:cx.legend(fontsize=8)
axes[-1,0].set_xlabel('稳态片段时间 / s')
axes[-1,1].set_xlabel('稳态片段时间 / s')
fig.suptitle('2号 M3508｜同步带＋双十字万向节＋架空麦轮｜20 rpm｜1 ms PI｜串口约200 Hz')
fig.savefig(root/'tuning_all.png',dpi=130)
for s in details:
    print(json.dumps({k:s[k] for k in ['name','std_rpm','min_rpm','max_rpm','outside_5rpm_percent','current_std_raw']}))
