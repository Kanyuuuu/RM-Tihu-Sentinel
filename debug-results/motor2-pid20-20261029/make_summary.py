import csv,json,sys
from pathlib import Path
root=Path(__file__).parent
sys.path.insert(0,str(root.parents[1]/'build/pid_10rpm_20261028/plotdeps'))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
plt.rcParams['font.sans-serif']=['Microsoft YaHei','DejaVu Sans']
plt.rcParams['axes.unicode_minus']=False

def read(name):
    rows=list(csv.DictReader((root/(name+'.csv')).open()))
    return {k:np.array([float(r[k]) for r in rows]) for k in rows[0]}

stats=json.loads((root/'tuning_analysis.json').read_text())
baseline=stats[0]
best=next(s for s in stats if s['name']=='validate_p250_i1600_60s')
fig,axes=plt.subplots(2,2,figsize=(13,7),constrained_layout=True)
for n,s in enumerate([baseline,best]):
    c=read(s['name']);m=(c['host_read_s']>=5)&(c['host_read_s']<=20)
    t=c['host_read_s'][m]-5
    ax,cx=axes[n]
    ax.plot(t,c['output_rpm'][m],lw=.7,color='#4c81bc')
    ax.axhline(20,color='black',ls='--',lw=1)
    ax.set(xlim=(0,15),ylim=(0,35),ylabel='减速箱输出轴 rpm',
        title=f"{'原参数' if n==0 else '推荐参数'} P={s['kp']:g}, I={s['ki']:g}, D={s['kd']:g}\n标准差 {s['std_rpm']:.2f} rpm，偏差>5 rpm 占 {s['outside_5rpm_percent']:.2f}%")
    cx.plot(t,c['command_raw'][m],lw=.7,color='#4c81bc',alpha=.7,label='电流指令')
    cx.plot(t,c['current_raw'][m],lw=.6,color='#d6a636',alpha=.7,label='电流反馈')
    cx.set(xlim=(0,15),ylim=(-1000,3200),ylabel='电流原始值',title='电流指令与反馈（相同纵轴）')
    for a in (ax,cx):a.grid(alpha=.2)
    cx.legend(fontsize=8)
for a in axes[-1]:a.set_xlabel('稳态片段时间 / s')
fig.suptitle('2号 M3508｜完整同步带＋双万向节传动｜20 rpm 设定｜1 ms PID，串口约200 Hz')
fig.savefig(root/'pid_comparison.png',dpi=150)

c=read(best['name']);j=int(np.argmin(c['output_rpm']));event_time=c['host_read_s'][j]
m=abs(c['host_read_s']-event_time)<.25
fig,axes=plt.subplots(2,1,figsize=(10,6),sharex=True,constrained_layout=True)
t=(c['host_read_s'][m]-event_time)*1000
axes[0].plot(t,c['output_rpm'][m],marker='.',lw=1,color='#4c81bc')
axes[0].axhline(20,color='black',ls='--',lw=1)
axes[0].set(ylabel='减速箱输出轴 rpm',title='60秒复测中最深一次降速：保留异常样本，不做剔除')
axes[1].plot(t,c['command_raw'][m],marker='.',label='指令',color='#4c81bc')
axes[1].plot(t,c['current_raw'][m],marker='.',label='反馈',color='#d6a636')
axes[1].axhline(3000,color='red',ls='--',lw=1,label='既有输出限幅')
axes[1].set(ylabel='电流原始值',xlabel='距最低转速时刻 / ms')
axes[1].legend()
for ax in axes:ax.grid(alpha=.2)
fig.savefig(root/'deep_dip.png',dpi=150)

# Original periodicity comes from the capture taken before any PID gain changes.
c0=read('motor2_20rpm');t0=c0['nominal_s'];y=c0['current_raw']-np.mean(c0['current_raw'])
frequencies=np.linspace(.42,.48,1201)
power=np.array([abs(np.sum(y*np.hanning(len(y))*np.exp(-2j*np.pi*f*t0)))**2 for f in frequencies])
f0=float(frequencies[np.argmax(power)])
sw=read('motor2_swd');ts=sw['host_abs_s']-sw['host_abs_s'][0]
pos=np.r_[0,np.cumsum((np.diff(sw['angle_raw'])+4096)%8192-4096)]/8192/(3591/187)
orders=np.linspace(1.25,1.4,601);ys=sw['current_raw']-np.mean(sw['current_raw'])
sp=np.array([abs(np.sum(ys*np.exp(-2j*np.pi*q*pos)))**2 for q in orders])
order=float(orders[np.argmax(sp)])
period={'serial_base_frequency_hz':f0,'serial_base_period_s':1/f0,
        'swd_current_order_per_reducer_output_rev':order,'reducer_output_turns_per_repeat':1/order,
        'note':'Motor gearbox output axis, NOT final wheel axis. Only one target speed was tested; does not uniquely identify a faulty part.'}
(root/'period_analysis.json').write_text(json.dumps(period,indent=2))
fig,axes=plt.subplots(2,1,figsize=(12,6),sharex=True,constrained_layout=True)
m=t0<20
axes[0].plot(t0[m],c0['output_rpm'][m],lw=.7,color='#4c81bc')
axes[0].axhline(20,color='black',ls='--',lw=1)
axes[0].set(ylabel='减速箱输出轴 rpm',title=f'未调参前的串口记录｜成组重复约 {1/f0:.2f} s（约 {f0:.3f} Hz）')
axes[1].plot(t0[m],c0['current_raw'][m],lw=.7,color='#d6a636')
axes[1].set(ylabel='反馈电流原始值',xlabel='采样时间 / s')
for ax in axes:ax.grid(alpha=.2)
fig.savefig(root/'periodic_spikes.png',dpi=150)

stopped=read('after_tuning_stop');last=stopped['host_read_s']>2
stop={'last_second_command_min':float(min(stopped['command_raw'][last])),
      'last_second_command_max':float(max(stopped['command_raw'][last])),
      'last_second_rpm_min':float(min(stopped['output_rpm'][last])),
      'last_second_rpm_max':float(max(stopped['output_rpm'][last])),
      'ram_pid':[250,1600,0,0],'note':'RAM output_limit=0 for stopping; source limit remains 3000; target constant remains 20.'}
assert all(stop[k]==0 for k in ['last_second_command_min','last_second_command_max','last_second_rpm_min','last_second_rpm_max'])
(root/'confirmed_stop.json').write_text(json.dumps(stop,indent=2))

table='\n'.join(f"| {s['name']} | {s['kp']:g}/{s['ki']:g}/{s['kd']:g} | {s['std_rpm']:.3f} | {s['outside_5rpm_percent']:.3f}% | {s['current_std_raw']:.1f} |" for s in stats)
report=f'''# 2号 M3508：周期突刺分析与20 rpm PID实测整定

日期：2026-10-29。使用当前完整传动：M3508减速箱输出轴 → 大同步带轮 → 同步带 → 小同步带轮 → 两处十字万向节 → 麦轮；麦轮架空。齿数、两处实际夹角与叉头相位未知。

## 本次建议

```cpp
static PID speed_pid{{250.0f, 1600.0f, 0.0f, 3000.0f}};
```

适用于现有 `PID::update(target, feedback, 0.001f)`，积分乘dt，反馈单位为 **电机减速箱输出轴rpm**，输出为C620电流指令原始值。Ki1600对应1ms周期中1.6的离散积分系数。本次没有修改项目源码、烧录或改变20rpm目标；只对RAM参数做实验。

这组参数有改善，但没有消除全部突刺，不能称为已达到完全稳定。

## 对照结果

每组排除前5个主机秒，避免串口刚清空后仍到达的USB积压帧及参数切换过程。各组数据约200Hz。第一次25秒实验获得5071帧，包含起始约0.36秒USB积压；因此按主机时间排除开头，而不把首批积压帧当作新参数响应。

| 指标 | 原参数75/1600/0 | 推荐参数250/1600/0，60秒复测 |
|---|---:|---:|
| 均速rpm | {baseline['mean_rpm']:.3f} | {best['mean_rpm']:.3f} |
| 原始转速标准差rpm | {baseline['std_rpm']:.3f} | {best['std_rpm']:.3f} |
| 偏差超过5rpm的采样占比 | {baseline['outside_5rpm_percent']:.3f}% | {best['outside_5rpm_percent']:.3f}% |
| 1%～99%分位范围rpm | {baseline['p01_rpm']:.2f}～{baseline['p99_rpm']:.2f} | {best['p01_rpm']:.2f}～{best['p99_rpm']:.2f} |
| 最小～最大rpm（异常不剔除） | {baseline['min_rpm']:.2f}～{baseline['max_rpm']:.2f} | {best['min_rpm']:.2f}～{best['max_rpm']:.2f} |
| 电流反馈原始值标准差 | {baseline['current_std_raw']:.1f} | {best['current_std_raw']:.1f} |
| 结束温度°C | {baseline['temperature_c']:.0f} | {best['temperature_c']:.0f} |

![前后对照](pid_comparison.png)

Kp从75提高到200～250有效缩短大偏差的持续时间；Kp400引入更大电流抖动及少量输出饱和。Ki800、2400和Kd0.125没有优于250/1600/0。Kp200的电流反馈抖动更小，是偏重电流平顺性时的另一候选；本次以突刺抑制为主要目标，选择250。

## 必须保留的异常

60秒复测约第{event_time:.3f}秒出现一次深跌，最低{best['min_rpm']:.2f}rpm；串口采样显示约25ms期间电流指令达到3000限幅。反馈电流在其中一段明显低于指令，随后升高。单凭该记录无法判定是负载、CAN发送、反馈时序、电调响应或传感器造成，不能直接宣称传动或电调损坏。该段已全部纳入统计。

![深跌细节](deep_dip.png)

这次事件说明不能用均速接近20rpm来宣布调试完成，也不能仅继续加大Kp：限幅期间再增加P项不会增加实际指令。本次没有擅自提高原有3000限幅。

## 主周期分析

调参前单独串口采集60秒，共12000个有效JustFloat帧，未发现帧结构及转子/输出轴转速通道比例一致性错误；这不是带CRC的数据完整性证明。

- 主成组重复频率约{f0:.3f}Hz，对应约{1/f0:.2f}s。尖脉冲包含多个高次谐波，不能把频谱中较强的约2.23Hz分量直接当作主重复频率。
- 另以pyOCD attach读取40秒转子角度，共3998次采样；芯片前后均为RUNNING，RAM参数保持75/1600/0/3000，无halt、resume、复位或烧录。
- 按代码减速比3591/187换算，重复间隔约为减速箱输出轴{1/order:.3f}圈，接近3圈4组突刺。它不是麦轮的3/4圈，后级带轮比未知。
- 这是单一20rpm目标下的周期相关性，尚不足以区分所有机械周期扰动、测速误差和闭环动态，更不能定位具体齿轮。

![周期记录](periodic_spikes.png)

## 反馈位置与万向节

本程序只测电机转子，再按减速比换算减速箱输出轴速度。大轮主动、小轮从动会增速，最终麦轮速度还受带轮比及万向节运动学影响。此前把此数值直接称为“轮速”的口径应修正。

带夹角的单十字万向节存在每转两次的速度变化；双关节需要适当叉头相位、工作夹角和空间布置才能抵消最终输出的速度变化，中间轴仍可能变速。依据：[Belden制造商相位与布置说明](https://www.beldenuniversal.com/knowledge/technical-information/universal-joint-phasing)。当前按大轮主动、小轮从动推算，简单万向节二阶波动周期应短于约1.5秒，因此约2.2秒主周期不能直接归因于该单一机制。

## 全部参数试验

| 试验 | P/I/D | 转速标准差rpm | 偏差>5rpm占比 | 电流反馈原始值标准差 |
|---|---|---:|---:|---:|
{table}

## 停机和文件

实验结束后把RAM中的output_limit置0，随后串口连续1秒确认指令电流0、转速0。串口和探针均已释放。目标常量仍为20rpm，源码参数仍为75/1600/0/3000；复位会按源码重新运行。若要保留建议参数，需在源码复制构造参数后重新编译下载。

- `tuning_analysis.json`：按主机时间排除起始5秒后的最终统计；`tuning_results.jsonl`为实验现场快速统计，两者开头排除口径有细微区别。
- `validate_p250_i1600_60s.csv`：推荐参数60秒复测的全部原始串口数据。
- `motor2_20rpm.bin/csv`：调参前60秒原始数据；`motor2_serial_with_swd.csv`及`motor2_swd.csv`为同步采集数据。
- `confirmed_stop.json`与`after_tuning_stop.csv`：停机后的读回确认。
- `.py`文件为本次实验脚本存档，依赖项目build目录中的pyserial、pyOCD、pyelftools、numpy和绘图库环境，不能脱离本次已确认的硬件、固件布局和现场条件直接复用。
'''
(root/'report.md').write_text(report,encoding='utf-8')
(root/'final_metrics.json').write_text(json.dumps({'baseline':baseline,'recommended':best,'period':period,'stop':stop},indent=2))
print(json.dumps({'recommended':[250,1600,0,3000],'mean_rpm':best['mean_rpm'],'std_rpm':best['std_rpm'],
                  'outside5_percent':best['outside_5rpm_percent'],'baseline_outside5_percent':baseline['outside_5rpm_percent'],
                  'base_period_s':1/f0,'output_turns_per_repeat':1/order,'stopped':True}))
