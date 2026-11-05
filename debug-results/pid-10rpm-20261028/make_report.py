import csv
import json
import math
import shutil
import sys
from pathlib import Path
root = Path(__file__).parent
sys.path.insert(0,str(root/'plotdeps'))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
plt.rcParams['font.sans-serif'] = ['Microsoft YaHei','DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False
all_results = json.loads((root/'analysis.json').read_text())
by_name = {r['name']:r for r in all_results}
baseline = by_name['baseline_repeat_30s']
best = by_name['p75_i1600_d0_validate_60s']
fig,axes = plt.subplots(2,2,figsize=(13,7),constrained_layout=True)
for n,result in enumerate([baseline,best]):
    rows = list(csv.DictReader((root/(result['name']+'.csv')).open()))
    c = {k:np.array([float(r[k]) for r in rows]) for k in rows[0]}
    t, v = c['host_s'],c['rpm']
    steady = t>=t[-1]/2
    result['within_1rpm_percent'] = float(np.mean(abs(v[steady]-10)<=1)*100)
    result['within_2rpm_percent'] = float(np.mean(abs(v[steady]-10)<=2)*100)
    ts=(c['tick_ms']-c['feedback_age_ms'])/1000
    ts-=ts[0]
    pos=np.r_[0,np.cumsum((np.diff(c['angle_raw'])+4096)%8192-4096)]/8192/(3591/187)
    grid=np.arange(0,ts[-1],.01)
    position=np.interp(grid,ts,pos)
    avg=(position[10:]-position[:-10])*600
    ax,cx=axes[n]
    m=t<=20
    ax.plot(t[m],v[m],lw=.7,alpha=.6,color='#6f98c4',label='C620 原始转速')
    ax.plot(grid[10:][grid[10:]<=20],avg[grid[10:]<=20],lw=1.3,color='#d27721',label='编码器 100 ms 平均（仅分析）')
    ax.axhline(10,color='#333333',ls='--',lw=1)
    ax.set(xlim=(0,20),ylim=(0,20),ylabel='输出轴 rpm',
        title=f"{'原参数' if n==0 else '推荐参数'}：P={result['kp']:g}, I={result['ki']:g}, D={result['kd']:g}\n稳态原始转速标准差 {result['std_rpm']:.2f} rpm；均速 {result['mean_rpm']:.2f} rpm")
    ax.grid(alpha=.2)
    ax.legend(fontsize=8,loc='upper right')
    cx.plot(t[m],c['command_raw'][m],lw=.6,alpha=.6,label='电流指令',color='#527cc3')
    cx.plot(t[m],c['current_raw'][m],lw=.6,alpha=.6,label='电流反馈',color='#dbab30')
    cx.set(xlim=(0,20),ylabel='电流原始值',title='电流指令与反馈')
    cx.grid(alpha=.2)
    cx.legend(fontsize=8,loc='upper right')
for ax in axes[-1]: ax.set_xlabel('使能后时间 / s（展示前 20 秒）')
fig.suptitle('M3508 + C620｜架空麦轮 10 rpm 实测｜1 ms 控制，约 100 Hz SWD 采样',fontsize=14)
fig.savefig(root/'final_comparison.png',dpi=150)
table='\n'.join(f"| {r['name']} | {r['kp']:g} / {r['ki']:g} / {r['kd']:g} | {r['mean_rpm']:.3f} | {r['std_rpm']:.3f} | {r['encoder100ms_std']:.3f} |" for r in all_results)
report=f'''# 10 rpm 速度环调试记录

2026-10-28，M3508 + C620，1 号电机，麦轮架空。以下 rpm 均为按固件 3591/187 减速比换算的输出轴转速。未测量地面负载或其他目标转速。

## 建议参数

```cpp
static PID speed_pid{{75.0f, 1600.0f, 0.0f, 3000.0f}};
```

适用于本次 `update(target_rpm, output_rpm, 0.001f)` 的实现。积分为 `integral += Ki * error * dt`，因此 Ki=1600 对应每个 1 ms 周期的系数 1.6；不能直接填入不乘 dt 的实现。

## 对照与复测

原参数 100/50/0.1 对照 30 秒，推荐参数 75/1600/0 复测 60 秒，均只统计后半段作为稳态。数据不是恒定转速保证；原始 rpm 仍有明显瞬时波动。

| 稳态指标 | 原参数对照 | 推荐参数复测 |
|---|---:|---:|
| 平均 rpm | {baseline['mean_rpm']:.3f} | {best['mean_rpm']:.3f} |
| 原始 rpm 标准差 | {baseline['std_rpm']:.3f} | {best['std_rpm']:.3f} |
| 原始 rpm 5%～95% 分位范围 | {baseline['p05_rpm']:.3f}～{baseline['p95_rpm']:.3f} | {best['p05_rpm']:.3f}～{best['p95_rpm']:.3f} |
| 原始 rpm 最小～最大 | {baseline['min_rpm']:.3f}～{baseline['max_rpm']:.3f} | {best['min_rpm']:.3f}～{best['max_rpm']:.3f} |
| 落在 9～11 rpm 的采样占比 | {baseline['within_1rpm_percent']:.1f}% | {best['within_1rpm_percent']:.1f}% |
| 落在 8～12 rpm 的采样占比 | {baseline['within_2rpm_percent']:.1f}% | {best['within_2rpm_percent']:.1f}% |
| 编码器角度推算 100 ms 平均转速标准差 | {baseline['encoder100ms_std']:.3f} | {best['encoder100ms_std']:.3f} |
| 电流反馈原始值标准差 | {baseline['current_std_raw']:.1f} | {best['current_std_raw']:.1f} |
| 结束温度 °C | {baseline['final_temperature_c']} | {best['final_temperature_c']} |

![对照曲线](final_comparison.png)

橙色编码器 100 ms 平均速度是用独立角度变化进行的离线分析，未加入控制器。控制器一直直接使用 C620 返回的转速。SWD 采样约 100 Hz，不能据此判断所有更高频率动态；平均速度由异步读取的编码器角度与毫秒时间戳计算，存在采样时序误差。频谱只用于观察，不构成精确频率测量。

## 结论与适用范围

较强积分项改善低速负载变化下的慢速起伏；过大的比例项（实测 P=400）加重高频转速和电流抖动，试验中的微分项没有改善结果。本次推荐为已测组合中的实用起点，尚未达到原始转速 10±0.5 rpm 的水平，也没有证明机械摩擦是全部波动的原因。

没有修改或烧录项目源码。参数通过 RAM 临时调整；复位会恢复源码中的 100/50/0.1 和运行限幅 3000。实验结束将 RAM 的 output_limit 置 0，并读回指令电流为 0。若要持久使用推荐值，需要复制上面的构造参数后重新编译下载。其他电机的电流槽始终由现有固件填 0。

## 全部完整试验

每组记录均在试验完成后置零电流；试验期间输出限幅为原始值 ±3000。

| 试验名 | P / I / D | 均速 rpm | 原始 rpm 标准差 | 编码器 100 ms 标准差 |
|---|---|---:|---:|---:|
{table}

## 文件与复现

- 每个 CSV：主机时间、MCU 时间、原始转子 rpm、输出轴 rpm、指令电流、反馈电流、编码器角度、温度、反馈年龄和积分状态。
- results.jsonl：各组试验统计；analysis.json：包括分位值和编码器平均速度统计。
- original.json：最初读取的参数和 ELF 路径；固件 SHA256 为 6ec01017c61773ac75de572425817659eba5497863f8a6d2c60355238788f2e5。
- pid_probe.py：本次使用的有界 RAM 调参脚本，已核对 PID 对象和电机对象布局。脚本停止/异常时尝试置零；若探针通信失败则不能保证写入成功，需要现场断电处理。
- 期间发生一次 SWD 连接中断；重新插线后改用 pyOCD Python API 直接 attach，未执行复位或烧录。中断前完整试验保留，中断时未开始的新试验未计入统计。
'''
(root/'report.md').write_text(report,encoding='utf-8')
(root/'final_metrics.json').write_text(json.dumps({'baseline':baseline,'recommended':best},indent=2))
emit={"baseline":{k:baseline[k] for k in ['mean_rpm','std_rpm','encoder100ms_std']},
      "recommended":{k:best[k] for k in ['mean_rpm','std_rpm','p05_rpm','p95_rpm','min_rpm','max_rpm','encoder100ms_std','within_1rpm_percent','within_2rpm_percent']}}
print(json.dumps(emit))
