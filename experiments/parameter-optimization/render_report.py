"""Render the actual validation output; does not recalculate or replace results."""
import json
import os
os.environ.setdefault('MPLCONFIGDIR','/tmp/arm-optimization-matplotlib')
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'artifacts/parameter-optimization-validation'
r=json.loads((OUT/'result.json').read_text())
rec=r['stable_recommendation']
def fmt(v):
    return '—' if v is None else f'{v:.4f}'
def line(name,row):
    if not row:return f'| {name} | 未找到 | — | — | — | — |'
    return f"| {name} | {row['parameters_mm'][0]:.2f} / {row['parameters_mm'][1]:.2f} | {row['mass_kg']:.4f} | {row['objectives'][1]:.4f} | {row['roi_orientation_coverage']*100:.1f}% | {row['minimum_scaled_sigma']:.4f} |"
text=f'''# 机械臂参数综合优化：原型验证报告

本报告来自独立合成任务，未修改当前网页工程，也不是用户实际机械臂的优化结论。

## 结论

运行状态：`{r['status']}`。本次检查了 {r['unique_coarse_evaluations']} 组不同的粗评尺寸；包含 {r['grid']['evaluated']} 组网格对照，以及两个独立种子的 Sobol + NSGA-II 原型搜索。实际计算耗时 {r['elapsed_s']:.2f} 秒，此耗时仅适用于本机、本任务和本次预算。

网格对照中 {r['grid']['feasible']} 组通过初筛。“通过”仅表示本报告中声明的离散检查，没有证明全关节范围、连续轨迹、真实几何和真实模组满足要求。

## 相同的评价条件

- 构型：七轴 SRS，Z-Y-X-Y-X-Y-X；固定基座，世界姿态为单位变换。
- 搜索参数：上臂和前臂分别 180–420 mm；网格步长 40 mm。其他尺寸固定：基座高度 240 mm、腕部 60 mm、工具偏置 60 mm。
- 任务：TCP 从 [0.44, 0, 0.24] m 到 [0.55, 0, 0.30] m，工具朝向保持 RPY=[0,0,0]；3 秒去、1 秒停、3 秒回，共 7 秒。
- 各方案先按同一条笛卡尔五次平滑路径求 IK，沿用上一点初值；首点使用本合成平面任务的弯肘几何初值，仍由公共 IK 验证。相邻 IK 变化超过 0.25 rad 拒绝。
- 工具与工件合计 1.2 kg，负载惯量采用 diag(0.0012) kg·m²。连杆物理属性沿用现有概念生成规则，密度 2000 kg/m³、等效半径 30 mm，尺寸变化时重新生成质量、COM 和惯量。
- 空间区域：x=[0.44,0.50,0.55] m，y=[-0.05,0,0.05] m，z=0.28 m，共 9 点；每点检查 RPY=[0,0,0] 和 [0,0,0.3]，共 18 个离散位姿。此区域并非完整工作体积。
- 空间评价统一使用 12 个初值、最多 300 次迭代、阻尼 0.06；初筛与精查采用相同空间预算。IK 未解不等于证明不可达。
- 静力学采用任务轨迹上的离散姿态，不搜索全关节范围；设计系数 1.2。
- 动力学使用现有导入轨迹与三点差分，重力已包含在逆动力学中，不再叠加静力学结果。统一速度 1.5 rad/s、加速度 4 rad/s²；不允许延长节拍。
- 静态/峰值/RMS 能力采用合成参考数组，见 result.json 的 manifest.task，绝非真实模组额定能力。
- 碰撞仅采用半径 20 mm 的骨架胶囊与一个球障碍，要求采样净距 5 mm；相邻骨架段的共享接头不互检，非相邻段互检。这一几何代理与质量估算体的定义不同，不覆盖真实关节壳体或导出 CAD。

## 三个目标与推荐方法

1. 最小化运动体估算质量，不计固定基座和末端负载质量。
2. 最小化驱动利用率：逐轴静态设计需求/连续能力、动态设计峰值/峰值能力、动态设计 RMS/连续能力三者的最大值。
3. 最小化空间惩罚：0.5×(1−18 位姿的求解成功率)+0.5×(1−min(1,任务轨迹最小归一化奇异值/0.35))。雅可比特征长度固定为 0.6 m。

先按可行性分层，再做非支配排序与拥挤距离保留。搜索原型使用 16 个 Sobol 初始个体、16 个体种群、5 代、种子 42 和 137；交叉为实数混合，变异为高斯扰动。此原型没有依赖 pymoo，也未声称与其实现逐点一致。

均衡推荐使用固定尺度 [6 kg, 1, 1]，评分为 max(归一化目标)+0.05×mean(归一化目标)。尺度与权重是验证设定；不会随新增候选改变。没有通过精查的方案时输出空推荐。

| 方案 | 上臂 / 前臂 mm | 运动体质量 kg | 最大驱动利用率 | 空间位姿成功率 | 最小归一化奇异值 |
|---|---:|---:|---:|---:|---:|
'''
text+=line('300 / 300 基准（粗评）',r['baseline'])+'\n'
text+=line('网格均衡候选（粗评）',r['grid']['recommendation'])+'\n'
for s in r['searches']:text+=line(f"搜索种子 {s['seed']}（粗评）",s['recommendation'])+'\n'
text+=line('空间指标为软目标时的均衡候选（精查）',rec)+'\n'
text+=line('空间覆盖与奇异余量设为硬门槛的候选（精查）',r.get('strict_recommendation'))+'\n'
if rec:
    base=r['baseline']
    text+=f"\n相对于 300/300 基准粗评，空间为软目标时的候选质量变化 {(rec['mass_kg']/base['mass_kg']-1)*100:.2f}%，驱动利用率变化 {(rec['objectives'][1]/base['objectives'][1]-1)*100:.2f}%。这些改善仅适用于此合成任务。上臂触及 180 mm 搜索下界，此下界是试验设定，不是经制造或模组安装验证的最小尺寸。\n"
text+='''
## 精查与稳定性

将时间步长从 0.1 s 减至 0.05 s，并收紧路径 IK 位置/姿态容差 10 倍。空间查询预算保持一致，避免把更大的 IK 预算混入时间离散收敛比较。三个目标相对变化均不超过 5%，且仍通过初筛，才视为本轮精查稳定。

| 上臂 / 前臂 mm | 精查通过 | 三目标最大相对变化 | 本轮稳定 |
|---|---|---:|---|
'''
for v in r['fine_rechecks']:
    change=v.get('relative_objective_change')
    delta=f'{max(change)*100:.3f}%' if change else '无法比较'
    text+=f"| {v['parameters_mm']} | {v['fine']['screen_feasible']} | {delta} | {v['stable_within_5pct']} |\n"
text+='\n## 额外扰动检查\n\n对软目标精查候选分别改变空间随机种子、负载 +20%、密度 +20%，其他条件不变。前几项为独立扰动，最后一项联合增加负载和密度。\n\n| 工况 | 初筛通过 | 驱动利用率 | 空间求解成功率 |\n|---|---|---:|---:|\n'
for case in r.get('robustness_checks',[]):
    value=case['result'];text+=f"| {case['case']} | {value['screen_feasible']} | {fmt(value['objectives'][1] if value['objectives'] else None)} | {fmt(value.get('roi_orientation_coverage'))} |\n"
text+=f"\n推荐尺寸已按 5 mm 网格取整并重新计算；取整前为 {r.get('quantization',{}).get('original_parameters_mm')} mm。对入围方案改用空间种子 137 后，优胜尺寸为 {r['independent_seed_winner']['parameters_mm'] if r.get('independent_seed_winner') else '无'} mm，推荐排序在 5 mm 尺度内保持一致：{r.get('recommendation_rank_stable')}。空间覆盖率本身仍存在种子波动，不能据此证明完整区域覆盖。\n"
strict=r.get('strict_recommendation')
text+='\n## 硬门槛对结果的影响\n\n额外检验把空间要求设为：18 个区域位姿全部找到解，任务轨迹最小归一化奇异值至少 0.05，而且空间种子 42 与 137 均满足。对当前候选池前列方案按 5 mm 向上取整后复算，不重新搜索。\n'
if strict:
    text+=f"\n严格筛选候选为 {strict['parameters_mm']} mm，估算运动质量 {strict['mass_kg']:.4f} kg，驱动利用率 {strict['objectives'][1]:.4f}，空间覆盖率 {strict['roi_orientation_coverage']*100:.1f}%，最小归一化奇异值 {strict['minimum_scaled_sigma']:.4f}。只是在已检查候选池中优选，不是对此更严格问题重新全局求解。\n"
else:
    text+='\n当前候选池没有通过这一更严格门槛的结果；不能自动放松要求。\n'
text+='\n这说明空间覆盖和奇异余量是否属于硬要求，会改变结论。正式开发应先确定这些门槛，再开始搜索；软目标评分不得补偿硬约束缺口。\n'
checks_path=OUT/'strict_final_checks.json'
if checks_path.exists():
    check=json.loads(checks_path.read_text());u=check['combined_payload_density_plus_20pct']
    text+=f"\n严格候选单独复算：三个目标在 0.1/0.05 秒之间最大相对变化 {max(check['relative_objective_change'])*100:.3f}%，重复运行一致性通过。负载与密度同时增加 20% 后，驱动利用率为 {u['objectives'][1]:.4f}，通过初筛：{u['screen_feasible']}。因此它是名义条件下候选，不能称为对这一联合误差稳健；正式优化应把所需的不确定性工况直接纳入约束。\n"
text+='''
## 验证中发现的问题与开发要求

第一次试验把空间 IK 预算从粗评 4×120 提高到精查 8×200，候选空间目标发生明显变化，所有入围方案均未达到 5% 稳定判据。原始记录保留在相邻的 `parameter-optimization-validation-initial` 目录。

后续试验统一了更充分的空间预算，先验证已找到解的离散覆盖，再独立检查时间分辨率。正式开发必须保留“未解”状态、统一评价预算、对前列候选做独立种子复查；不把预算不足的失败认定为机构不可达，不把低预算排序直接应用到工程。

本轮只验证二维尺寸空间内的数据闭环、搜索原型和采样指标，没有证明多参数全局最优。尚需在真实任务、多种构型、真实模组与几何下验证；DH 表与公共模型的 FK 等价性、结构刚度、热与寿命、连续碰撞和网页工作流均未在本轮实现或验收。

## 复现与证据

仓库根目录运行：

```bash
python3 experiments/parameter-optimization/validate.py
node experiments/parameter-optimization/final_checks.mjs
python3 experiments/parameter-optimization/render_report.py
node --test experiments/parameter-optimization/test-evaluate.mjs
python3 -m unittest discover -s experiments/parameter-optimization -p test_search.py
```

Python 需要 SciPy；图表生成需要 Matplotlib。计算主体是仓库现有 Node.js 内核。manifest 记录了输入、种子、环境版本和原型源码哈希。单次输出包含：

- `result.json`：完整对照、候选推荐、精查与扰动结果。
- `candidates.csv`：所有不同的粗评候选、目标和失败原因。
- 各 `candidate_*` 目录：精查的公共模型、空间/静力学/动力学完整结果与目标轨迹。
- `comparison.png`：质量与驱动需求的散点图，颜色表示空间惩罚。
'''
(OUT/'report.md').write_text(text)
# Standard static plot; labels use ASCII to remain portable without Chinese fonts.
with (OUT/'candidates.csv').open() as f:
    import csv
    rows=list(csv.DictReader(f))
rows=[x for x in rows if x['screen_feasible']=='True']
fig,ax=plt.subplots(figsize=(9,5),layout='constrained')
sc=ax.scatter([float(x['mass_kg']) for x in rows],[float(x['drive_utilization']) for x in rows],c=[float(x['space_penalty']) for x in rows],s=26,cmap='viridis',alpha=.8)
fig.colorbar(sc,ax=ax,label='Space penalty (lower is better)')
for name,v,marker,color in [('Baseline',r['baseline'],'X','black'),('Soft-objective candidate',rec,'*','#c53f53'),('Required coverage candidate',r.get('strict_recommendation'),'P','#2b6aab')]:
    if v and v['objectives']:
        ax.scatter([v['mass_kg']],[v['objectives'][1]],s=170,marker=marker,c=color,edgecolors='white',label=name)
ax.set(xlabel='Estimated moving mass [kg]',ylabel='Maximum normalized drive demand',title='Synthetic 7-axis task: fixed base, payload and 7 s cycle')
ax.legend();ax.grid(alpha=.2);fig.savefig(OUT/'comparison.png',dpi=170)
print(OUT/'report.md')
