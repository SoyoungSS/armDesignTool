# 参数综合优化原型验证

本轮验证固定七轴 SRS 构型、底座、1.2 kg 合成负载与 7 秒末端往返任务，在上臂/前臂各 180–420 mm 的范围内比较尺寸。未修改当前网页或用户模型，没有建立正式优化 Skill 或生产 API。

原型位于 `experiments/parameter-optimization/`，复用现有空间、静力学、动力学内核。先运行 49 点网格对照，再执行两个种子的 Sobol 初始化与 NSGA-II 原型搜索，共 237 组不同的粗评候选。原型使用非支配排序、拥挤距离、实数混合与高斯变异，没有依赖 pymoo。正式优化算法与更多构型仍需另行验收。

运行与证据：

```bash
python3 experiments/parameter-optimization/validate.py
node experiments/parameter-optimization/final_checks.mjs
python3 experiments/parameter-optimization/render_report.py
node --test experiments/parameter-optimization/test-evaluate.mjs
python3 -m unittest discover -s experiments/parameter-optimization -p test_search.py
```

需要现有 Node.js 内核及 Python SciPy；图表使用 Matplotlib。输出在 `artifacts/parameter-optimization-validation/`：完整 `report.md`、`result.json`、候选 CSV、各精查模型与三套分析证据，以及 `strict_final_checks.json`。该目录不纳入版本控制，可按命令重新生成。4 项 Node 测试和 4 项 Python 测试已执行通过。

## 主要发现

- 三套内核可以共用同一候选模型。更改臂长后重新生成质量、COM 与惯量，为相同的末端路径重新求 IK，动力学包含重力而不重复叠加静力矩。
- 低预算 IK 会改变空间排序。首次试验的粗评和精查空间目标不稳定；后续统一更充分的预算，分开验证时间分辨率，并保留未解状态。不能把 IK 失败当作证明不可达。
- 空间作为软目标时，180/260 mm 是一组均衡候选，但仅求解到 17/18 个区域位姿，轨迹最小归一化奇异值约 0.0475。它不能用于“全部区域位姿必须找到解”的任务。
- 若要求 18/18 区域位姿在两个种子下均有解、最小归一化奇异值至少 0.05，则在已检查前列候选中，260/225 mm 通过筛选。估算运动质量约 4.439 kg，比 300/300 基准低约 12.8%，驱动利用率约 0.842；取整与精查后目标最大相对变化约 0.192%。这是候选池筛选结果，不是重新对严格约束问题做全局求解。
- 将严格候选的负载与密度同时增加 20%，驱动利用率约为 1.010，超出合成参考能力。因此名义条件通过不能代替稳健优化。

## 正式开发应保留的要求

1. 搜索前确定必达位姿、最低区域覆盖率、奇异余量、节拍及制造尺寸边界；评分不能补偿这些硬约束。
2. 默认方案可继承并提出假设，但必须展示实际任务、尺寸范围与假设，不能仅凭底座位置定义最优。
3. 同一任务与统一求解预算进行比较；前列候选用更严格容差、时间分辨率和独立种子复核。记录失败和未解，不能只保存胜者。
4. 按声明的质量、负载等误差范围评估多工况约束；没有模组能力时只输出需求，不判定实际模组通过。
5. DH 表生成与公共模型 FK 等价验证、真实模型碰撞、更多构型、结构刚度/热寿命及网页工作流均未在此原型中实现或验收。

骨架胶囊碰撞和离散轨迹检查只适用于声明的代理与采样点。所有负载、能力和任务均为验证设定，本轮尺寸不是用户实际机械臂的工程推荐。
