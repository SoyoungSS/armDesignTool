# 请求与结果契约 0.2

请求是严格 JSON：

- `draft`：现有 `arm-configuration-draft`，包含用户确认记录、模板、关节序列、尺寸和来源。
- `model`：可选的当前 `arm-design-model`。确认 ID、模板和轴系必须与草稿一致；未提供时建立明确的概念基准。基座安装取 task 或已有模型；绝不从 J1 推断。
- `concept_assumptions: true`：本版必须明确委托概念物理模型，重新估算运动体，不冒充继承真实模组属性。
- `ranges`：1–6 个当前模板尺寸键至 `[lo,hi]`，mm，范围 1–10000，lo<hi。其余尺寸固定为草稿值/明确补齐值。
- `task.mode=random`：自动随机模式，无需任务点。trajectory_count默认20（整数2–50），random_seed默认settings.seed或42。调用现有随机关节轨迹生成器，按基准构型限位产生不同初姿和两段低速平滑运动/停留，经FK固化世界系末端采样；所有候选使用同一批轨迹和节拍，不为每个候选单独改变测试任务。此模式只约束位置，固定工具朝向请改用manual。每条最多500个精查采样，最多尝试count×30次，生成不足则输入失败，不静默截断。
- `task.mode=manual`：兼容未提供mode的旧请求。`waypoints_world_m` 为 2–8 个按顺序执行的世界坐标点。每段五次平滑插值，`move_s` 0.5–30 秒，`hold_s` 0–10 秒；总周期不超过90秒。`orientation_world_rpy_rad` 可选固定工具朝向，省略只约束位置。`initial_q` 可选合法关节初值，R为rad/P为m。
- `task.base_in_world`：xyz_m/rpy_rad。`region_points_world_m` 最多24个附加区域点；不提供时检查任务点。`minimum_coverage` 默认1，任务顺序路径仍必须全部找到解；`minimum_sigma` 默认0.02，度量固定于本次任务/搜索范围的特征长度。SCARA保持朝向时只以XYZ+yaw四个任务维度度量奇异性，其他完整位姿用六维。
- `task.payload_kg`、`payload_com_m`：附加工具与工件合计，不重复累计；payload_radius_m 默认0.05，正负载惯量采用明确等效球假设。移动轴按全行程长度的半径30 mm等效移动圆柱估算，不代表真实固定导轨/移动滑块质量分配。density_kg_m3 默认2000；uncertainty_fraction 默认0.2，精查同时增大负载和密度。
- `task.proxy_radius_m` 默认0.01，minimum_clearance_m默认0.005。obstacles最多12个世界系球：`{center_m:[x,y,z],radius_m:r}`。这些代理不等于质量估算体和实际CAD。
- `task.velocity_R/P`、`acceleration_R/P`：默认1.5 rad/s、0.3 m/s、4 rad/s²、1 m/s²，声明为测试运动限制，不冒充实际驱动规格。所有候选保持同一节拍，不自动延时。
- `capacities`：可选，必须包含全部活动关节ID，每项`{peak,continuous}`，R单位N·m、P单位N；continuous≤peak。省略时仅输出需求。静态/动态需求统一设计系数1.2。
- `settings`：budget默认48（12–192）；seed默认42；step_mm默认5（1–50）；reference_effort_R/P默认50/500，仅评分尺度；refinement_tolerance默认0.05。

随机批次元数据`trajectory_suite`包含count、seed、suite_sha256、reference_model_sha256与生成尝试次数；实际轨迹保存为trajectories.json。候选包含trajectory_count、evaluated_trajectory_count、passed_trajectory_count、skipped_trajectory_count及逐轨迹结果，提前淘汰的未检查项不得声称通过。完整逐轨迹证据采用gzip压缩，并由evidence-index.json索引。

输出保留 source_sha256（提交源草稿与模型）、input_sha256（规范化请求）、baseline、candidates、rechecks、verified、recommended_id、alternatives、models和scope。初筛失败/未解与精查失败分别保留；候选预算包含重复取整尝试，最终不同候选数可能较少。固定几何、过窄范围或大步长会减少不同候选。

目标为运动体估算质量、最大逐轴归一化静态/动态峰值/RMS需求、任务空间惩罚。归一化质量尺度取本次基准质量并固定；均衡评分为归一化目标最大值+0.05×平均值。空间惩罚为覆盖缺口与归一化最小奇异值相对0.3的缺口各占一半。推荐仅从精查通过的候选中选择。

`models[id]`包含可采纳的公共model、草稿draft、DH。DH坐标系为自动选择的标准DH系，需连同base_transform和tip_transform使用，最外层安装仍为base_in_world；不把固定安装变换重复计入第一关节。

网页接口：POST `/api/parameter-optimization/jobs`，GET `/jobs/:id` 轮询，POST `/jobs/:id/cancel`；GET 同一任务的 `/input`、`/result`、`/csv`、`/report`、`/trajectories`（自动模式全部轨迹）。`/model|draft|dh|adopt?candidate=<16位十六进制ID>`只允许精查通过的候选。报告与源请求持久保存，服务重启后正在运行的任务标记interrupted，不假装继续计算。

随机模式对各条工况计算逐轴峰值最大值及时间加权整批RMS，每条工况仍须满足能力约束；不能用整批平均掩盖某一轨迹失败。高级设置沿用默认值，真实模组能力和障碍信息选填。
