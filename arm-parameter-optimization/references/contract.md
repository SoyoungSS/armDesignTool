# 请求与结果契约 0.3

请求是严格 JSON：

- `draft`：现有 `arm-configuration-draft`，包含用户确认记录、模板、关节序列、尺寸和来源。
- `model`：可选的当前 `arm-design-model`。确认 ID、模板和轴系必须与草稿一致；未提供时建立明确的概念基准。基座安装取 task 或已有模型；绝不从 J1 推断。
- `concept_assumptions: true`：本版必须明确委托概念物理模型，重新估算运动体，不冒充继承真实模组属性。
- `ranges`：1–6 个当前模板尺寸键至 `[lo,hi]`，mm，范围 1–10000，lo<hi。其余尺寸固定为草稿值/明确补齐值。
- `task.mode=random`：自动随机模式，无需任务点。trajectory_count默认100（整数2–300），random_seed默认settings.seed或42。调用现有随机关节轨迹生成器，按基准构型限位产生不同初姿和两段低速平滑运动/停留，经FK固化世界系末端采样；所有候选使用同一批轨迹和节拍，不为每个候选单独改变测试任务。此模式只约束位置，固定工具朝向请改用manual。每条最多500个精查采样，最多尝试count×30次，生成不足则输入失败，不静默截断。
- `task.mode=manual`：兼容未提供mode的旧请求。`waypoints_world_m` 为 2–8 个按顺序执行的世界坐标点。每段五次平滑插值，`move_s` 0.5–30 秒，`hold_s` 0–10 秒；总周期不超过90秒。`orientation_world_rpy_rad` 可选固定工具朝向，省略只约束位置。`initial_q` 可选合法关节初值，R为rad/P为m。
- `task.base_in_world`：xyz_m/rpy_rad。`region_points_world_m` 最多24个附加区域点；不提供时检查任务点。`minimum_coverage` 默认1，任务顺序路径仍必须全部找到解；`minimum_sigma` 默认0.02，度量固定于本次任务/搜索范围的特征长度。SCARA保持朝向时只以XYZ+yaw四个任务维度度量奇异性，其他完整位姿用六维。
- `task.payload_kg`、`payload_com_m`：附加工具与工件合计，不重复累计；payload_radius_m 默认0.05，正负载惯量采用明确等效球假设。移动轴按全行程长度的半径30 mm等效移动圆柱估算，不代表真实固定导轨/移动滑块质量分配。density_kg_m3 默认2000；uncertainty_fraction 默认0.2，精查同时增大负载和密度。
- `task.proxy_radius_m` 默认0.01，minimum_clearance_m默认0.005。obstacles最多12个世界系球：`{center_m:[x,y,z],radius_m:r}`。这些代理不等于质量估算体和实际CAD。
- `task.velocity_R/P`、`acceleration_R/P`：默认1.5 rad/s、0.3 m/s、4 rad/s²、1 m/s²，声明为测试运动限制，不冒充实际驱动规格。所有候选保持同一节拍，不自动延时。
- `capacities`：可选，必须包含全部活动关节ID，每项`{peak,continuous}`，R单位N·m、P单位N；continuous≤peak。省略时仅输出需求。静态/动态需求统一设计系数1.2。
- `settings`：budget默认48（12–192）；seed默认42；step_mm默认5（1–50）；reference_effort_R/P默认50/500，仅评分尺度；refinement_tolerance默认0.05。

随机批次元数据`trajectory_suite`包含count、seed、suite_sha256、reference_model_sha256与生成尝试次数；实际轨迹保存为trajectories.json。候选包含trajectory_count、evaluated_trajectory_count、passed_trajectory_count、skipped_trajectory_count及逐轨迹结果，提前淘汰的未检查项不得声称通过。完整逐轨迹证据采用gzip压缩，并由evidence-index.json索引。

输出保留 source_sha256（提交源草稿与模型）、input_sha256（规范化请求）、baseline、candidates、rechecks、verified、recommended_id、alternatives、models和scope。初筛失败/未解与精查失败分别保留；候选预算包含重复取整尝试，最终不同候选数可能较少。固定几何、过窄范围或大步长会减少不同候选。

四个目标为运动体估算质量、最大逐轴归一化静态/动态峰值/RMS需求、任务空间惩罚、1−灵巧可达率。归一化质量尺度取本次基准质量并固定；均衡评分为归一化目标最大值+0.05×平均值。空间惩罚为覆盖缺口与归一化最小奇异值相对0.3的缺口各占一半。推荐仅从精查通过的候选中选择。

`models[id]`包含可采纳的公共model、草稿draft、DH。DH坐标系为自动选择的标准DH系，需连同base_transform和tip_transform使用，最外层安装仍为base_in_world；不把固定安装变换重复计入第一关节。

网页接口：POST `/api/parameter-optimization/jobs`，GET `/jobs/:id` 轮询，POST `/jobs/:id/cancel`；GET 同一任务的 `/input`、`/result`、`/csv`、`/report`、`/trajectories`（自动模式全部轨迹）。`/model|draft|dh|adopt?candidate=<16位十六进制ID>`只允许精查通过的候选。报告与源请求持久保存，服务重启后正在运行的任务标记interrupted，不假装继续计算。

随机模式对各条工况计算逐轴峰值最大值及时间加权整批RMS，每条工况仍须满足能力约束；不能用整批平均掩盖某一轨迹失败。高级设置沿用默认值，真实模组能力和障碍信息选填。


## 灵巧空间目标

`task.dexterity={grid_steps:3,orientations:8}` 默认启用，不提供关闭选项；grid_steps 为2–4整数，orientations 为2–12整数。空间域来自显式 region_points_world_m 的世界坐标包围盒，未提供时来自所有共享随机轨迹的采样点（手动模式为任务点）。退化轴扩至20 mm厚，按相同步数生成固定体素中心。每个候选均保留全部点作为分母，不能按其可达范围删点。

序列化 `dexterity_suite` 保存比较域、体素尺寸/体积、朝向、参考模型指纹和批次哈希。6/7旋转轴测试参考朝向及SO(3)固定随机朝向；SCARA测试yaw；纯平移机构只测试唯一固定朝向；其他低自由度采用参考模型关节采样产生的工具朝向。后两类不宣称完成完整六维灵巧性评价。

每候选每阶段只计算一次灵巧空间，不对100条轨迹重复计算。空间 Skill 的批量多朝向 IK 使用粗查3初值×120迭代，精查6×200；世界朝向先转换到基座系。对返回的每个 IK 解再执行同一骨架代理净距及归一化奇异阈值检查，`pose_success_rate` 是通过上述筛选的位姿对数/固定总查询数；原始IK率单独保存为 `ik_pose_success_rate`。仅从一次找到的解失败不能证明该位姿不存在其他可行分支。

候选 `dexterity` 含位姿可达率、空间点可达率、全部抽样朝向通过的体素比例及体积、查询/成功数、朝向域、碰撞/奇异过滤计数与suite_sha256。`objectives[3]=1-pose_success_rate`，参与非支配排序、拥挤距离、短名单、精查收敛和均衡评分；均衡仍是归一化目标最大值+0.05×四项目标平均值。新增 dexterity 备选。CSV、网页、HTML报告增加灵巧可达率。

精查沿用完全相同的点/朝向集合，增加 IK 预算及独立初值，不改变比较域。有限体素与朝向成功不证明完整工作空间、连续姿态、自碰撞实体或带载通过；前序生成模型的几何与仿真检查仍需执行。


## 几何与工作限位 0.4

`safety` 默认 `{limit_mode:"keep", minimum_range_fraction:0.5, minimum_dexterity_retention:0.8, range_samples:48}`。limit_mode 仅 keep/optimize；比例分别0.25–1、0–1，采样8–512整数。范围搜索含确定性边界和双轴组合、随机样本、每轴静力学临界姿态及邻域；精查随机样本加倍，并换初值/种子。采样预算不包括这些固定边界/临界检查。只在明确 optimize 时尝试有限收窄窗口，不能承诺限位全局最优。

四个目标保持不变；新增约束是硬门，不由软目标抵消。使用与导出相同的公共模型适配器、生成器外形/配合内核。已知 simulation_dimensions 原样继承，候选装配尺寸冲突记录为淘汰原因，不将原尺寸变细换取通过。工作范围通过后复核全部轨迹点，灵巧 IK 解用相同零件包络与球障碍过滤。分离轴或 AABB 的净距下界不能叫精确实体最短距离；不能证明规定净距时保守拒绝并明确分类。

候选新增 working_limits、mechanical_limits、safety、geometry_validation。safety 含窗口尝试、静力学临界姿态、种子/覆盖、干涉证据、净距下界、最近零件对、工作范围比例及灵巧率变化；geometry_validation.fine=true/status=passed 才能采纳。候选 ID 联合尺寸和工作限位生成。原始机械边界保存在各公共关节 mechanical_limits，工作限位写入 limits；可变移动轴尺寸改变机械行程，但单独收窄软件限位不改变导轨外形、运动体质量与惯量。静态需求同时纳入临界范围搜索，动态计算不重复叠加静力矩。

新证据文件包括 geometry_guard.json、static_range.json、trajectory_geometry.json、dexterity_geometry.json 和 generator_collision_review.json。无需每条轨迹重复生成同一候选零件包络；几何计算按模型指纹缓存。不同阶段使用同一套锁定限位和同一世界系灵巧域，精查增加计算预算而不是删除查询或更换比较域。即使这些检查通过，仍需正式生成可仿真模型并做实际任务验收。

3×3×3 表示比较区域沿每轴等分3格，共27个体素中心。每中心默认8种工具旋转姿态，典型6/7旋转轴有216组查询。SCARA只采yaw，纯平移仅一种固定姿态；朝向去重后实际查询数以报告为准。这是位置/朝向的固定抽样，不是体素内全部位姿或整个工作空间的证明。
