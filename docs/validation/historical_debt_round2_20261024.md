# 历史遗留问题第二轮对账（2026-10-24）

阶段：Integration，限定历史问题处置、已开发能力和文档一致性。没有全仓重新审计、
算法解冻、真实设备访问或运动授权。结论：**局部软件清债完成；整车仍 Hardware-blocked**。

## 基准、来源与判定方法

- 已 fetch 新仓 origin；审计基准为 `main == origin/main == d37f8d6e5ebe53533b7fc62aca8bb84392bee31b`。
- 原用户工作区为 `experiment/dynamic-surface-members@b440138`，开始时 clean，未修改。
- 本轮代码和文档位于独立 `codex/historical-debt-round2`，基于上述 main；尚未提交、push 或 merge。
  表中“本轮修复”不等于已经进入 main。
- 先读取本分支 AGENTS、文档地图、development、contracts/operations、10-12/13/15/19/20
  冻结和 10-21 独立回归，再读取当前源码、gitlinks、各候选分支及其验证报告。
- 原始 61 项稳定台账和工程处置位于
  `/home/qihei/Documents/Codex/2026-10-09/rm2027-navigation-rm2027-navigation-rm2027-agents/outputs/`：
  `audit_findings_20261008.md`、`audit_engineering_disposition_20261009.md`、
  `audit_software_closeout_20261009.md`。编号保留，不把同根因重复编号。
- 原台账按工程必要性分为 6 必须、21 启用前、13 建议、14 条件接受、7 待证；
  不把这些标签误当作当前代码状态。下表逐项映射到本轮 main，历史触发证据不冒称重跑。
- Closed 只关闭写明的软件范围；Partial 保留未覆盖入口；Candidate-only 表示 main 尚未采用。
  Feature-gated 仍有缺陷但对应功能未选；Accepted / Not applicable 保留原条件，不重新整改。

## A. 当前真实状态

### AUD-001～061 对账

| AUD | 历史问题 | 当前 main 的真实状态 | 本轮处置 / 下一关 |
| --- | --- | --- | --- |
| 001 | gate 消失后桥仍健康 | **Closed，软件范围**：周期 LocalizationStatus、源/接收期限、实例/序号检查已在 main | 继承既有定位失效验证；实车响应另采集 |
| 002 | Mission 缓存安全状态/追踪目标 | **Partial / Feature-gated**：main 已治理 localization status；referee/chassis/pursuit 缓存仍在 | `7be5dc6` 已有独立 lease 和原子 pursuit 软件证据，Candidate-only |
| 003 | 最终串口缺运动授权 | **Partial**：V2 最终编码守卫已集成并通过 dry-run；HPM/legacy 不继承此修复 | 纠正文档“未迁入”；正式 owner/session、mode、硬件 profile 与物理停止仍阻塞 |
| 004 | 旧串口背压无限忙重试 | **Feature-gated**：legacy/HPM writeAll 仍无限重试；V2 有界写不受本项影响 | 仅选择旧 transport 时做有界 TX/半帧恢复；本轮不扩展旧车 |
| 005 | binary PCD 仅做弱负载检查 | **Feature-gated**：map_bundle 对 binary/compressed 仍未完整解码 | 启用外部 PCD/GICP 前做完整加载预检并绑定最终 hash |
| 006 | 体素上限自动停止未通知 sampler | **Feature-gated**：mapping_session 到 cap 仍直接 return，未发布停止 | managed mapping 启用前，与 010/033 统一处理共同切点 |
| 007 | bridge 未来 pose/过期 pending | **Closed，软件范围**：当前 bridge 检查源年龄、future、pending 等待期限后才匹配 | 随 001 的实现处置；未重复历史反例 |
| 008 | 注册测试缺关键退出/末端覆盖 | **Partial**：新增 localization、AUD-003、Livox 定向验证已有；旧串口背压仍无整改 | 不以新增测试数量宣称全覆盖；跟随实际启用 profile |
| 009 | 文档称 referee parser 缺失 | **Superseded（当前文档层）**：该旧表已进 archive；当前 parser/接口记录明确 | 不改历史旧车表，不重做 parser；真实串口接受仍待现场 |
| 010 | reset ACK 前丢本地地图 | **Feature-gated**：当前仍先 clear，再 call_async | 与 006/033 联合整改；不把 Z 离线地图工具当作此链修复 |
| 011 | Mission 取消未等终态即丢 owner | **Candidate-only**：main 仍立即清 handle/generation | `7be5dc6` 终态屏障已验证；`f141eef` 继承它，尚未进 main |
| 012 | canonical covariance 未换基/杆臂传播 | **Feature-gated**：lio_adapter 仍复制 raw covariance，heading 模式仅改 yaw 项 | covariance 消费前明确表达和传播；Z 候选自己的输出传播不等于修好此入口 |
| 013 | FAST 发布旧/重排错误 covariance | **Feature-gated**：当前 bundle 仍在 publish 后填 P | 独立 covariance 研究未进 main；Z 明示 missing/fallback，不算全局关闭 |
| 014 | readiness 把旧/未来 odom 接收当新鲜 | **Partial / Open**：first_source_sample 路径增加源年龄/epoch 检查；monitor `_on_odom` 仍记录 now | 可纯软件治理源 stamp；不能把 LocalizationStatus 修复套到全部 readiness |
| 015 | gate 接受非 PSD/非对称 covariance | **Open**：仍只检查有限性、对角非负及上限 | 小范围软件任务候选；先明确需要检查的完整矩阵语义 |
| 016 | Nav2 costmap 等待推迟取消 | **Needs evidence**：固定 Nav2 依赖未改；dry-run 末端守卫是部分保护 | 按所选 profile 的恢复 SLA 判断，不能由 guard fixture 宣称 Nav2 已修复 |
| 017 | seeded GICP 不能证明地点正确 | **Accepted，技术局限**：GICP 仍是 seeded registration | 保留 coarse prior/独立地图要求；不重启已冻结 toy 定位研究 |
| 018 | 狗洞候选用 stale latest TF 控制 | **Feature-gated**：rm_dog_hole 仿真候选仍在 | 真正启用该能力前处理 TF freshness；本轮不进入狗洞功能 |
| 019 | 狗洞迟到 goal 未补取消 | **Feature-gated**：狗洞独立 action owner 未由 Mission 分支修复 | 与 018 的候选单独验收，不套 Mission 结论 |
| 020 | Livox poll/join 无法退出 | **Closed，软件范围**：当前 Livox pin 已含有界退出修复 | 10-20/21 lifecycle/publication fixture 通过；SDK 真初始化/断流仍待硬件 |
| 021 | 双点云融合混用车体时刻 | **Feature-gated**：融合仍不是共同 motion epoch 变换 | dual obstacle 启用前处理；dual-LIO epoch 修复不覆盖此节点 |
| 022 | STVL 旧点云仍 current | **Feature-gated**：当前新车候选选 Voxel；旧 STVL profile 仍存在 | 选 STVL 时必须有端到端源 freshness，不因 Voxel 选型抹去旧问题 |
| 023 | STVL 可选运行依赖未声明 | **Feature-gated**：rm_nav_config package.xml 仍未声明 STVL | 明确可选 profile 安装路径后补声明；不为默认 Voxel 强装依赖 |
| 024 | T 分支增强 LIO 健康门不失效 | **Not applicable，main 无此增强门** | T 仅研究快照；不恢复该模块 |
| 025 | organized cloud 行填充 | **Accepted，紧凑 MID360 输入条件**：通用行填充能力未补 | 若引入 organized producer 再开；不声称通用 PointCloud2 支持已完整 |
| 026 | 坡道重复首尾点导致退化边 | **Accepted，当前配置条件**：退化多边形逻辑未改 | 输入允许闭合重复顶点或启用该路径时再开 |
| 027 | local_scan 未观测角作为清障射线 | **Feature-gated**：该实验输入仍不能当真实自由空间 | 不把 HWS shadow 的 local_scan 输入需求当作该问题已关闭 |
| 028 | T 自动坡道模型不过期 | **Not applicable，main 无该 T 模块** | 研究冻结，未恢复 |
| 029 | license TODO/Proprietary | **Open，权利人决策阻塞**：7 个 TODO、serial Proprietary、根 LICENSE 缺失 | 可软件侧整理清单，但不能代权利人选许可证；阻塞公开分发，不阻塞本轮离线修复 |
| 030 | FAST clock rollback 混 epoch | **Partial**：bundle 已整体清队列并闭锁直到重启；async/adaptive 未覆盖 | 关闭所选 bundle 范围；未选 executable 继续禁用 |
| 031 | FAST 等待输入时队列无界 | **Needs evidence**：输入 rollback 闭锁不等于容量/年龄上限 | 真实 cadence/丢流负载决定预算；不无依据重构所有队列 |
| 032 | dual bundle 拼帧点 offset 未重基 | **Feature-gated**：当前仍拼接逐帧 curvature；dual 默认关闭 | 重新启 dual-LIO 前做统一点时刻合同；软件可推进，但不是本轮小修 |
| 033 | PCD/栅格无共同保存切点 | **Feature-gated**：仍使用 latest occupancy，无共同 cut/ACK | 与 006/010 一项 bounded mapping 任务处理 |
| 034 | 正常信号退出报异常 | **main Open → 本轮修复**：仅 main 中 session/sampler 两入口 | 4 个实际进程信号组合均 exit 0、无 traceback；旧 O 独有节点不在此范围 |
| 035 | 重叠区域朝向约束被放宽 | **Not applicable，main 无 path_annotations** | 原 shadow/研究条件接受，不迁入修复工程 |
| 036 | DDA 零穿行邻格算自由 | **Not applicable，main 无 ray_evidence_cleanup** | 已拒绝清理路线不重启 |
| 037 | 旧自由证据删除后来障碍 | **Not applicable，同 036** | 保留时序局限；不重启已拒绝路线 |
| 038 | 首次 IMU 传播读未初始化状态 | **Closed，软件范围**：共享 IMU 初始化/Reset 修复已在固定 FAST pin | 继承 deterministic/native 与 10-21 回归；不当真实精度证据 |
| 039 | 动态准入旧 pose/当前 ETA 混用 | **Not applicable，main 无 dynamic_clearance consumer** | shadow tracker 不等于该消费链；不重启旧控制路线 |
| 040 | IKD 空重建未持锁解锁 | **Needs evidence**：嵌套 ikd pin 未改，原可达调度边界保留 | 不重复人工库反例；目标 FOV/负载证据再决定补丁 |
| 041 | FAST 第 40 处理帧静默重锚 | **Feature-gated / Open**：main single YAML 仍启 delayed zero-start | Z 候选显式 false 是候选限定规避；需正式 epoch/startup 选择，非硬件数据可直接消除的缺口 |
| 042 | 离散净空不能证明连续安全边距 | **Not applicable，main 无旧准入 consumer** | Research 局限保留，不包装为算法已修复 |
| 043 | T-DT SfcSquare 走廊错误 | **Not applicable，只有隔离研究快照** | 不将已冻结 vendor/planner 重新集成 |
| 044 | 地图阈值等值分类不符 Nav2 | **main Open → 本轮修复**：严格 > / <，等值 unknown | 两种 negate 回归；真实 Humble map_io 四图 1024 格零差异 |
| 045 | Spin 期间状态被 holding 覆盖 | **Candidate-only**：main cancelNavigation 空任务仍写 holding | 仲裁分支无 outstanding 即返回；未单独重复 Spin 诊断验收，随分支集成复核 |
| 046 | clear 后越界写特征向量 | **Partial**：bundle 已 push_back；async/adaptive 同型入口仍在 | bundle 已有真实后端前后对照；不宣称三个 executable 全修 |
| 047 | IsPathValid 取不到 pose 仍 true | **Accepted，正式树无 consumer 条件**：依赖未改 | 将来采用该服务作准入依据时重开 |
| 048 | heading 狗洞仿真绕过扰动 | **Accepted，仿真能力限制**：该分支不具备所宣称扰动覆盖 | 不能用此路径作噪声鲁棒性证明；本轮不重开仿真矩阵 |
| 049 | 狗洞无净空观测仍 success | **Feature-gated，仿真统计缺口** | 仅恢复狗洞研究时补 coverage 判据，不将旧 success 当净空证据 |
| 050 | Livox volatile SPSC 队列索引 | **Closed，软件范围**：当前 Livox pin 已含并发修复 | 继承 10-20/21 fixture；原报告没有全套 TSan clean，不抹去第三方诊断限制 |
| 051 | 多设备 SDK 旋转共用 IMU 矩阵 | **Accepted，当前零 SDK 外参/单主 IMU 条件** | 使用不同 SDK 旋转的双设备时重开 |
| 052 | deskew 首点遗漏/重复补偿 | **Needs evidence**：当前 IMU 方法未由 038/059 修复 | 需要保留原反例边界与真实点时序；不得宣称整个 FAST 算法已验收 |
| 053 | IKD split ties 精确删除漏点 | **Accepted，当前 FOV 未调用该 API 条件** | 换用精确点删除时重开；不改冻结 ikd pin |
| 054 | Livox 同步聚包相位不命中 | **Needs evidence**：020/050 不修改聚包算法 | 采真实 source/cadence、packet grouping 与 backlog；采集溯源分支可帮助判断 |
| 055 | generic/sim behavior 绕 smoother | **Feature-gated / Open**：generic 和旧仿真路径仍有旁路；S2/old competition 有统一路由 | 选定 generic Nav2 前局部统一路由；S2 成功不关闭所有 profile |
| 056 | Nav2 BT 迟到接受丢 future | **Needs evidence**：固定 Nav2 依赖未改 | 依所选恢复 SLA 与最终 fence 决定，不将 Mission 终态屏障等同修了 Nav2 内部 BT |
| 057 | sim 扰动器刷新旧速度 | **Accepted，仿真故障模型限制**：该节点未改 | 不用于证明 host-death 停车；如需该故障模型再开 |
| 058 | shadow 速率告警仍 GOOD | **Not applicable，main 无 navigation_integrity** | 不恢复旧诊断模块 |
| 059 | 非法 IMU 完成初始化 | **Closed，软件范围**：当前 FAST pin 含非法输入拒绝 | 10-20/21 非法期零 odom、有效输入恢复证据可复用 |
| 060 | derived gimbal YAML 被 launch 覆盖 | **Feature-gated / Open**：下层仍默认 use_input=false、topic=/gimbal/state | 明确 YAML/CLI 优先级并验证实际 joint/TF；标定另列硬件 |
| 061 | generic GICP 默认 cloud producer 关闭 | **Feature-gated / Open**：consumer 默认 /lio/cloud_registered，FAST scan 默认 false | 顶层显式连通/拒绝缺 producer；还必须核 raw 与 canonical cloud 基准，不能只打开开关 |

上述 Accepted / Not applicable / Superseded 项没有重复整改；保留启用条件和重新开启条件。
Hardware-blocked 是未取得实物证据的门，不用来掩盖 014/015/032/041/055/060/061 等真实软件缺口。

### Z-Localization 迁移到底缺什么

**main 尚无 Z 候选 package、external gitlink 或候选 launch。** 以下能力只在
`codex/z-localization-integration-20261023@7999717`，不能写成 main 已接受。
上游 pin 为 `76e126328b670adc92981d9b4900cc059a6f2343`，候选保留
`FROZEN_WAIT_HARDWARE_DATA / DO NOT MERGE`；本轮仅核代码和既有记录，没有运行新算法实验。

| 功能 | 已有能力 / 既有验证 | 真正缺口 / 裁决 |
| --- | --- | --- |
| FAST-LIO → backend → canonical bridge | 7 包构建、mapping/prior 接口 smoke、动态杆臂几何及唯一 owner 记录 | 尚未进 main；真实传感器 replay、目标机负载和精度无证据 |
| Scan Context | 固定 backend 原生实现，候选开启；生成/rebuild/load 跑过 | 全局 recall、错误地点拒绝和独立 query 效果 Data-blocked |
| Recovery/reset | startup、stale、publisher 更换、invalidate 撤销有 smoke | legacy FAST 无原生 reset transaction；只支持整组重启；不可见同时间递增 rebase 未解决 |
| native ZLIO 前端 | 上游源码存在，future shadow 命令已记录 | 未构建/运行；缺 native scan-end pose/state 交付、instance/epoch/reset 与 canonical home 同步。属于独立软件接入，不能仅切 YAML |
| 离线地图 save/export/clean/filter/transform/bundle/SC | 5-frame fixture 完成工具往返并加载 prior | workflow Ready；clean 移除 0 点，无动态清理质量 benchmark、无真实地图接受 |
| Loop closure | 上游实现随 backend 构建 | 未接、未运行，Off；不是本轮必补范围 |
| G-PROBE | 上游实现随 backend 构建 | 未接、未运行，Off；当前选 Scan Context |
| UWB | 上游实现存在 | 未接、Off，无真实来源；不自动开发 |
| Body calibration / fixed body | 上游工具构建；候选 body 是 sensor identity | 无实测标定；固定 sensor→body 不替代动态 full-base |
| covariance | raw 明确 missing，使用配置噪声 fallback；Z 输出做确定几何传播 | 真实统计校准、heading/机械/clock 不确定性及 canonical raw covariance 仍缺 |
| 采集时间溯源 | 独立 `9521035` 分支已有 Instrumentation Go | 不在 Z 分支或 main；物理 source clock/机械 DOF/录制连续性仍未验，不是 READY_TO_COLLECT |

不把 source Present、库编译、fixture smoke、真实算法效果、main 集成或硬件接受混为一项。

### 已开发、验证但 main 尚未收口的分支

以下远端身份来自本轮 fetch 后的 origin tracking refs；不是本轮新做的全新 clone 恢复证明。

| 分支 / 固定点 | 实际状态 | 待收口事项 |
| --- | --- | --- |
| `docs/project-governance-restructure@d37f8d6` | 与 main 相同，已采用 | 不再列为未完成开发；旧 prunable worktree 不擅自删除 |
| `codex/z-localization-integration-20261023@7999717` | 已保存候选、Laptop Integration Go、明确冻结 | 仍 DO NOT MERGE；保留数据门和上述软件边界 |
| `codex/localization-acquisition-provenance@9521035` | 三包/8 个定向 CTest 记录通过；Livox pin `24e989f`；已远端保存 | Instrumentation Go，非采集就绪；与 main 的 Livox pin 有意不同，合入需带依赖记录 |
| `feature/navigation-intent-arbitration-2027@7be5dc6` | 软件阶段 Go，S1–S10、终态互斥和源失效已验；未合 main | 接受并集成，真实 radar producer、AUD-003 owner/session 仍缺 |
| `feature/competition-mission-layer-2027@f141eef` | 软件阶段 Go；**基于 7be5dc6**，临时任务及 home latch 已验 | 先处理仲裁依赖；不能把两个分支当独立无依赖变更重复迁入 |
| `feature/posture-aware-motion-constraints-2027@b326341` | 独立基于 main；16 个定向测试记录通过 | 六姿态参数仍继承 baseline；需与最终 Mission/profile 集成后再实测标定 |
| `integration/hws-shadow-substrate@6e8aa49` | shadow-only 选择性迁移；显式关闭，不发 TF/goal/cmd | 不含完整 local_scan adapter/导航 consumer；未作 production 接受 |
| `experiment/dynamic-surface-members@b440138` | 继承 shadow；9 项 legacy WIP 已保存为研究代码 | **Research / WIP，非已验收功能**；不因远端保存升级算法 Go |

三项比赛分支的验证文档中 `Pushed:false` 是验证阶段快照；本轮 origin 已有对应固定点，
当前应描述为“已远端保存、尚未 main 接受”，不是资产未保存。HWS/Z 从文档重构前基点分出，
任何后续集成需遵守 main 新文档布局和各分支接口，不整体恢复旧文档。

审计期间另有 `codex/zlocalization-upstream-parity-20261024@7999717` 和
`experiment/omni-chassis-feasible-region@d37f8d6` 并行工作区出现未跟踪开发文件；
它们没有已完成提交可供本轮裁决，不列作已验证候选，不读取/修改其 WIP，也不替其冻结。

### 冻结、manifest 与 active docs 一致性

| 记录 | 实查差异 | 本轮处置 |
| --- | --- | --- |
| 当前 candidate manifest | FAST pin 仍写 69f107，实际 main gitlink 是 9aa8c79 | 更新 pin、最终修复来源、Livox pin 和独立回归来源；与实际 gitlinks 对齐 |
| runtime/chassis/新车软件 contract | 仍写 AUD-003 未迁入/原 transport 缺守卫 | 改为 dry-run 软件已集成，真实正授权仍未完成；不改变硬件 gate |
| 验收 YAML reason | 仍称 dry-run 守卫未进入候选 | 更新说明；真实 collect_preflight 软件项 PASS，整体 MODIFY、下一阻塞第 4 步 |
| 验收 YAML 文件清单 | 所有引用文件均存在 | **没有路径缺失，无需修路径**；不因本轮文档检查推断 STOP |
| 10-12/13/15/19/20 冻结 | 其旧车型 refs、69f pin、“仅本地”等描述属于各自历史时点 | 保留原报告；新旧仓 provenance 和本表提供后继解释，不重写历史测试事实 |
| 迁移来源 manifest | 251 项路径全存在；246 项仍同 SHA256，5 项在 d37f8d6 随文档重构改链接/路径引用 | 保留来源 hash；明确是导入快照清单，非当前树 checksum 承诺 |
| 5 项来源 hash 差异 | dynamic full_history、temporal_mpc_architecture、navigation_validation_status、neu second_audit、stvl_autonomous_summary | 已查对应 Git diff，均来自文档重构；不称源码/研究结果丢失 |
| provenance 的旧本地仓/唯一 WIP/raw 风险 | 原目录已退役；dynamic WIP 有独立新分支；R4 补丁在 legacy 最小归档；raw 未整体迁入 | 增加当前阅读边界；raw manifest 只留指纹，不能假称仍有原目录/完整副本 |
| 旧远端恢复入口 | 本轮旧 Gitee HTTPS ls-remote 返回 HTTP 423 / Repository blocked；旧 GitHub 的固定源码树与目录仍可读取 | 不把历史 Gitee 恢复成功当作今天可恢复证明；未下载大型历史或逐项验旧 refs |
| 原 10-15 导航冻结 | 写至至少 10-29 且不自动恢复 | 本轮有用户明确清债授权，仅做指定整改；不据此解冻 R1–R4/Temporal/Task 1 |

## B. 本轮已解决项与有效验证

1. **AUD-034**：处理正常 `KeyboardInterrupt/ExternalShutdownException`，使用
   `rclpy.try_shutdown()`；不吞掉其他异常。改动只在 main 的 mapping session/sampler 入口。
2. **AUD-044**：分析/地图核验共用的 trinary 分类改为严格比较，阈值等值留 unknown。
3. **状态债**：同步 candidate manifest、runtime、chassis/new-car contract、验收说明与 provenance，
   建立此 61 项单一对账入口。历史 001/007/020/038/050/059 的软件完成状态得到明确登记；
   030/046 只关闭已验证的 bundle 范围。

验证环境为既有 `rm2027_navigation:humble` 镜像 `81b325bebf2f`，禁网、私有 IPC、
非 root、cap-drop ALL、无设备、2 CPU/2 GiB，源码只读；未安装依赖或重建镜像。

| 检查 | 实际结果 |
| --- | --- |
| 修前复现 | 两个 negate 阈值用例均失败；两个节点 × SIGINT/SIGTERM 共 4 次均 exit 1、带 traceback |
| 相关 pytest | `20 passed, 1 skipped`：map_quality、mapping_pause_contract、hardware_acceptance；跳过的是未随新仓打包的旧车 field map signature |
| 修后实际退出 | 两节点 × 两信号，4/4 exit 0，无提前退出、无 traceback |
| 独立地图 oracle | 复用原审计四份 256 灰度 fixture，编译调用真实 Humble `nav2_map_server::loadMapFromYaml`：**1024/1024 格一致，0 mismatches**；不创建 DDS 节点 |
| 真实 preflight | 软件包/文件无 FAIL，motion_authority PASS；6 个硬件/配置 gate 保持 BLOCKED；decision=MODIFY、next_blocked_step=4 |
| pin / manifest | 当前两 gitlink 与 candidate manifest 相同；历史来源 manifest 251 项全存在，5 项后继文档差异已解释 |
| Git | diff whitespace 检查通过；本轮无源码依赖 pin、公共消息或 motion gate 行为变更 |

最低复现（同一 Humble 环境，源码 PYTHONPATH 指向本分支）：

```bash
PYTHONPATH=src/rm_map_tools:src/rm_system_monitor:$PYTHONPATH \
  python3 -m pytest -q src/rm_map_tools/test/test_map_quality.py \
  src/rm_map_tools/test/test_mapping_pause_contract.py \
  src/rm_system_monitor/test/test_hardware_acceptance.py
# 两个入口分别执行，启动后分别发送 SIGINT/SIGTERM；期望 exit 0、无 traceback。
PYTHONPATH=src/rm_map_tools:$PYTHONPATH python3 -m rm_map_tools.mapping_session_node --ros-args -p autostart:=false
PYTHONPATH=src/rm_map_tools:$PYTHONPATH python3 -m rm_map_tools.pointcloud_sampler_node
```

本轮临时 oracle、退出 probe、XML/短结果保存在 `/tmp/rm2027_debt_round2_validation`，
不把可重建构建产物或重复日志纳入 Git。10-21 的 110 项和其他分支验证仅复用已有报告，
**没有在本轮重跑，也没有将其改写为本轮通过**。首次容器因默认工作目录落在只读挂载下未启动；
显式设置工作目录后复现/验证完成，没有修改运行代码来适应容器。

对账自身检查：61 个 AUD 编号唯一且完整；本轮改动文档的相对链接全部存在；
两份 YAML 可解析，`git diff --check` 通过。

## C. 仍可纯软件推进

按实际需要选择，不视为本轮继续开发授权：

- 接受并集成仲裁 → 最小比赛 Mission 的依赖链，随后整合独立 posture profile；候选各自 Go 不等于组合 Go。
- 014/015：readiness 的 source-age 与 gate covariance 数学合法性；不调整实车阈值来过测试。
- 060/061/041/055：YAML/CLI 优先级、GICP producer/frame 依赖、启动重锚与实际 velocity 路由，分别形成小任务。
- 若确需 managed mapping：006/010/033 的有界 stop/reset/save 事务与共同切点。
- 005 的 PCD 完整加载预检；023 的可选 STVL 安装声明；029 的权利人许可决定。均按启用/发布需要推进。
- Z native 前端接入属于独立软件范围，当前明确冻结，不以“可软件做”自动解冻。

## D. Hardware-blocked：acquisition checklist

以下均**未执行/未通过**；仅列采集包和接受条件。首先使用已有
[八步硬件验收](../new_car_hardware_acceptance_20261012.md)，再按选定 profile 前进。
不能为获得 GO 而填造 calibration/map/mode/stop 字段。

| 采集 gate | 必须保留的数据 / 元数据 | 接受条件与停止点 |
| --- | --- | --- |
| 机械/坐标前提 | 实际 DOF、base/gimbal/LiDAR/IMU 轴、实测外参和 home；独立机械角与 chassis heading 定义/boot/reset；设备 identity、固件、标定版本 | 先确认独立观测与刚体关系；TF 占位值或两种 heading 定义不明即停止 |
| source 时间与驱动 | raw CustomMsg/IMU、点 offset/timebase/type；Livox callback/聚包 provenance；V2 heartbeat、原 MCU tick/boot/reset、offset revision、host ROS/system/steady 时刻；掉帧/跨 boot/重连/退出和 backlog | 先做真实 provenance sanity 与目标机连续录制；测跨源误差，header 一致不算物理同步；054/031/052 不用 toy 数据代验 |
| 定位 prior/query | 独立物理采集的 A prior/B query 原始流、动态关节/heading、startup/home、同步标定、地图 revision、独立可核位置/姿态参考与退化场景 | 不共用估计状态/cache、不从 A 裁剪 B；分别报告精度/错误地点/恢复/实时性；Task 1 仍 DATA_BLOCKED |
| 最终授权与停车 | ESTOP/manual/disabled/watchdog；host permit/编码、serial queue/write、MCU 收到/接受/执行、轮速/电机使能、物理停稳视频及统一时间线；USB/host 死亡、重启和新 session | host zero、write 成功、ACK、物理停车分别计时；旧任务不得复活。当前真实正授权 profile 不存在，先台架独立路径，不启动 ROS 自主运动 |
| 四全向轮/六姿态 | FL/FR/RL/RR 轮序/极性/滚轮方向、轮径/轮位/质量/载荷；MCU clamp、功率限制、各姿态实际 vx/vy/wz、加减速、制动/停止距离 | 参数来自测量；posture baseline 继承不是六组已标定数据；物理停止前提未闭合不得地面自主测试 |
| 地图/感知/导航 | 实测 footprint、独立地图原点/landmark、真实 AMCL/GICP 对齐、障碍标尺/高度/自滤/盲区/清障/丢流、目标机负载 | 顺序通过前置 gate 后才短距离低速 Nav2；Voxel 先验，不自动启 STVL、dual 或 Mission |

有真实硬件后，定位第一任务固定为 **Hardware Acquisition Preconditions Check**；
通过后才能录正式 prior/query。采集仪表候选的 Instrumentation Go 不改变这个顺序。

## E. 推荐下一批任务（5 项）

| 顺序 | 有界任务 | 完成判据 |
| --- | --- | --- |
| 1 | 接受本轮 034/044 与状态同步改动 | 审阅此隔离 diff，采用时保留相同最小验证；不夹带其他功能 |
| 2 | 仲裁 + 最小 Mission 的 main 集成收口 | 按 7be5dc6 → f141eef 依赖顺序迁入；实际采用的配置下 lease/终态互斥/临时任务回归通过，仍不授硬件正准入 |
| 3 | 060/061 定位入口合同整改 | YAML/CLI 优先级可审查，derived joint 来源正确；GICP producer 与 raw/canonical frame 一致，缺依赖组合明确拒绝；软件 smoke 通过 |
| 4 | 014/015 诊断与质量输入小修 | 旧/未来 odom 不能刷新 readiness；合法 covariance 正对照和非对称/非 PSD 反例可判定，保持状态合同 |
| 5 | 硬件到位后的 acquisition 前提检查 | 完成 D 的机械/时钟/来源/录制 gate；不通过则保持 HARDWARE_BLOCKED，不直接采正式数据或解冻 Z/Task 1 |

posture 与 managed-mapping 事务可按实际使用需求排在后续；不为已冻结控制器、未选
async/adaptive 或已拒绝地图清理路线建立新开发阶段。当前无 Deployment Go。
