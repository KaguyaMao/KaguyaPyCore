# KaguyaPyCore 与履带物理 MCP 记录集成

更新时间：2026-10-20

## 所属关系

履带车型计划和批准状态属于 SuperbWarfare；KaguyaPyCore 只记录通用核心 API、线程契约、
地形碰撞、`TrackRun` 和原生测试证据。核心库不得维护第二份车型状态数据库。

SBW 权威记录是 SuperbWarfare 仓库内的 `docs/physics/records/events.jsonl`。
该账本也记录已安装材料凸体的只读距离 API 及其原生验证。
解后接触的双侧世界见证及关卡结果也沿同一账本记录。 [接触合同](SOLVER_CONTRACT.md#contact-solver)
该工作树当前对应 SBWRP 仓库；schema 的历史项目名 `SuperbWarfare` 保留兼容。
跨仓库引用写成 `SuperbWarfare:docs/physics/records/events.jsonl`，不写本机绝对路径，
也不写依赖相邻检出目录的 `../SuperbWarfare/...`。

## 必须同步的核心事件

2026-11-18通用[ARTICULATION_API](ARTICULATION_API.md)、求解器行为保持整理、接触
活动分支求导和Float姿态根因记录同步到SBW账本。MCP发现仍为空，写`unavailable`；
没有数据库导入。Core/SBW工作树未提交，未发布生产native或切换频率。

2026-11-09：1.4.8 子步诊断 API 以及独立移动端点 JNI 实验记录至 SBW 事件账本；
MCP resources/templates discovery 仍为空，`mcp_sync=unavailable`，未写入数据库。

- `TrackRun` API 新增或语义变化；
- `PhysicsJoints` 单位、阻尼、自由度或 native wrapper 改变；
- PhysicsLevel 线程、子步、快照、terrain lifecycle 或通用逐帧诊断 API 改变；
- 通用插值 API 变化；
- Libbulletjme 版本、native flavor、平台哈希或加载规则改变；
- T0/T1 原生测试新增、失败、修复或验收条件改变；
- 普通 voxel/AABB 地形行为变化。

事件至少包含核心库 commit、API 文件、SBW 受影响阶段、测试命令、平台/native 版本，以及
是否需要重新验证车型批准。MCP 不可用时，仍向 SBW ledger 追加 `core_commit` 并标记
`mcp_sync=pending`。

## 跨仓库工作流

```text
核心库改动
  -> 更新 KaguyaPyCore docs/ 和 physics-core-support / track-run-api Skills
  -> 运行核心 T0/T1 测试
  -> 追加 SBW physics event（core_commit + 下游影响）
  -> SBW 受影响阶段回到待复核
```

核心物理语义改变会使依赖该语义的 SBW 车型测试回到 `candidate`，不能沿用旧测试绿灯。
1.4.4 solver contract 的实际测试、制品版本和下游复核状态追加到该账本，旧事件不改写；
已由维护者撤回的下游状态/计划文档不自动恢复。
MCP index 是只读投影；完整 workflow 见 SuperbWarfare 仓库内
`docs/physics/MCP_OPERATIONS.md`（引用形式：`SuperbWarfare:docs/physics/MCP_OPERATIONS.md`）。

## 不记录的内容

- 车辆批准和实机确认，属于 SBW。
- 高度场、`SUPPORT_PAIR` 或楔面事件，这些方案已撤销。
- 车型资源、模型骨骼和渲染状态。
