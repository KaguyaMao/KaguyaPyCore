# 地形碰撞

更新时间：2026-11-15
范围：通用 Minecraft voxel/AABB 地形。车辆地形策略见
`SuperbWarfare:docs/physics/ARCHITECTURE.md`。

## 三阶段构建

1. 主线程：`SectionSnapshot.snapshotFromChunk` 遍历指定区段，复制 voxel collision AABB；
   快照不持有 `BlockState`、Level 或 Chunk。
2. Builder：`TerrainShapePlan.build` 三维合并完整方块，再对非完整方块做精确坐标扫描并集。
   `exactBoxes` 保留 double 边界，`boxes` 是原有 Float 中心/半尺寸视图。
3. 物理线程安装 `TerrainBoxCache` 合并后的精确并集。每个长方体各有一个零质量刚体及盒形。

这条边界保证 builder 不访问 Minecraft 世界，物理对象也不在 builder 或主线程创建。

## 坐标

计划边界相对于区段中心 `(8,8,8)`，加上 `section.minBlock + (8,8,8)` 还原世界坐标。
可选双精度 Level 直接从 `exactBoxes` 的跨区段并集计算盒中心与半尺寸，按 double 送入
零边距 `ExactBoxShape` 与刚体位置。默认世界使用单精度 `BoxCollisionShape`。
[验证](TESTING.md#双精度-level-的真实方块盒)

## 激活和预取

请求 `DRIVABLE` 或属于 `CHASSIS` 的动态/运动学刚体会生成激活 AABB。主线程据此：

- 横向预取周围一区块；
- 纵向预取 body 所在区段上下各一区段；
- 对膨胀后 AABB 覆盖的已建区段统一合并，加入 Bullet world；
- body 远离后移除原生碰撞盒，保留缓存范围内的 detached 计划；超出保留范围后淘汰。

纵向限制避免为 5×5 区域的整个世界高度一次创建数百个地形刚体。

## 失效与网络

- `ServerLevelMixin.onBlockStateChange` 标记对应区段脏。
- 区段 revision 防止过时异步计划覆盖较新方块状态。
- 新构建会取消旧 future；即使取消来不及，revision 仍会丢弃旧结果。
- 服务端每次最多发送 4096 个脏区段到对应维度客户端。
- 客户端网络 handler 回到客户端执行队列后再标记本地地形脏。

区块卸载会取消 section build、递增 revision，并在物理线程重新规划剩余激活区段的并集，
拆开原来跨越卸载区段的盒。Level 销毁统一清空碰撞盒、计划和 builder executor。

## 当前形状策略

合并前后并集严格相同：允许合并完整方块、同高半砖、完整公共面的局部盒；楼梯、栅栏、
墙、孔洞、边点接触和微小缝隙仍按真实边界表达。重叠盒和 T 形分区先按原始坐标分割，
再沿完整横截面反复贪心合并；结果不重叠，不承诺全局最少盒数。

跨区段碰撞盒由 manager 的统一宿主持有，不能再按一个 section 的 owner 删除。
`TerrainBoxCache.sources` 保存所有激活来源区段的 revision。只在来源变化时重规划；
double 边界完全相同的盒复用原刚体和接触。新盒全部创建并加入后，再移除消失的旧盒；
同一物理线程两次 solve 之间完成，revision 锁覆盖替换与 applied snapshot 提交。
新增入世界失败会移除本次新盒并保留原几何。已知空区段仍可 built/ready，不需要原生盒。

默认世界的盒 margin 为 `.001 m`。精确并集检查之外，原生测试覆盖射线、扫掠法线/表面高度、
接缝静态承载、编辑和卸载；不通过改变接触法线、扩大体积或人工支撑保持承载。

**并集内部面（SuperbWarfare 决定 D8，2026-11-24）。** 合并盒之间的公共面不在并集边界上。物体在公共面附近深压入时，
窄相可能把公共面当成最近穿出面，报告水平法向（99A 首碰压入 73 mm，履带角越过 z = −3 的公共面 61 mm，得到
(0, 0, 1) 法向和 137,972 N·s）。`internal_face_contacts.h` 的 `removeInternalFaceContacts` 在材料求解入口、
私有试算入口和公开流形发布前，删除落在被覆盖面上的接触点：盒上见证点投影到原面，沿精确面轴向外的射线
从同一物体本组接触的另一个零质量静态盒内部开始（区间 entry ≤ 0 < exit，按安装边界精确比较，不留余量）。
棱边与顶点法向、外侧为空的面、任何真实缝隙（含 1e-10 m 与 2⁻⁴⁸ m）上的接触保留。该处理不改法向、深度和冲量，
只去掉并集内部的伪接触；承载仍由覆盖盒在真实边界上的接触提供。
默认SubSimplex射线带平方距离1e-4提前结束阈值，盒尺寸变化可造成毫米级查询差异；
严格外表面对比用原生GJK射线，生产查询标志不变。并集等价不代表浮点查询输出逐位相同。

## 车辆地形边界

核心库不提供车辆高度场。以下内容不属于本文件范围：

- `LocalHeightField`、`TerrainSupportField`、`HeightFieldContact`。
- `SUPPORT_PAIR`、`HEIGHT_FIELD`、`SLOPE`、`RUN_BLOCKS`。
- 固定楔面、按车长坡长和车辆台阶辅助。

这些接口在 D1 清理后退出活动路径。车辆台阶辅助由 SuperbWarfare 独立实现，见
`SuperbWarfare:docs/physics/ARCHITECTURE.md` 和
`SuperbWarfare:docs/physics/LEGACY_CLEANUP.md`。

## 清理后要求

- `DRIVABLE` 只包含普通地形位。
- 区段构建只创建 voxel/AABB 地形刚体。
- 不安装高度场支撑对或楔面。
- 车辆和普通刚体使用同一套地形碰撞。

## Detached region snapshot（2026-10-28）

`Level` 逐方块读取只允许发生一次：在 `SectionSnapshot.snapshotFromChunk` 里。除它以外，
任何消费方都只能读缓存下来的不可变快照。

```kotlin
val result = terrainManager.snapshotRegion(bounds)   // Ready | Missing
when (result) {
    is TerrainRegionSnapshotResult.Missing -> /* 等待，不建部分几何 */
    is TerrainRegionSnapshotResult.Ready -> build(result.snapshot)
}
```

`TerrainRegionSnapshot`：

- 只含普通值与 `SectionSnapshot`；没有 `Level`、`LevelChunk`、`BlockState`、Bullet 对象。
- `revision: TerrainRevisionToken` 是各 section revision 的稳定混合，用来证明建出来的几何
  就是求解器看到的那一份。
- `sections` 与内部列表防御性复制并排序。

`snapshotRegion` 是严格的：任一被覆盖的 section 缺失、`inactive`、仍在 `dirtySections`、
或 `appliedRevision != revision`，整块区域返回 `Missing`。它不会返回部分区域，也不会退化为
读 `Level`。空 section 是合法 ready，不是 missing。

## 外部区域请求

有些消费方不与方块地形碰撞（履带车有自己的局部 mesh，刚体 mask 排除了 `TERRAIN`），
因此不会出现在激活查询里。它们必须显式声明需要的区域：

```kotlin
terrainManager.requestRegion(consumerId, bounds) // 主线程，每 tick 续期
terrainManager.releaseRegion(consumerId)         // 消费者关闭时立即释放
```

请求按稳定消费者 ID 管理，参与 `sectionsToBuild`、`sectionsToRetain` 与 active 集合。
消费者关闭时应调用 `releaseRegion`；TTL 仅作为异常退出保护。

几何来源仍然是 `SectionSnapshot`；`requestRegion` 只决定哪些 section 需要构建与保活。

## Revision validation and section build ordering

`revisionTokenAt(bounds)` 返回完整 section/revision map，且仅当覆盖区域每个 section
均 active、已应用、clean 并持有匹配的 applied snapshot。`withRevisionToken(bounds, token) { ... }`
在短暂回调期间锁住 revision 边界，供物理线程执行局部 mesh proxy swap；方块失效、section
替换和外部 mesh 安装使用同一边界，避免“验证后、安装前”地形 revision 被推进。

每个 manager 的 terrain revision 单调递增，section 淘汰后重建也不会复用旧 revision。
每个 section 同时至多一个 snapshot/build/apply；新编辑会使旧 build 失效，旧计划不能替换
当前 solver 几何。完整的新计划可用后才重规划统一缓存并提交 snapshot。
