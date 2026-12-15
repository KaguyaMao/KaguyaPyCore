# 物理 API

更新时间：2026-10-22
范围：通用 Bullet 能力。车辆专用逻辑见 `SuperbWarfare:docs/physics/`。

显式加载的双精度多体 API 提供多体定义、入世界前初态、实际点运动学、同树聚合惯性响应、
材料表面映射和已安装凸体的只读距离。[ARTICULATION_API](ARTICULATION_API.md)

共同非线性世界步进仍在验证。[NONLINEAR_STEP_CONTRACT](NONLINEAR_STEP_CONTRACT.md)

## 工作树 NativeConstraintRows 接入候选（2026-11-10）

`physics.constraint.NativeConstraintRows`在单个`PhysicsSoftSpace`中安装通用多体行，
采用同一物理线程创建、更新及关闭；先把全部独立动态体加入世界，关闭会话后才能移除
参与体。底层每个世界仅允许一个原生会话，重复安装明确失败且回滚新建的零行岛连接。
参与体要求单位linear/angular factor；地形等待时先close，恢复factor后重新创建。
现有Bullet接触/普通关节继续参与原生迭代；不支持多线程岛池、静态/kinematic参与体。

行系数每体linear3/angular3，bounds每行target/lower/upper；`setCompliance`紧随
每次`update`，单位为速度/冲量。可变长接触另需真实表面坐标、端面/来源/截面和对端
半空间图，零长碰撞由调用方显式安装EmptyShape且保持材料质量/惯量。
此API尚未作为新版本交付，下游完整运行时和Windows仍待验证。

2026-11-15 工作树增加 `WorldConstraintRows.attach(space,bodies)`：每个world共用一个
`NativeConstraintRows`，每个机制独占自己的动态体和行/端面/接触映射。各setter只替换
脱离调用方数组的候选值，`commit()` 安装完整快照；失败恢复先前已提交状态。跨机制接触在
同一次求解交换反作用；关闭一个block重建剩余块，最后一个关闭恢复原solver。
刚体不能重复归属，factor锁定或移除刚体前须先close；世界恢复前所有block先close再rebind。
当前零行岛连接把已准入体放在一个岛内，独立Jacobian块保留稀疏消元，但不是按接触岛拆分
的最终性能实现。每个block的`impulses`/`contactImpulses`按本机制体序返回；后者末四项计数、
`blockStats`、做功与动量审计总量是全世界统计，不得标为单车统计。仍需实体多车承载/驾驶验收。

2026-11-15 工作树新增 `setProjectedBounds(true)`：有限冲量行与双边连接在同一次原生
迭代中求解。未饱和的柔性行留在整块内；遇到限力时更新有效集合、重新分解并重建接触
响应，受限行携带全部双边反作用。单向行程限位可使用零compliance及单侧冲量界。
接触不因弹簧饱和而缩放到零。默认关闭保持旧调用语义；不是位姿/速度事后投影。

2026-11-15 工作树新增 `surfaceVelocity(participant, worldPoint)`：在物理线程读取已提交
变形表面在真实接触点的世界速度，尚未加入本次外力积分。`NativeConstraintRows`使用会话
体序，`WorldConstraintRows`使用本owner体序；另一owner退出后自动重排，pending setter
不影响查询。该映射与法向/摩擦冲量反作用共用同一个原生函数，包含移动端面位置、独立
端面旋转、共同法线来源以及对端裁切反作用；不修改刚体位姿或速度。零长/未配置表面返回
材料刚体该点速度，不创建表面。非零表面保留原三维端面投影>=.2检查。关闭会话、错误
体序、非有限位置或离开端面chart明确拒绝。只查询一个表面及其来源，不逐接触扫描全世界。
Core v174原生47/47、发行入口及共享服务6/6、普通测试183/183通过；下游待同依赖复核，
不构成自由落体精度、带载角点瞬切或二维摩擦修复完成。

工作树 `setCoupledFriction(true)` 将同一真实接触点的两条切向行配对，使用含交叉项的
2×2有效逆质量，在 `|lambda_t| <= mu * lambda_n` 圆盘上求最大耗散解。启用时必须使用
世界双切向模式。默认关闭，`WorldConstraintRows`共享服务显式启用；本服务的调用方须
提供完整Coulomb系数，不再按独立标量方框除sqrt(2)。没有双切向或另一动态接触体未准入
时该接触保持原有Bullet路径，调用方不能把它解释为已耦合的圆盘。

二维行使用与法向相同的变形表面反作用，包含连接约束的完整响应。限力触发时更新有效
集合、重新分解并重建法向/切向缓存。零有效逆质量仍保留连接反作用，不能用自由刚体
响应替代。每个接触点的圆盘只约束该点；不是整个owner或载具一侧的总电机/制动预算。
法向和二维切向缓存包含全部参与体反作用，不筛除小系数。每步重建数值响应，拓扑、
法线、惯量或限位有效集合变化不能继续使用旧响应。零摩擦接触保留法向求解。
v184原生52/52、普通183/183通过，包含锁住切向平移/接触力臂转动时的零秩反作用；
共享发行入口包含在普通测试中。SBW v371同依赖真实Level7/7和原客户端编译准备通过；
v372基本189/194、5失败、0跳过，新增反向零摩擦目标8.963651mm，v373定向复现相同。
SBW仅张力路径修正后v375基本190/194、4失败、0跳过，反向4.668939mm通过；v376同版
真实Level7/7及原测试客户端编译准备通过。原四项物理失败和完整worker超预算保持。

工作树新增 `pointSeparation(participant, worldPoint, radius)`，读取当前刚体上已经安装的
凸形状及compound子形状变换、margin，返回点球到各子体的最小带符号分离量；空形状
返回正无穷。重叠compound内部取各子体最小值，不是整个并集的最短退出距离。查询
不创建探针刚体、不修改材料状态或候选chart，owner退出后仍用本owner体序。已保留
完整裁切面的凸包使用真实面/边解析距离，避免EPA在亚毫米薄段内部误报正号；其余
凸体使用Bullet查询，非凸或计算失败明确拒绝。非有限输入/负radius/错误体序同样拒绝。

穿透恢复存在stock split仅移动碰撞体、绕过机构约束的缺陷：最小负例在零物理速度下
单独移动被捕获体3mm。把该恢复移入完整法向真实冲量的候选，虽通过原生55/55和普通
185/185，却在SBW真实Level静载2.954秒出现无有限裁切体积并隔离，结构6/7。因此
该恢复候选已撤回生产，仅实验入口可显式启用以保留负例/来源反作用/范围测试，生产
无启用API且维持原路径。按实际距离直接退休支撑的下游候选也已撤下；两项缺陷均未
修复完成。构建使用本次生成扩展时，暂存资源显式依赖原生构建，防止同一Gradle调用
把重建前旧库装入JAR；产物hash必须单独核对。

`PhysicsLevel.addWorldRebuildParticipant` 在物理线程注册：`beforeWorldDestroy` 在旧世界
仍有效时释放原生会话，`afterWorldRebuild(world)` 在刚体、关节、地形重新加入后绑定新世界。
回调不应提交异步工作；抛错会拒绝恢复。普通关闭仍使用shutdown participant，注册者关闭时
必须dispose此订阅。该API不自动重建调用方会话或恢复车型状态。

构建时显式`-PconstraintRowsLibrary=<built-runtime-library>`将独立运行库及SHA256
资源加入Core；未提供时不携带该适配器。开发覆盖为`spark.physics.rows.library`，
与实验入口`spark.physics.endpoint.library`独立。运行库锁定Libbulletjme23.2.0单精度。

## Solver contract（1.20.1-1.4.4-solver-contract）

只读 `PhysicsLevel.stepProgress` 的 `requestedSteps` 统计 60 Hz 请求步。
`completedNanos` 在原生调用返回后计入已积分时间，进入 Post 后抛异常的步也计入。
`pendingSteps` 不含已经取入批次的工作。`lagSeconds` 使用请求时间减已积分时间，
因此包含批内尚未完成的时间和失败未完成时间。
它不能单独区分地形暂停、游戏暂停和吞吐不足，需同时读取状态、地形等待与帧计时。
在原生Post回调内读取时当前子步尚未计入完成数；该计数不会改变dt、追赶调度或物理状态。

`NativeConstraintRows.setStationFrames` 的 source=-1 时不旋转法线，pivot为静态世界切面点；
默认零pivot保持原语义。结合 `setSharedCutNormals`，该点用于共同切面转动的接触力矩臂。
source>=0时pivot仍为对应来源刚体的局部坐标。所有非零端面继续要求三维方向投影绝对值>=.2。

1.4.8 (`substep-stamp`) 新增 `PhysicsLevel.substepStamp` 与 `ContactSnapshot.substepStamp`。
`SubstepStamp(epoch, baseStep, subdivision, subdivisions, substep, dtSeconds, simulationSeconds)`
在每次 native update 前生成，其 Pre/contact/resolved/Post 共用同一值；`subdivision` 从 0 开始，
`substep` 在同一个 Level 生命周期内逐次尝试递增，`simulationSeconds` 是已积分时间，
`completedSeconds` 是本次尝试积分后的目标时间。世界恢复后 epoch 增加，已积分时间保留。
批次内尚未开始的固定步重新入队，已执行的回调不自动重放。
首步前 stamp 为 null。旧 `ContactSnapshot.physicsFrame` 和 `tickCount` 保持 60 Hz 基础步语义，
不能当作细分求解唯一 ID。此版本扩展数据类构造器，依赖方必须重新编译。

1.4.7 (`contact-dispatch`) 保留 1.4.6 的固定步欠时，按刚体事件订阅状态构造接触快照；
未订阅的 body 不再生成 Contact/ResolvedContact 数据。全局接触事件、订阅者回调时点和字段不变。

新增 `PhysicsLevel.solverSubsteps`（owner 最大请求，1..8）、`solverIterations`
（owner 最大请求，10..200）和 `stepSeconds`（当前原生 dt）。调用 `request(owner, count)`，
在失败回滚/关闭时 `release(owner)`；Level teardown 清空并关闭请求管理器。
`tickCount` 保持 60 Hz，Pre/contact/resolved/Post 每个细分 update 执行。
世界默认启用两个切向摩擦行；已有 conceived/processed 回调和求解后快照继续使用。
完整单位、边界和采样规则见 [`SOLVER_CONTRACT.md`](SOLVER_CONTRACT.md)。

## Detached 地形缓存（1.20.1-1.4.3-physics-metrics 工作树）

`PhysicsChunkManager.requestRegion(consumerId, bounds)` 在游戏线程续期一个消费者的区域；
`releaseRegion(consumerId)` 在关闭时释放。`snapshotRegion(bounds)` 返回完整 detached
`TerrainRegionSnapshot` 或 `Missing`；已知空 section 可返回 Ready，缺失/脏/未应用 section
必须等待。`revisionTokenAt(bounds)` 只读取缓存元数据，适合跨线程验证，无几何复制。

物理线程通过 `withRevisionToken(bounds, expected) { ... }` 在同一 revision 锁内校验并提交
短暂的碰撞体替换；不匹配返回 null。回调不得等待游戏线程、执行异步任务或读取世界。
region request ID 由调用者保证在同一 manager 内唯一；车型、mesh 规划、坡面和接触策略属于消费方。
完整语义见 `docs/TERRAIN_COLLISION.md`。

## 获取关卡和实体宿主

Java：

```java
PhysicsLevel physics = SparkPhysics.get(level);
PhysicsHost host = SparkPhysics.host(entity);
```

Kotlin：

```kotlin
val physics = level.physicsLevel
val bodies = entity.allPhysicsBodies
```

Mixin 未生效时 API 会抛出带目标类名的异常，而不是静默返回空对象。

## 创建与加入刚体

2026-11-15 工作树变更：实体必须显式实现 `physics.PhysicsVehicle`（包含脱离的载具组件）
才能被 `trackEntity` 纳入逐子步调度。普通实体加入世界不再创建运动学 AABB，不采集其姿态，
不发送逐子步实体事件。`SkipDefaultPawn` 仅保留旧源码兼容，已没有自动 pawn 创建路径。
`owner` 赋值、`attachToEntity` 和 `addBody` 拒绝非载具 Entity；通用非实体宿主、地形和
测试用独立物理体仍可使用。`CollisionObjectEntity` 的自动创建/加入也需要此显式准入。
SBW 的 `VehicleEntity` 与 `TurretWreckEntity` 已适配；依赖方需要重新编译。

原生 shape/body 必须在物理线程创建：

```java
CompletableFuture<PhysicsRigidBody> future = PhysicsTasks.call(physics, () -> {
    PhysicsRigidBody body = new PhysicsRigidBody(new BoxCollisionShape(.5f), 10f);
    body.setPhysicsLocation(new Vector3f(0, 80, 0));
    body.setCollisionGroup(CollisionGroups.PHYSICS_BODY);
    body.setCollideWithGroups(CollisionGroups.TERRAIN);
    PhysicsBodies.setName(body, "crate");
    physics.addBody(body);
    return body;
});
```

移除也使用 `physics.removeBody(body)`；该方法可跨线程调用并会排入物理队列。移除时 Spark
owner 和运行时监听器会清理。

`addBody`/`removeBody`/`addJoint`/`removeJoint` 在物理线程上同步执行并把异常抛给调用方；
从其他线程调用时返回 `CompletableFuture`，关闭竞态中以异常完成，而不是静默丢弃注册。

## 碰撞组

- `NONE`：不主动匹配任何组。
- `TERRAIN`：Minecraft 地形静态刚体。
- `PHYSICS_BODY`：普通动态刚体。
- `PAWN`：保留旧碰撞位；不再自动生成实体代理。
- `TRIGGER`：传感器。
- `CHASSIS`：载具车体。
- `WHEEL`：悬挂轮。
- `ALL`：全部位。

`collisionGroup` 表示本 body 所属位，`collideWithGroups` 表示它希望碰撞的位。要获得地形，
动态 body 的 mask 必须包含 `TERRAIN`。地形静态体自身的 mask 可以是 `NONE`：
`PhysicsWorld.needsCollision` 仍允许动态体与地形接触。

载具自己管理刚体与关节的创建和清理；标记 `PhysicsVehicle` 本身不会创建额外代理。

## 关节

`PhysicsJoints` 提供 `New6Dof` 辅助：

- `setRotationMotor(dof, axis, velocity, maxForce)`：通用角电机，velocity 使用约束坐标。
- `wheelSuspension(...)`：约束 Y 为悬挂行程并启用内置弹簧，X 为滚动轴。
- `guidedWheelAxle(...)`：同样的行程/轮轴，但关闭内置弹簧。
- `applyPairedForce(bodyA, bodyB, upWorld, forceN, anchorWorld)`：成对力数值原语。
- `setTravelLimits(dof, min, max)`：本帧收紧 LIN_Y 行程。
- `springBetween(...)`：仅平移弹簧，锁定旋转。
- `PhysicsBodies.setAnisotropicFriction(body, vec, mode)`：各向异性摩擦。

### 轴限制：`lock` / `limit` / `free`

三个辅助写的是 Bullet 的六轴限位，语义必须分清：

| 辅助 | 写入 | 含义 |
|---|---|---|
| `lock(dof, axis)` | `0..0` | 该轴固定在 bind 值 |
| `limit(dof, axis, lower, upper)` | `lower..upper` | 该轴在窗口内自由 |
| `free(dof, axis)` | `FREE_MARKER..-FREE_MARKER`（lower > upper） | 该轴无界 |

**`free` 不是“一个很大的有限窗口”。** 旧实现写 `±1e9`，读回的是一个真实行程，
在足够大的位移或角速度下仍会停住，而且调用方无法区分“自由”和“很长的行程”。
Bullet 用倒置窗口表达无界，`PhysicsJoints.FREE_MARKER` 只是该约定的可读标记，
真正起作用的是 lower > upper。

`NativeJointFreeAxisTest` 在真实 Bullet 空间里验证了：六轴读回为倒置窗口、自由线性轴
确实下落、自由角轴确实转动、锁定轴确实保持、非 identity frame 下自由轴仍是**局部**轴。

注意 `free` 只写限位，不改变 motor / servo / spring 状态。需要“只约束、不驱动”时，
调用方仍须显式关闭对应 actuator；`free` 不会替调用方做这件事。

### 逐站悬挂行原语

`PhysicsSuspensionRow` 是车辆无关的一维 SI 弹簧—阻尼原语。它只做数值：

- `SuspensionRowSpec`：单站质量、上下行程、刚度、压缩/回弹阻尼、绝对力上限、
  缓冲块起始比例与指数。
- `PhysicsSuspensionRow.force(spec, state)`：`k·travel + c·velocity + bump`，
  **带符号**，钳制在 `[-MaxForce, +MaxForce]`。
- 符号约定：`travel > 0` 为压缩，返回正力（推开）；`travel < 0` 为下垂，
  返回负力（拉回 bind pose）。被动悬挂是双向的，负向力不能被钳成零。
- `fromSag(...)`：由目标静载下沉和阻尼比反推刚度，避免调用方传入自相矛盾的参数。
- 它不知道轮角色、载荷分配、车型 ID 或悬挂策略；这些属于 SuperbWarfare。

`setRollMotor` 与 `applyOleoForce` 是历史兼容名，已标记 deprecated：前者隐含“+Z 为前进”
的车辆约定，后者隐含某种悬挂策略。新代码应使用 `setRotationMotor` 和 `applyPairedForce`，
由 SBW 决定轴映射与力律。`trackLinkHinge` / `trackLinkCarrier` 同样仅为历史调用保留；
核心不再把“固定一块参考履带板”作为闭链方案。

必须在物理线程创建关节，并用 `physics.addJoint` / `removeJoint` 注册。两者同样在物理线程
同步执行、跨线程排队并返回可等待 Future。

### 关节状态观测

`New6Dof.getAngles(Vector3f)` 返回按 `RotationOrder` 排列的约束坐标（弧度），可在物理线程
读取后作为普通值发布。`TrackRunSnapshot.joints` 即使用该通道，见
[`TRACK_RUN_API.md`](TRACK_RUN_API.md)。

**不要**用 `Constraint.getAppliedImpulse()` 当作关节载荷：本 wrapper 的 6-Dof 约束不维护
该值，无论载荷多大都读回 0，且未开启 `isFeedback` 时会直接抛异常。核心不提供关节载荷
字段，需要载荷时由调用方从接触冲量与施加力推导。

## 通用 TrackRun

通用动态履带运行段 API 见 [`TRACK_RUN_API.md`](TRACK_RUN_API.md)。它只描述物理 link、
pin/hinge、碰撞过滤和 owner，不包含车型、轮角色、模型骨骼或渲染对象。

## 通用插值

物理快照插值见 [`PHYSICS_INTERPOLATION.md`](PHYSICS_INTERPOLATION.md)。它只消费不可变
快照，不访问 native body，不生成渲染对象。

## Body 元数据

Kotlin 通过扩展属性访问：

```kotlin
body.name = "turret"
body.owner = entityHost
body.collideWithOwnerGroups = CollisionGroups.PHYSICS_BODY
```

Java 使用 `PhysicsBodies.getName/setName/getOwner/setOwner`。owner 改变时 body 会自动从
旧宿主表移除并加入新宿主表。

## 实体绑定

`PhysicsBodies.attachToEntity(rigidBody, entity)` 或 Kotlin `rigidBody.attachToEntity(entity)`
会让每帧开始时把 kinematic body 移到实体 AABB 中心。该机制适合非物理实体的代理碰撞体。

需要由物理驱动 Minecraft 实体时，可继承 `RigidBodyEntity`：

- 子类提供 `body`；
- 服务端 `baseTick` 从快照同步位置、旋转和速度；
- 客户端使用 vanilla entity 插值；
- 质量、重力、阻尼、速度、CCD、摩擦等写入 synched entity data 和 NBT；
- `onAddedToWorld/onRemovedFromWorld` 自动加入和移除 body。

## 读取结果

```java
BodyFrame frame = PhysicsBodies.latestFrame(physics, body);
if (frame != null) {
    Vec3 position = frame.getPosition();
    Vec3 velocity = frame.getLinearVelocity();
}
```

`BodyFrame.colliding` 表示该物理帧内收到 processed contact；休眠刚体可能已经稳定接触地面
但本帧为 false，因此持续接触判断应同时考虑位姿、速度或自定义接触状态。

`BodyFrame` 是不可变值：旋转以四个标量保存，读取 `rotation` 返回新对象；`bodyId` 是稳定
身份，可跨线程作为快照键。`PhysicsFrameSnapshot.bodiesById` 提供按该 id 查询的视图，
`bodies`（以 native 对象为键）只供物理线程或兼容路径使用。快照构造时复制集合，插值结果
同时重写两份视图，`epoch` 在物理世界重建时改变且不同 epoch 不插值。

`PhysicsFrameSnapshot.metrics` 是通用性能诊断值，分开记录主线程 terrain request（含合并请求次数和
被 `stepQueued` 合并的请求数；1.4.6 起合并请求保留其固定步数）、实体姿态采集、worker queue wait、worker terrain apply、Bullet update、
嵌套的 pre/post 回调成本、帧末 body capture，以及 body/terrain/callback 遍历数量。它不是硬实时保证，
也不是某个车型的验收限值。

`ContactSnapshot` 附带 `selfId`/`otherId` 与 `physicsFrame`，可在离开物理线程后关联接触；
`impulse` 是作用在 self 上的 N*s 冲量，`closingSpeed` 为沿法向的接近速度。
解后事件 `ResolvedContact.otherPoint` 是接触对侧的独立世界坐标值，单位为米。
两侧订阅者各自收到本侧的 `snapshot.point` 与互换后的 `otherPoint`。旧三参数构造的 `otherPoint` 为 null。
可选双精度 Level 的接触见证、法向和冲量向量从原生流形按双精度采集。
标量 `normalImpulse` 保留 Float 类型。材料点接近速度仍待接入。

静态刚体（地形、零质量 body）不读取线/角速度：Libbulletjme 对静态体的速度 getter 有断言，
核心统一按 `isDynamic` 判断并报告零速度。

## 地形

核心库保留通用 Minecraft voxel/AABB 地形碰撞，见
[`TERRAIN_COLLISION.md`](TERRAIN_COLLISION.md)。

核心库不提供车辆高度场、`LocalHeightField`、`TerrainSupportField`、`SUPPORT_PAIR` 或
车辆台阶策略。车辆地形逻辑由 SuperbWarfare 实现。

## 任务与关闭

- `physics.submitImmediateTask { }`：即发即忘；状态为 `STOPPING`/`STOPPED`/`FAILED` 时
  直接丢弃并记录 debug 日志。
- `physics.submitTask(description) { value }`：泛型、可等待；返回 `CompletableFuture`，
  被拒绝或关闭抢在任务执行前时立即以 `PhysicsLevelNotRunningException` 失败。
- `physics.submitGuarded(description) { }`（internal）：同一协议的无返回值形式。
- `physics.addShutdownParticipant { }`：在停止接纳之后、close listener 和 native
  teardown 之前，于物理线程执行。用于车辆这类必须先拆 joint 再拆 body 的调用方。
  不能在其中 `submitTask`。异常会使 `closeAsync()` 失败，但不会跳过 native teardown。
  关闭开始后再注册不会被保存，返回的 `Subscription` 是空操作。
- `physics.addCloseListener { }`：公开。只用于丢引用和观察关闭，不做 native 清理。
  关闭开始后注册会立即调用，不会丢失关闭通知。
- `physics.closeAsync()`：幂等；Future 在 participant、已接纳任务、joint/body/world 清理完成后结束；
  native 清理失败时以异常结束，不会伪装成成功。
- `physics.close()`：委托 `closeAsync()` 并在非物理线程上最多等待十秒；超时只报告未完成，
  不会取消已排队的 cleanup。

`NEW`/`STARTING` 状态仍接纳任务（排队），因为实体可能在物理线程初始化完成前加入 Level。
关闭一旦开始就不可逆，启动完成不能把 Level 重新写回 `RUNNING`。

## 已撤销接口

以下接口不再属于核心库目标范围，D1 清理后退出活动路径：

- `LocalHeightField`
- `TerrainSupportField` / `TerrainSupportFieldBuilder`
- `GroundSupportPair` / `SUPPORT_PAIR`
- `TerrainSlopePlanner` / `TerrainSlopeBodies` / `SLOPE`
- `ProbeSuspensionUnit`
- `PlanarTrackSupport`

下游不得依赖这些接口。清理计划见
`SuperbWarfare:docs/physics/LEGACY_CLEANUP.md`。
## Native rows contact audit output (2026-11-14)

`NativeConstraintRows.contactImpulses()` is a read-only solved-contact snapshot. For each
participant, six floats contain the contact linear impulse in N·s and angular impulse in
N·m·s, in world axes and participant order. Four trailing floats contain mapped normal-row
count, mapped friction-row count, and the absolute normal/friction scalar impulse sums.
Custom rows are separate: `impulses()` begins with `6 * participantCount` body-wrench
entries and then custom-row scalar impulses. Independent consumers must use that offset.
This output does not establish energy conservation or any downstream acceptance by itself.

`preciseWork()` returns five doubles in joules: material kinetic-energy change, external
force/torque work, contact work, custom-row work, and the signed residual. It uses the
pre-integration material inertia frame and actual float velocity endpoints with double
midpoint/products. Existing `solveWork()`/`physicalWork()` float reports remain unchanged.
This is a diagnostic precision correction; no impulses or velocities are modified. A caller
can independently reconstruct work from material snapshots, row coefficients, `impulses()`
and `contactImpulses()`, without reading these native totals.
# 2026-11-16 双精度接线候选

`NativePhysicsLoader`新增显式`spark.physics.bullet.library`及对应
`spark.physics.bullet.sha256`输入：要求完整23.2.0、double、
thread-safe库，默认资源仍为单精度。`spark.physics.rows.library`显式扩展在首次body
访问前核对scalar位宽，拒绝ABI混用。不能把此候选当成默认发行平台已迁移。

`NativeConstraintRows.bodyState(body)`只读实际位置3、四元数xyzw4、线速度3、角速度3、
逆质量、局部逆惯量3、重力3，全部double返回；单精度世界的值仅扩大表示精度。
`updateDouble`要求double标量库，输入六维Jacobian及target/lower/upper，拒绝单精度。
`impulsesDouble`、`contactImpulsesDouble`保留实际冲量累计精度；共享服务同名方法按
owner局部体序切片。旧float方法保留。独立JVM最小验证通过，完整整车正在复核。

只读`contactSolveState()`返回世界共同求解的接触行快照，每行8个double：种类0法向/
1摩擦、原生行号、冲量、目标速度、解出速度、compliance、原生上下限。摩擦原生上下限
只表示系数，实际二维摩擦仍受共同Coulomb圆盘限制；此诊断不等于完整接触互补门通过。
快照在积分前取得，WorldConstraintRows此方法是世界统计，不能标成owner局部结果。

`WorldConstraintRows.updateDouble`和`setComplianceDouble`保留double候选快照、跨owner
合并、失败回滚与重建精度；同世界旧float行按原值扩大，Float.MAX_VALUE无界哨兵转换为
double无界。`NativeConstraintRows.setComplianceDouble`要求实际double标量。只有double
输入的owner采用该路径，默认既有float调用不变；geometry接线仍为原float格式。
