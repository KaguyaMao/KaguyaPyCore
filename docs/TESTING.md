# 测试与诊断

## 2026-12-16 双精度发行库和旧版测试库分开验证

`03d8963` 的 r10 双端库未替换。普通测试使用 `-ParticulationNativeRoot=build/staged-articulation-natives-r10-all` 和匹配的 `-PruntimeRowsLibrary`，199/199 通过。r10 四个 Linux 测试库来自同次原生构建，其 Bullet 和 API 与交付哈希一致。运行 `articulationPrecisionTest --tests '*MultiBody*Test' --tests '*MixedWorldPrecisionTest'` 通过 20/20。

全量精度测试依赖生产版本未打包的旧版材料接口。直接在 r10 上运行时 126/164 失败。单独使用 `scripts/build-articulation-natives.sh --platform linux --build-dir <临时目录> --output-dir <独立输出> -- -DARTICULATION_LEGACY_D7=ON`，分别向精度测试传入该构建的 Bullet、Rows、State 和 API 路径。修正补丁 0004 与 0003 的上下文冲突后，首次兼容库 163/164，独立刚体关节与 16 对结构共存时触发安装失败。原场景设 `SPARK_PHYSICS_THREADS=1` 通过。安装事务保存在线程局部存储，跨线程分派的刚体岛无法消费待安装关节。`a62583f` 在旧版安装作用域内保留发起线程，恢复默认线程数，原全套 164/164 通过。该作用域只在旧版构建编译，默认 r10 不含此分支。

本机证据目录 `/var/tmp/sbw-dec16-d2RkIgRR/` 中保存 coretest、isolated-thread1、core-legacy-test4、precision-final-legacy 和 r10-test 记录。两套制品的结果独立解读。

## 材料接触切向速度

2026-11-29，双精度库 `4873072b` 定向 CTest 2/2，JNI 149/149。
`InterpolatedCreaseTest` 在原插值折点夹具加入首次和持久接触的切向目标、锁定方向、
清除目标和正间隙对照。每次测量推进一个实际 60 Hz、20 次迭代的原步。
±0.08 m/s 目标在 0.05 摩擦上限下分别产生约 ±0.923267 N·s 的首次切向冲量，
浮动基座速度分别约 ±0.005682 m/s。固定基座同样获得 0.923267 N·s 的受限切向反作用。
10 mm 正间隙对照两边均为 62.186667 N·s 法向冲量、零切向冲量。
已用同输入的被动结果核对零目标和清除行为。原报告中轴向零冲量的断言捕获到
约 3×10⁻⁷ N·s 的被动分载，零目标的基座速度低于 1×10⁻⁸ m/s。
原 96 份冻结输入的返回冲量与 `2ecdff6e` 逐位一致。

## 解后双侧世界见证

2026-11-26 Linux 双精度 Forge `runGameTestServer -ParticulationLevelGameTest` 通过 25/25。
普通流形夹具在一次 60 Hz、单子步、20 次迭代的解后发布中检查两点互换。原平面高度对照
确认两点法向相隔 `1/256 m`，远坐标见证保留 `1/16 m` 横向偏移。原单对和双对棱边夹具
保留轨迹、冲量及样本戳断言，同时检查相位发布的两侧坐标。

## 插值折点

2026-11-24。`MaterialSpanShape.FoldPair.interpolated` 的折点由两端所有点插值，无连杆与质量，接触载荷按材料坐标
分配后把折点那份转给两端所有点与 director（`material_surface::map`）。改动集中在 `ContactMap`：未设插值折点时
走原代码；`FoldPairStep` 在有插值折点时不进连续分阶段，`guidedFoldBinding` 拒绝插值折点，插值映射上的
`endpointLinks`/`adjacentOuterLink` 直接抛错。

`articulation_interpolated_crease_contracts`（固定基座两节竖直移动副加两个固定带点，弦 1 m）：
折点位置与两段共端点按独立公式（三组悬挂高度、h = 0 与 h = 0.08 m）误差为 0；h = 0 时两段方向叉积 ≤2.8×10⁻¹⁷；
两个面在三种方向、两处材料坐标上的接触雅可比行与中心差分相差 ≤4.4×10⁻¹¹；折点上的力按
F_a = (1 − s)F + (h/L)(t·F)n、F_b = sF − (h/L)(t·F)n 分到两个带点，误差 ≤1.2×10⁻¹³，车轮连杆本身不受力；
安装后的凸包在折点两侧给出 0.1 m 探针的间隙；越界坐标在创建与更新时均被拒绝，连杆折点不能被 `setCrease` 移动。
故意把折点份额全给起点后，雅可比与分载共 9 项失败，说明合同能发现转置错误。虚拟机以 GCC 14 对主机构建的
`libarticulation_bullet.a` 手工编译运行。主机 GCC 16.2.1 的固定源码双精度 Release CMake/CTest
定向复验通过（该次为下述两项加入之前的版本）。

同一程序后来增加两项：在两步之间改折点后，树的广义坐标、速度与动能逐位不变；经 `stepMaterialWorld`（实际 60 Hz、
单子步、20 次迭代、双向摩擦）推进 120 步，一条只在折点下方的窄地形棱托住两个无弹簧的竖直车轮，车轮静止于
1.7×10⁻¹³ m/s、两轮下沉差 1.4×10⁻¹⁷ m、恰好落下 5 mm 初始间隙，棱的竖直冲量与两轮加带重量乘步长相差
4.8×10⁻¹² N·s。该测试需与 `fold_support_transfer` 相同的材料求解器候选、`phase_block_factor.cpp` 与
`contact_step.cpp`，注册已移到 `material_contact_candidate.cmake`；扩充后的版本只在虚拟机手工编译运行，主机 CTest 待复验。

JNI：`InterpolatedCreaseTest` 覆盖创建、设置与读取、越界拒绝、几何拒绝时保持原折点与凸包、一个 60 Hz 材料步后
折点随两端移动、关闭后拒绝，以及连杆折点拒绝 `setCrease`/`creasePoint`。

诊断构建注意：首次 JNI 回归在混合构建上进行，`libbulletjme` 只重编了五个 Core 编译单元，构建目录里由 Core 头文件
生成的 `material_contact_solver.cpp`、`box_contact_candidate.cpp`、`material_rigid_world.cpp` 与两个生命周期源仍是
旧目标文件，新旧 `ContactMap` 布局并存，`LoadedTravelTest` 与 `SharedFoldContactTest` 出现每轮不同的 3–10 项失败。
改为重编全部 11 个非 Bullet 目标文件（生成源的 Core 绝对路径指向同一份副本）后，这两个类连续三轮 26/26，
`articulationPrecisionTest` 全量 146/146 通过（rows/state/api 亦由同一源码在虚拟机构建）。

求解：含插值折点的世界在混合材料接触上使用原始－对偶内点求解（`interior_contact.h`，与 SuperbWarfare 冻结方程上
测量的探针算法一致），预算仍为每步 19 次更新，验收仍为原投影残差 1×10⁻⁸ m/s 与 `validate`；没有内点起点时用完整
预算退回原投影牛顿；内点方向因秩亏分解失败时，以余下预算从最后的内点迭代转原投影（99A 首碰 129 行 11 次通过，
第 77 步 132 行失败）。SuperbWarfare 计划第 5.10 节的分离分支候选更完整，迁入时以其为准。其他世界的求解路径不变。曾试的“门控 Gauss–Seidel 后牛顿”在首碰后一步的 192 行方程上 2,000 次
扫描仍未进入切换门限、19 次更新失败，已移除。Forge 与 Windows 待验。

## 并集内部面接触

2026-11-24，SuperbWarfare 决定 D8 的 B 部分，由 Cage 实现，Codex 在主机复核。`articulation_internal_face_contacts`
（`internal_face_contacts.cpp`）共 22 条断言。窄相部分用两个零边距静态盒共面 z = 0、顶面 y = 0，履带板半尺寸
0.25、0.05、0.566 m，偏航 41.8°，压入 73 mm，越过公共面 61 mm，即 99A 首碰的数据。Bullet 在后盒公共面上报告 2 个
+z 接触；过滤恰好删去这 2 个，保留前盒 4 个顶面接触，重复调用删 0。同一位姿下前盒近面移开 1e-10 m（实际安装
1.000000082740371e-10 m）或 2⁻⁴⁸ m（实际 3.5527136788005009e-15 m）时，窄相仍有同样的 2 个侧面点，作为真实
暴露面全部保留。人工见证点覆盖：完全覆盖（含物体顺序反转、顶边见证点）删除；5 cm 台阶的上部保留、下部删除；
1/16 m 与 1e-10 m 缝隙、真实外墙、棱边法向保留。局限：板是盒而不是折点凸包，只跑窄相，不求解。

变异检查：把覆盖改为固定 1e-4 m 外探点时，两条真实窄缝误删（Codex 消息 0003、0005 发现的原缺陷）；跳过覆盖判断时，
8 项失败。虚拟机 GCC 14 手工编译 22/22；主机 GCC 16.2.1 双精度 CTest 1/1，头文件
`cb87fbf5c029ce5a3509701c7dfd576e85a8f116515cc33f01ed6825a9b4f71a`。加入过滤后，虚拟机一致构建的
`articulationPrecisionTest` 为 146/146（库含上一版只差 10⁻¹⁴ m 以下缝隙判定的头文件）。

## 无碰撞体连杆上的行程限位

2026-11-24。Bullet 的关节限位按所限连杆的碰撞体报告求解岛，连杆没有碰撞体时为 −1，分岛求解从不交给求解器。
SuperbWarfare 99A 曾为无碰撞体的折点纵向连杆加行程限位，装配首步即抛 `Prepared material contacts did not install`。
曾试让 `SweptPrismaticLimit` 经 `articulation::treeIsland` 回退到所属树的岛：独立回归程序修改前岛号 −1、连杆移到
33.467 m，修改后岛号 0、最远 0.0833 m。99A 随后改为插值折点（无折点连杆与限位），不再需要此修改，已撤回，回归程序
未加入 CTest。该修改对现有夹具的影响没有在一致构建上测过：当时的 JNI 回归用的诊断库只重编了部分编译单元，新旧
`ContactMap` 布局并存（见“插值折点”一节），观察到的失败不能归因于它。约束已写入 `ARTICULATION_API.md`：被限连杆
须带碰撞体（空形状即可）。若要让无碰撞体连杆的限位参与分岛求解，须另立任务并在一致构建上逐项核对。

## 单段和双段同岛承载

2026-11-23。广泛应用投影校正的中间候选 `e2d4c44b` 在原十六对承载及带隔离
`New6Dof` 的对应场景中分别耗尽迭代预算，JNI 143/145。当前候选在独立单段与双段
共用接触岛时复用现有秩揭示 QR，原方程和残差门保持。行程限位参与同一私有试算。
原生库 `c41859237ab60ec4de3aad1e5fb35560b46df808a978479696b687526a4022e1`
在 Linux 实际双精度 60 Hz、单子步、20 次迭代下通过 JNI 145/145、联合 Forge
24/24，以及实际 99A 编译数据的左右侧固定基座六步承载。车体自由承载和此候选的
Windows JVM／Proton Wine 仍待验。原输入和重放见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 混合刚体关节与双段事务

冻结库 `4369c9c1` 只增加两个隔离刚体时，十六对共享承载夹具的逐步观测一致。
加入连接它们的 `New6Dof` 后，世界关节数触发 `FoldPairStep` 早退，首步捕获冲量
残差达到 0.004257826 N·s，原容差 2×10⁻⁷ N·s。共用 6 kg 锚点拆成两个通过
`New6Dof` 连接的 3 kg 刚体后，旧库拒绝斜接面时仍留下 46.210 mm 纵向位移和两个
流形，原单体锚点完整回滚。同拆分的线性分载在冻结库已通过。

工作树候选沿动态端点收集耦合关节，复用 Bullet 原始关节行组装。私有试算共同求解并
提交关节与材料接触，隔离关节保留 Bullet 求解。实际双精度 60 Hz、单子步、20 次
迭代的 Linux `articulationPrecisionTest` 143/143，零失败和跳过。Bullet SHA-256 为
`9f8d87ca6a539b95a1adcbab01bf14fae59ab3a9e29734c58fced3f5d63478d3`，沿用原 API。
耦合关节下的带载连续交接、Forge、Wine 和完整线程计时继续验证。原失败及摘要见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 接电复验与地形刚体创建日志

2026-11-23 的 Core 制品 `331e98b3` 在独立 Linux Forge 两轮和 Windows JVM／Proton Wine
一轮各通过 24/24，双精度 60 Hz、单子步、20 次迭代。两平台实际加载的包内原生库和摘要
与基线 `b6f9a1ea` 一致，31 步承载物理观测逐步一致。定向原生 CTest 接电为 28/28，
55 吨固定板原 60 s 时限内实测 1.418 s 和 2700/2700 次求解。

原地形首次装入的超时批次中，46.646 ms 花在地形更新。分段和冻结 359 个输出盒的复放
确认 `PhysicsRigidBody` 的逐盒创建日志开销。加载器调整继承 `INFO` 的默认日志为
`WARNING`，保留显式级别及继承的调试级别。地形原单测 14/14，复放的盒中心与质量一致。

接电 Linux 使用原 50 ms 供步。原十六对共享承载完整批次为 4.918、5.316 ms/步墙钟，
线程 CPU 均值为 4.384、4.763 ms/步，各 0/31 步、0/11 批超出 16.667 ms，末批零待领。
两轮全程批次为 0/131、0/130 超预算。第二轮两步墙钟超限分别对应 24.557 和 11.741 ms
的 G1 停顿，两批完整墙钟都在预算内。该发布包满足 Core 持续实时及平台验收。
完整记录见 `SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## Windows 平台验收口径

2026-11-22 用户决定：Windows 平台验收不需要实际 Windows 主机，使用 Windows JVM／
Proton Wine 加载包内 Windows 原生库即可。Linux 结果仍不能替代 Windows，因为包内
`.so` 与 `.dll` 分别编译，Wine 运行的才是 Windows 玩家实际加载的 DLL。同一发布 JAR
已在 Wine 下以 60 Hz、单子步、20 次迭代通过 24/24 并正常退出，加载的 Bullet
`90aa9b71`、API `9fc2112e` 与包内 SHA-256 一致，故原生 Windows 主机部署一项关闭。

## 提高 CPUFreq 下限后的同包复验

CPUFreq 请求下限提高至 1.100 GHz 后复用原发布包、Forge 47.4.22 和约 20 TPS
供步。24/24 项通过，原十六对共享承载的 31 步观测与调节前一致。CPUFreq 与 AMD SMU
分别实测约 544 MHz 和 545 MHz。完整批次为 39.686 ms/步墙钟，高于 16.667 ms
预算 23.019 ms，承载线程平均 35.059 ms/步 CPU，31/31 步及 3/3 批超预算，末批
待领 45 步。独立四秒 CPU 负载也确认实测频率。具体限频来源待确认。

隔离原生库用相同输入定位到稳定窗口的临时世界约束准备和迭代，两段 CPU 中位数
为 8.035、6.716 ms。第 28 步另外耗费 19.478 ms 做投影校正。原事件和日志摘要见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 独立发布包带载验证与原生复验

同一修复版 JAR 从 Forge 47.4.22 的 `forgeserver` 入口启动，Linux 与 Windows
JVM／Proton Wine 各通过 24/24 项现有双精度 Level GameTest。隔离启动探针
开启 Forge 的测试开关。实际载入的 Linux 和 Windows 库均与包内摘要一致。
十六对共享承载的 31 步观测齐全，配置为 60 Hz、单子步、20 次迭代。

Linux 约 20 TPS 供步的发布包复跑同样通过 24/24。在 CPU 约 544 MHz 时，完整批次
墙钟均值为 31.940 ms/步，超出 16.667 ms 预算 15.274 ms/步，承载 31/31 步及
4/4 批超预算，末批待领 39 步。承载线程 CPU 均值为 28.538 ms/步。

Core 工作树重建后，定向原生 CTest 28/28。覆盖限力弹簧、分载、材料交接、回滚、
卸载再碰及固定板。固定板以 11.52 s 通过原 60 s 时限，接受 2700/2700 次求解。
历史 41 项断言失败涉及 38 个隔离候选用例和 3 个历史对照用例。后者原样复现
23.30 mm 穿入、634.39 J 限力静载增能及 29.35 J 固定板脉冲增能。原生 Windows 主机
部署与实时门待验。制品和日志见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 独立 Forge 发布包复验

矩阵复用版首次独立启动时，JAR 缺失 `spark_core.refmap.json`，重混淆也漏掉
`EntityMixin.level` 的 SRG 字段名。MixinGradle 将这两类映射写入编译临时目录，
旧构建将 `compileJava` 判为最新，打包任务因而使用了缺失映射的编译产物。
`build.gradle` 现在将处理器的 refmap、TSRG 及打包用 refmap 登记为该任务的输出。

移出三个映射文件后，普通 `jar` 自动重新编译、生成映射并完成 `reobfJar`；
随后未改动输入的 `compileJava` 仍为 `UP-TO-DATE`。用重建的 JAR 在独立 Linux
Forge 47.4.22 验证实际加载的两份双精度库，空白 Level 连续完成 222 步、74 批，
配置为 60 Hz、单子步、20 次迭代，末批零积压，正常关服。承载性能和原生
Windows 主机部署待验。制品及日志摘要见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 固定板响应矩阵复用

验证过的隔离候选已接入 Core 可选双精度源码，求解头文件与隔离版逐字节一致。
离线 Gradle 的 jar 和 reobfJar 均通过。新 JAR 的四个原生文件及附带摘要与本轮
制品一致。Linux 和 Windows JVM／Proton Wine 各验证包内默认单精度和可选双精度
加载，可选模式以 60 Hz、单子步、20 次迭代推进一步。

同一 Linux 制品的三轮带 JFR 对照通过 Forge 24/24，完整批次均值 34.691–41.714
ms/步墙钟，承载各 31/31 步超 16.667 ms。第一轮冷安装 183.500 ms，其中夹具类首次
文件读取占 90.200 ms。持续承载平均线程 CPU 29.704–34.061 ms/步。原夹具以同一库启停
录制时，三轮承载 CPU 实测均约 544 MHz，完整批次平均 32.403–38.003 ms/步，各有
31/31 步超预算，末批仍待领 21–27 步。两轮关闭录制仍有持续超时。电池供电下切换
Lenovo 性能档、单独请求 1.100 GHz 最低频率时，原生固定板实测均约 544 MHz，
墙钟分别为 87.212、87.038 ms/步，两轮原 2700/2700 次求解通过。

该候选在已有 `ResponseColumns` 中保存非零非对角系数，原矩阵的对角项仅在求解期间
加入柔度。与当前 Core 的 4,019 项物理观察、冲量、原始和含柔度矩阵一致。定向原生
12/12，固定板接受 2700/2700 次求解，整步墙钟均值 11.291 ms，0/135 步超出
16.667 ms。原 60 s 门用时 1.527 s。

Linux `4369c9c1` 与 Windows JVM／Proton Wine `90aa9b71` 各通过 JNI 140/140、
Forge Level 24/24。Linux 两轮供电稳定的十六对共享承载各 0/31 步、0/11 批超预算，
末批零待领。供电切换的一轮六步首批 112.483 ms，超过 100 ms 预算 12.483 ms，
峰值三步待领，末批清零。冷安装分段、同输入性能及候选摘要见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 摩擦分载复用原响应列

复用同一接触求解的 `ResponseColumns` 计算装配及候选残差。冻结固定板第 121 步的
565 行全点积与索引点积逐行一致。含柔度、无穷及 NaN 的探针在单、双精度下也一致。
原 2,700 次安装冲量、逐步位姿、预测见证及分载循环计数逐字节一致。

同核定时供步三轮均值为 11.61–11.66 ms 墙钟、11.51–11.54 ms 线程 CPU，前版分别是
11.78–12.24 ms、11.67–12.13 ms。候选分别有 0/135、2/135、1/135 步超出墙钟预算，
均 0/45 批次超 50 ms，峰值与末批待领均零。源码定向原生 10/10，固定板 CTest
1.59 s，均值 11.72 ms 墙钟，0/135 步超预算。

Linux `56e00060` 与 Windows JVM／Proton Wine `7d83df1f` 各通过 JNI 140/140、
Forge Level 24/24。Linux 两轮十六对共享承载的完整批次均值 5.11、5.60 ms/步，
批次各 0/11 超预算、末批待领零。冷安装首批三步为 33.85、36.05 ms。第二轮有
1/31 步超单步墙钟预算 2.36 ms，当步 19.02 ms 墙钟、7.90 ms 线程 CPU，同一窗口
记录 G1 暂停 16.80 ms。两次世界恢复的首批均零待领。冻结输入、原冷安装 JFR 及
同输入复验见 `SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 按需 LDL 主元列与活动基

原固定板第 131 步的独立特征值验证活动秩从 170 降至 169，再恢复到 170。
分解按需重建主元列，活动基使用连续三角回代，缓存方向用原响应行索引校验。
2,700 次安装冲量、各步位姿和预测见证与前版逐字节一致。源码定向原生 10/10，
原固定板 CTest 1.63 s，均值 12.06 ms 墙钟，2/135 步超 16.67 ms。
独立定时供步的两轮均值 11.99–12.09 ms 墙钟、11.87–11.98 ms 线程 CPU，各有
1/135 步超墙钟预算，均 0/45 批次超 50 ms，末批零待领。

Linux `e280131a` 和 Windows JVM／Proton Wine `32692880` 各 JNI 140/140、Forge
Level 24/24，可选 JAR 的四个原生文件与清单一致。Linux 接电交替四轮均 0/31 承载步
超预算。候选的完整批次墙钟均值为 5.27、7.34 ms/步。候选二含安装的六步批次为
117.81 ms，超 100 ms 预算 17.81 ms，待领峰值三步，下一批清空。两轮世界恢复
首批均零待领。原始冻结矩阵及安装分段见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 全方程分载及 Householder 投影

活动集主元参与构造分载候选，所有原归一化行参与加权拟合。投影逐次校验全方程，
主元不完整时从原冲量回退原 QR。原固定板、第 3 步预测见证分歧、原物理断言和
新增切向回退回归的证据见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

原生定向 10/10。Linux `7063da42` 和 Windows JVM／Proton Wine `db88bb9e` 各通过
JNI 140/140、Forge Level 24/24。可选 JAR 的四个 native 文件及摘要与构建逐项一致。
固定板双精度 60 Hz、单子步、20 次迭代，接受 2700/2700，源码 CTest 2.04 s，
平均墙钟 15.08 ms/步，23/135 步超 16.67 ms。按 20 TPS 定时供步的独立复测三轮
平均墙钟 14.51–14.71 ms/步，第 44 批持续出现短时欠时。

接电 Linux 的十六对共享承载，完整批次均值为 5.27、5.49 ms/步。两轮各 0/31 步
及 0/11 批次超预算，末批零待领。含冷安装的首批分别为 33.51、33.49 ms 三步，
卸载再碰为 6.59、9.42 ms 墙钟。两次世界重建后各首批零待领。

## 固定板的活动状态和分载耗时

同一 55 吨固定板、接电、CPU 6、双精度 60 Hz、单子步、20 次迭代。只读分段 135 步
均值为 23.37 ms 墙钟、23.23 ms 线程 CPU，预算 16.67 ms，两项均 134/135 步超限。
活动集平均 9.02 ms CPU，分载拟合平均 7.22 ms CPU。8,537 个边界命中均为接触法向
落到零下界，共 6,591 次换基。原 2700/2700 次求解和 385540 项圆盘检查通过。
固定板走 `feasibleLcp` 和 `distributeSticking`，实际 Forge 变长双段的临时悬挂约束岛
走 `boundedSuspensionSweeps`。`stepWithCoupledTravel` 的带载行程路径也使用通用活动集。
历史 stock 接触和原二次储能限力负例仍复现，对应的预测行程和有界储能入口通过。
复现命令和原日志摘要见 `SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 端点数组的稳态配对诊断

复用原 Linux Forge 十六对共享承载夹具，接电交替使用分段库 `46f3ace5` 与 `e02c56c9`。
两库仅在端点数组和行预留上有求解源差异。双精度 60 Hz、单子步、20 次迭代，四轮各
通过 24/24，均 0/31 步超 16.67 ms 且末批零待领。第 2–25 步行装配的线程 CPU 中位数由
15.56–21.30 μs 降至 8.91–9.19 μs。分段轮次的整步差额与无原生插桩的四轮方向相反。
原日志摘要见 `SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 固定板的响应索引耗时

接电同核用原 55 吨固定板夹具核对 `feasibleLcp`。135 次本地索引与当前原响应矩阵索引
逐项一致，重建共 40.00 ms CPU，平均 0.30 ms/步。原 2700/2700 次求解和 385540 项
摩擦圆盘检查通过。整步墙钟均值 22.52 ms，P95 28.40 ms，134/135 步超过 16.67 ms。
调用入口和原日志摘要见 `SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 同供电的制品复测和固定板分段

接电 Linux Forge 交替复测前版 `9c4b75ac` 与现版 `3923810a`，四轮各通过 24/24。
实际 60 Hz、单子步、20 次迭代。现版完整批次均值 6.07–6.16 ms/步，前版
5.47–5.49 ms/步。十六对共享承载各轮 0/31 步超出 16.67 ms，末批均零待领。
JFR 确认夹具首批安装包含首次类加载，单次最长 84.75 ms。

独立 55 吨固定板接电同核对照中，现版均值 22.42–22.77 ms/步，超出预算
5.75–6.10 ms/步，两轮各 134/135 步超预算。原 2700/2700 次求解、能量、
悬挂及圆盘断言通过。分段定位主元 QR、活动集梯度和换基。六份原分载的方程
回放中稠密反射分组保持结果逐字节一致，计时有重叠，实验保留在隔离。
详细证据见 `SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 多体归属轮询和接触发布元数据对照

隔离归属候选沿用 `ArticulationResources` 的移除回调关闭约束。Linux 与 Windows JVM／
Proton Wine 的原 JNI 各通过 140/140。基线和候选 Forge 原断言各通过 24/24，候选
完整批次均值 31.41 ms/步，超过 16.67 ms 预算 14.74 ms/步。

在原卸载再碰第 4 步冻结 2,828 个阶段样本。发布元数据候选在当前样本复用双方的
`BodyRuntime`，第一侧监听器回调后重新查第二侧快照的身份。双精度 `ab336cc2` 下
Linux Forge 四轮各通过 24/24。候选两轮阶段发布分别比原实现少 0.55、0.38 ms CPU，
再碰整步分别为 74.79、67.78 ms 墙钟，超预算 58.13、51.12 ms。共享承载完整批次
均值为 35.39、38.36 ms/步，末批待领 21、24 步。两项候选保留在隔离。
证据见 `SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 持续承载分段和精确零响应坐标回放

Linux 双精度分段诊断 `bea5a2ed` 和矩阵捕获诊断 `eac7b9f0` 各通过原 Forge 24/24。
同为实际 60 Hz、单子步、20 次迭代。两轮有 18/31、31/31 承载步超过 16.67 ms，
完整批次均值为 21.35、29.15 ms/步，超出 4.68、12.49 ms/步，末批发布后待领 6、18 步。
第二轮卸载后再接触 64.46 ms 墙钟、63.66 ms CPU，其中压力积分 15.22 ms CPU，Java
阶段接触发布 22.48 ms CPU，发布样本数为 2,828。

25 份原秩一接触响应，裁剪后由 224 行减至 192 行（24 份）或由 272 行减至 224 行
（1 份），沿用原顺序、消元、回退和原全矩阵验收。同核交替回放的接受状态、迭代数与
冲量逐字节一致，线程 CPU 每次节省 0.03–0.19 ms。候选保留在隔离。
证据见 `SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 近奇异开离校正与分载主元

Linux `916779d7` 隔离库通过 JNI 140/140，十份原输入及六个解析例通过，3,000 个限力
输入在每种 1–19 次预算下无新增拒绝。Linux Forge 原十六对共享承载交替四轮各 24/24。
候选两轮有 31/31、20/31 步超过 16.67 ms，完整批次均值为 36.14、21.93 ms/步，
超出 19.48、5.26 ms/步，末批待领 24、3 步。第 28 步同输入投影回放由 12 次、
7.32 ms CPU 降至 8 次、6.10 ms CPU。

原 55 吨固定板有 134/135 次活动集接受时持有秩 170 的主元。三份原分载输入用这些
主元加 24 个固定坐标覆盖完整秩 194，独立 SVD 验证通过。直接采用活动集主元顺序
增加稠密反射，第 28 次分载线程 CPU 中位数由 24.53 增至 62.70 ms。两种候选继续
保留在隔离中。证据见 `SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 端点数组的双精度制品

Linux `3923810a` 通过定向原生 9/9（含固定板的原 60 s 门），与 Windows `9fe64bec`
各通过 JNI 140/140。Windows 使用 Windows JVM 和 Proton Wine。Linux Forge 原 60 Hz
四轮交替各 24/24，31 步共享承载物理观察一致。两轮数组候选的完整批次加权均值为
30.72、21.81 ms/步，分别超 16.67 ms 预算 14.06、5.14 ms/步，末批仍有 12、6 步待领。
原测量及分载独立基成本见 `SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 传递块回代和接触法向条件数

Linux `9c4b75ac` 和 Windows `5b70eadb` 的双精度 JNI 各 140/140，Windows 使用
JVM／Proton Wine。原生定向 9/9，Linux Forge 四轮各 24/24。十份原冻结矩阵的冲量、
接受状态与迭代数逐位一致。两轮候选的 31 步共享承载全部超过 16.67 ms，最慢完整
批次分别摊 43.64、35.53 ms/步，末批还有 24、9 步待领。

原第 27 步冻结矩阵出现近相关法向载荷交换，缩放导数最小奇异值约 4.52×10⁻¹²。
试算校正越过法向零下界，后续另一对接触在开离与接触相位之间往返。替代互补
方程在原冻结矩阵和带限力剩余预算对照中有回归，留在隔离。固定板的两个行端点
用内联数组，原 2700/2700 次求解和 385540 项圆盘检查一致。无插桩均值为
72.76、72.89 ms/步，两轮各有 134/135 步超预算。详见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 摩擦分载反射的独立列

原 `fitStickingAffineSpace` 在稀疏反射中成组计算独立列，保持每列原浮点乘加顺序。
三份原冻结输入的秩、正交基和拟合坐标逐位一致。55 吨固定板原 135 步两轮均接受
2700/2700 次求解，均值为 30.08、29.23 ms/步，各有 134/135 步超过 16.67 ms。

Linux `7468b04e` 通过定向原生 9/9，其中固定板原 60 s 门用时 7.02 s。同一 Linux
制品及 Windows `68c40d41` 各通过 JNI 140/140，Windows 使用 JVM／Proton Wine。
Linux Forge 原场景交替四轮各 24/24，两轮候选的十六对共享承载均有 3/31 步超预算。
完整 worker 最慢批次摊 29.53、27.87 ms/步，末批发布时各有 3 步新请求待领。原夹具
仍用于复核共享约束的原生 CPU、JVM 暂停和首批任务耗时。证据见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 投影修正的行速度复用

原 `articulation_cone_candidate` 增加两行正定矩阵回归。候选校验先夹紧第一行再
拒绝时，下一次修正重新从夹紧后的冲量计算行速度，两次更新得到原冲量
`(0, -2^-58) N·s`。十份冻结矩阵逐字节一致，第 28 步 236 行矩阵的同核 CPU
中位数由 3.564 降至 3.095 ms。

Linux `3d9aeb34` 的定向 CTest 9/9，原 55 吨固定板夹具的 60 s 门用时 7.49 s。
Linux `3d9aeb34` 与 Windows `bf888485` 各通过 JNI 140/140，Windows 使用
JVM／Proton Wine。Linux Forge 四轮 24/24，两个候选分别有 0/31、2/31 步超过
16.67 ms，最大超出 1.93 ms。两轮完整 worker 批次均值为 8.57、10.50 ms/步，
峰值摊 14.06、16.52 ms/步。持续实时性能仍待验证。证据见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 摩擦分载最小二乘的连续行存储

原分载入口在保留的行空间中按连续行存储加权方程和目标。三份冻结固定板输入的基和
拟合坐标逐字节一致。135 步交替回放各接受 2700/2700 次求解，385540 项圆盘检查均
有效。候选均值 75.60–75.90 ms/步，两轮各 134/135 步超出 16.67 ms。

Linux `0e76600e` 的定向 CTest 9/9，Linux 与 Windows `b3ca6561` 各通过 JNI 140/140，
Windows 使用 JVM／Proton Wine。Linux Forge 交替四轮各 24/24，候选两轮承载分别有
12/31、5/31 步超预算。完整批次加权均值为 20.98、15.37 ms/步，去掉首批后为
18.85、13.63 ms/步。按末步回调只能读到当时的待领队列，累计欠时采用已请求和已完成
时间复核。原生工作量与冷安装分别继续分测。证据见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 活动集相关行的分组残差计算

在同一活动集基上分组计算相互独立的行，保持各行浮点乘减及候选比较顺序。原 55 吨
固定板夹具的 8535 次方向对照一致，搜索墙钟由 1.237514 s 降至 0.518356 s。电池供电的
四轮同核复测均接受 2700/2700 次求解。基线均值 68.42–82.37 ms/步，候选 80.41–81.64
ms/步，两轮各 134/135 步超预算。整步收益继续验证。

Linux `894d5438` 的定向 CTest 9/9、Forge Level 24/24。Linux `894d5438` 与 Windows
`68e2f2c9` 各通过 JNI 140/140，Windows 使用 JVM／Proton Wine。完整 worker 冷安装与
持续实时预算待验。证据见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 摩擦行索引与活动约束残差

共同装配在原 Bullet 池位置记录方程编号，供摩擦配对及全行验收查找。原 55 吨固定板
夹具的同核均值从 34.19–34.22 ms 降至 30.52–30.98 ms/步，两轮均接受 2700/2700
次求解和 385540 项圆盘检查，134/135 步超过 16.67 ms，均值超 13.85–14.32 ms。
Linux `832a6c93` 通过定向 CTest 9/9，Linux `832a6c93` 和 Windows `87f9ecec` 各通过
JNI 140/140。Windows 使用 JVM／Proton Wine。

Linux 按约 20 TPS 供步的四轮 Forge 各通过 24/24。候选两轮均由电池供电，承载子步
分别超 30/31、7/31，末步积压 3、0 步。含冷安装的最慢完整批次摊 32.54、30.60
ms/步，超预算 15.88、13.94 ms/步。活动集计时与原物理观察见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 摩擦分载的稀疏主元顺序

在大规模稀疏响应中，规范化方程优先采用范数足够的稀疏主元，以独立支撑内坐标
开始 Householder 变换。临近秩截止时使用原主元顺序，保留原加权目标和摩擦验收。
三份冻结矩阵经独立 SVD 核对秩 194、正交投影和拟合。原 55 吨固定板夹具同核
均值从 48.89–50.21 ms 降至 35.40–35.54 ms/步，候选两轮各 2700/2700 次求解。
Linux 定向原生 9/9。Linux `3629fdcc` 和 Windows `a56adfa0` 的 JNI 各 140/140，
包内 Forge Level 各 24/24，Windows 使用 JVM／Proton Wine。约 20 TPS 供步的 Linux
候选两轮均 0/31 共享承载子步超预算，末步零积压，完整批次含冷安装最高 19.02 ms/步。
原 60 s 门通过，实际 60 Hz 整步预算仍待验证。
证据见 `SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 原方程回代的可选双精度制品

接触校正的自由标量行在活动集相同时复用分解，保留行用 Schur 补，自由行由原方程
回代。原全行残差、限力和二维摩擦圆盘用于验收。十份冻结矩阵接受状态及更新次数一致，
原历史拒绝保留，另通过六个解析圆盘及 3000 个带限力样本的 1–19 次预算对照。

Linux `44a36ac8` 和 Windows `247de3db` 各通过 JNI 140/140、包内 Forge Level 24/24。
Windows 使用 Windows JVM／Proton Wine。可选 JAR 中的四份 native 逐项核对 SHA-256。
Linux 定向 CTest 9/9。固定尺寸 55 吨板体夹具通过原 60 s 门，135 步均值 64.32 ms、
P95 70.19 ms，均值超出 16.67 ms 实时预算 47.66 ms/步。

约 20 TPS 供步的两轮 Linux Forge 候选各 0/31 承载子步超预算，末步零积压。计入
冷安装后两轮各有一个完整 worker 批次超限，分别为 16.77、23.28 ms/步。上一制品的
41 项原生断言失败保留，三个并行超时项已在原时限内分别复跑通过。逐步对照与冷启动
取证见 `SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 十六对共享承载的 Forge 回归

`runGameTestServer -ParticulationLevelGameTest -ParticulationNativeRoot=<staging directory>`
登记 `ArticulationLevelGameTests.publishesSustainedSharedLoadThroughTheWorker`。
十六对双段机构经有限捕获连接同一个浮动车体。三十二个悬挂滑块分别带限力弹簧，
三十二个静态盒棱提供支撑。固定世界位置检查周围方块净空，首步重力为零，后续恢复
原载荷。原 31 步逐步检查子步编号、步长、Bullet 迭代数、双方接触冲量、弹簧离散
冲量和实际安装边界。`SHARED_WORKER` 行给出每步物理观测、积压和安装计时。

Linux 包内制品 `10446d59` 经此入口通过 24/24。原隔离 Forge 夹具与此版本的接触
样本数、弹簧残差和安装净距逐步一致。默认 GameTestServer 以自身速度供步，实际
实时比较使用约 20 TPS 的独立供步，物理积分配置仍为 60 Hz、单子步、20 次迭代。
证据见 `SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

地形合并的数组版用 96 份冻结对照核对精确盒坐标与顺序。地形定向单测通过 14/14，
Linux Level 24/24。约 20 TPS 四轮对照中，`10446d59` 和隔离库 `77c66290` 的 31 步
共享承载均在 16.67 ms 子步预算内，四轮末步零积压。两库各有一个包含冷安装的完整
worker 批次超预算，分别为 17.02、18.36 ms/步。逐步结果见同一记录的
「原方程回代与计入冷安装的整步对照」。


## 再碰余段认证的制品复验

双精度 Linux `10446d59` 与 Windows `c39c78ca` 使用相同版本的余段局部压力和净距认证。
两平台 JNI 各通过 140/140，Forge Level 从包内资源加载后各通过 23/23。Windows 使用
Windows JVM／Proton Wine。包内四个原生文件均与各自的 SHA-256 记录一致。

Linux 全量原生 CTest 为 157/201，其中 41 项断言失败、3 项超时。原饱和弹簧诊断和
stock 接触仍分别复现 634.39 J 全局增能和 23.30 mm 穿入，修正后的限力弹簧用例通过。
固定尺寸粘着夹具在 14.47 s 内通过原 60 s 门。十六对共享车体的只读计时在第 28 步测得
26.62 ms 原生线程 CPU，其中 13 次主元消元合计 11.35 ms。复现和耗时见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 材料导数按需计算与主元消元

可选双精度库按材料面当前位姿缓存所需的法线和折角导数。GNU ELF x86-64 的稠密消元
使用 AVX2／默认指令分派，乘法和减法各自舍入。Linux 仓库构建 `e7557784` 及 Windows
`d045497e` 各通过 140/140 JNI，Windows 测试使用 JVM／Proton Wine。Linux 定向原生
26/26，其中固定尺寸 55 吨夹具以 13.25 s 通过原 60 s CTest。

相同 Linux 库在实际 60 Hz、单子步、20 次迭代的两轮 Forge 均通过 24/24。十六对共享
车体承载的最慢步为 19.68、18.52 ms 墙钟，分别有 2/31 和 1/31 步超过 16.67 ms，
末步均无积压。卸载再碰为 14.71、14.96 ms。第 28 步分段、四轮对照和持续预算见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 同位姿的材料角点复用

双精度材料面试算按现有截面顺序在每次 `PairedFoldFaceGeometry` 位姿更新时生成四个
角点，供当前位姿的分离、压力和区间查询共用。Linux `dddab423`、Windows JVM／
Proton Wine 11 `74f99104` 各通过 140/140 JNI。原卸载再碰用例的两个镜像及双方
观测共 16 条逐步物理结果相等。Linux Forge 的四次正常供步对照各通过 24/24，原
31 步共享承载物理输出一致。两轮源码候选共享承载最大步墙钟为 21.49 和 23.08 ms，
仍有 2/31 和 4/31 步超过 16.67 ms，末步积压均为零。完整对照和保留的降阶失败见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 共用浮动车体的悬挂冲量

`BentFoldTerrainTest` 的两对、四对和八对场景共用浮动车体，保留独立悬挂、有限端点
捕获和真实地形棱边。检查弹簧冲量、捕获反作用、线动量与角动量，以及逐段接触和已安装
碰撞边界。实际双精度 60 Hz、单子步、20 次上限。八对原 Bullet 试算超出
2×10⁻⁷ N·s 的冲量容差，现由同一响应矩阵求出悬挂、捕获与接触冲量，再验证原
二维摩擦圆盘与行边界。故障和性能证据见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 固定步批次与故障恢复

混合双精度 Level 的原 Pre 拒绝用例增加了恢复首步的起点断言。旧代码多计 16.67 ms，
修复后继续使用已积分时间。隔离 Post 变体核对原生已推进而发布抛错的相反情形，旧代码
漏记 16666667 ns，修复后时间累计与已安装位姿一致。时钟与队列定向 8/8，Linux 约
20 TPS 和 Windows JVM／Proton Wine 各通过 23/23。不限速 Linux 首轮的地形
编辑等待失败保留在 `SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

跨区段双精度地形测试用两个短期区域票据保留远端源区块，直到编辑后的空洞和物理缓存
释放均得到验证。不限速诊断复现了已安装编辑随后随源区块卸载而移除的原失败。加入票据
后，原断言在不限速 Linux Forge 23/23 完整回归中通过。

原两个双精度 Level 故障用例在预步回调抛异常。旧版每次恢复后，待处理队列归零时仍
新增 50 ms 欠时。候选在批次提前退出时归还尚未开始的步，沿用原批次上限和完成计数。
原与新增队列用例共 4/4。Linux 和 Windows JVM／Proton Wine 11 各通过原 23 项 Forge
Level。Linux 两次恢复后的残留欠时为 16.67 和 33.33 ms，对应已进入预步回调的两步。

## Forge 物理线程性能基线

Linux `ddbcc35f` 的 23 项双精度 Forge Level 回归带只读 Java agent 通过，实际 60 Hz、
单子步、20 次迭代。agent 在 `PhysicsLevel` 发布帧后读取 `PhysicsFrameSnapshot.metrics`
与 `PhysicsStepBacklog.progress`。共 124 帧、462 子步，含非地形物体的 62 帧覆盖 210
子步。子步加权均值为 6.43 ms，其中步进入口 5.45 ms。以每帧的子步均值为一个样本，
P95 为 18.42 ms。最慢批次位于同一步卸载再碰用例，4 个非地形物体共 9 步耗时
560.06 ms，步进入口累计 559.89 ms，包含步进回调。测试集包含主动故障恢复，采样峰值
欠时 850 ms。完整变长负载的持续预算及冷放置继续验证。

按单步复测，`ddbcc35f` 的同一步卸载再碰用例第 4 步为 541.33 ms 墙钟、534.94 ms
线程 CPU。原生阶段计时显示，多档试算逐次积分到卸载、再接触和第二次碰撞，最后两档
成功积分到步末。候选 `b559bd75` 复用同位姿见证点及雅可比，在投影后的速度计算
间隙曲率。对应 Linux Forge 单步为 394.02 ms 墙钟、373.77 ms CPU，四组原输入的
16 条逐步物理输出逐字节一致。Windows JVM／Proton Wine 11 使用 `4f989345`。
双方各 135/135 JNI、23/23 Forge Level，Linux 定向原生 38/38。

Linux `c9c7c8a5` 和 Windows JVM／Proton Wine 11 `ca7a1f5b` 在二分网格和上限
相容时复用事件积分。两平台各 135/135 JNI、23/23 Forge Level。原镜像、回调与
16 条逐步结果保持一致。Linux Forge 第 4 步为 191.27 ms 墙钟、152.38 ms CPU。
四个包内双精度资源经摘要核验，两个平台单双精度加载与 ABI 检查通过。

## 斜面卸载后重新接触

保留原四步的加载和断言。第五步施加 −3600 N 导向力并撤去轴向外力。冻结
`6ed5bbba` 定向 JNI 25/26，新增回归在两组镜像、双方回调中均得到零冲量。
独立凸体分离轴和质量度量积分定位第五步 12.990125503 ms 首撞，初撞冲量为
10.020008798 N·s，剩余压力冲量为 3.960039162 N·s。候选按自由飞行子区间认证接触
前缀，Forge 校对初撞与余时压力、双方回调、实际边界和卸载清理。
Linux `2becdbb8` 与 Windows JVM／Proton Wine 11 `cd758644` 各通过 134/134 JNI、
22/22 Forge Level，Linux 定向原生 38/38。实际双精度 60 Hz、单子步、20 次求解迭代。

同一步用例保留前三步，并在第四步同时施加 −3600 N 导向力和镜像的 300 N 轴向力。
`offset_fold_face_reference.py --same-step` 对照 3.309 ms 卸载和步内两次撞击，
JNI 检查两镜像、两侧冲量、末态和实际边界，Forge Level 检查三个阶段的接触回调。
Linux `6da000bb` 和 Windows JVM／Proton Wine 11 `ffe869e3` 各通过 135/135 JNI，
Linux Forge Level 23/23、定向原生 38/38。Windows Forge 原工作目录可复现材料见证点
越界。读取冻结 DLL 的调用位置并复放第四步后的无新增外力轨迹，96 个平移输入中有
27 个重现相同异常。端面点在世界坐标绕回载体局部坐标时产生了测得的误差。修复将
世界坐标舍入投影到缓存见证点的端面距离，原生检查覆盖合法端点和真实端外点。
Linux `ddbcc35f` 和 Windows JVM／Proton Wine 11 `7facc7a7` 各通过 135/135 JNI、
23/23 Forge Level。Windows 原失败目录及新建世界均通过。96 个续步输入、Linux 定向
原生 38/38、两个平台包内单精度与双精度的加载和 ABI 检查通过。

## 错位移动折点的斜面卸载

`FoldWorldContactTest.offsetFoldCreaseUnloadsAtTheEndOfThePeerFace` 复用首撞、次步承载和
固定输入。第三、四步保持 −12 N 导向力，增加镜像的 300 N 轴向力。冻结 `ded260e1` 的
定向 JNI 为 24/25，新增用例的两组镜像与双方回调都在第四步复现多余冲量。独立参考
`offset_fold_face_reference.py` 在约 2.219 ms 定位斜面有限端，得到上侧累积冲量
(0.078098232, 0.211295900) N·s，并检查自由余时的实际凸体分离及外力功。

最终候选把几何余量放在共同平移的加速参考系中计算，在世界坐标提交压力阶段和自由余时。
Forge Level 维持原重力，核对连续四步的两侧回调、相对轨迹、安装面边界及移除。Linux
`6ed5bbba` 与 Windows JVM／Proton Wine 11 `8d1a0ef0` 各通过 133/133 JNI、21/21 Forge
Level，Linux 定向原生 38/38。实际双精度 60 Hz、单子步、20 次求解迭代。

## 错位移动折点的斜面接触

冻结 `1fb8bfc7` 的定向 JNI 为 23/24。两组镜像和两侧观察方向均复现首步零冲量，原始
诊断记录棱边进入对侧已安装凸体 2.566191、2.591767 mm。`offset_fold_face_reference.py`
用独立凸体分离轴、复步长梯度和两种精度的压力积分给出首撞 9.938991 ms、斜向冲量
0.594298617 N·s、耗散 0.100955643 J，以及首步余时和次步的压力冲量。

候选核对实际分离平面、退化边界和材料反作用，保留两个独立轴向自由度。JNI 检查两步位姿、
斜向冲量、外力做功、已安装边界与两组镜像。Forge Level 检查双方回调、单次步进及移除。
实际双精度 60 Hz、单子步、20 次迭代。Linux `ded260e1` 与 Windows JVM／Proton Wine 11
`c1e2a251` 各通过 132/132 JNI、20/20 包内资源 Forge Level，Linux 定向原生 38/38。
四个双精度资源与内置摘要一致，独立 JVM 核对两平台单双精度加载。

## 移动折点的双机构接触

`FoldWorldContactTest.opposedMovingFoldsExchangeAxialReactionAndRemainSupported` 沿用相向弯折的
两个导轨、质量、3.5 mm 初始间隙和 −12 N 外力，将两套折点的轴向初速设为 0.6 m/s。
冻结 `6bfdf6e2` 的定向 JNI 为 22/23，两观察方向的首步法向冲量均为零，已安装凸体沿
导轨重叠 4.056999 mm。原生棱边差分证实四个材料载体在首撞处给出的轴向法向行一致。

候选核对镜像几何、轴向响应及全步凸体边界，按同一材料行处理首撞和后续压力。
`python3 src/test/native/articulation/opposed_moving_fold_reference.py` 用独立半角几何和
相对能量积分给出首撞冲量 0.872863620 N·s、耗散 0.190472727 J，首步和次步总法向
冲量分别为 0.907013003、0.067013292 N·s。JNI 同时核对两树位置、速度、凸体边界与外力
做功。Forge Level 核对四对双侧回调、两步轴向反作用、安装凸体和 owner 移除。

范围为实际双精度 60 Hz、单子步、20 次迭代下的镜像共棱边及持续受压。切向错位、
接触特征变化及子步内卸载继续验证。

候选 Linux `1fb8bfc7` 与 Windows JVM／Proton Wine 11 `b4994056` 各通过 131/131 JNI、
19/19 包内资源 Forge Level，Linux 定向原生 38/38。四个包内双精度库均符合各自内置摘要，
独立 JVM 核对两平台单双精度载入。

## 相向弯折双段的步内接触和持续承载

`FoldWorldContactTest.opposedBentFoldsMeetAtTheirCrestsAndRemainSupported` 保留两套直铺机构
原有的质量、导轨速度、3.5 mm 正间隙和 −12 N 外力，把外端设为相向弯折，轴向折点静止。
冻结 Linux `a087fc39` 的定向 JNI 为 21/22。原步内路径要求共面材料段，弯折几何回到
离散试算，首步冲量为零，凸体沿法向重叠 4.055556 mm。独立二维凸体截面分离轴计算
得到同侧两半段实际重叠，并找到同时在两凸体内部的点。

候选读取已安装凸体截面的真实极值和共同侧宽，对每个接触见证点核对材料反作用映射，
验证法向冲量只作用于导轨。共用原双机构惯性响应、能量审计及事务提交。独立相对轨迹
给出步内 8.174242 ms 接触、0.872696969 N·s 首撞及 0.906666667 N·s 首步总冲量。
首步耗散 0.1904 J，次步持续承载 0.066666667 N·s，无轴向位移或速度。Forge 同时验证
四对棱边见证点的双侧回调、安装间隙及次步保持。移动折点或一般非共轴接触继续开放。

候选 Linux Bullet SHA-256 为 `6bfdf6e257673c47e71703c0afd0c39ede62d286b9a796da304c7f7e15a7398a`，
Windows x64 为 `12d4a66023fb65bd55cd67d7f834c50201a0883b27a69ef04061ad0598fc6c68`。
实际双精度 60 Hz、单子步、20 次迭代。Linux 与 Windows JVM／Proton Wine 11 各通过
130/130 JNI、18/18 Forge Level。Linux 定向原生 38/38。

## 旋转盒换棱回摆与贴平承载

两个镜像从原有倾角、速度、3.5 mm 初始正间隙和 −12 N 法向外力出发。冻结 `98c4d45e`
在第 18 步两棱冲量为零，新棱实际穿入 3.212177 mm。独立相对能量积分定位步内
12.888451 ms 的换棱，旧棱此前传递 0.025706655 N·s，新棱在碰撞和余时承载中分别
传递 0.783956699 和 0.007675019 N·s。方向界确认原整步棱边检查退出了连续求解。

首个候选 `afdf5ffd` 通过第 18 步，原输入的第 19 步回摆时两棱仍为零冲量，新棱穿入
0.555555 mm。独立计算给出 8.527984 ms 的首次回撞与 8.724193 ms 的贴平时刻。相邻
碰撞的角速度之比为 0.01569365976。候选沿已承载轨迹寻找回撞并验证每次卸载，几何衰减
尾项降至舍入范围时进入对称面承载。第 19 步耗散 0.00007453270023 J，第 20 步仍有
0.066666667 N·s 总法向压力冲量。JNI 验证实际凸体、线角动量、能量及两棱分载，Forge
核对相邻碰撞交替、双侧回调和子步编号。场景覆盖直铺带面、无摩擦主轴旋转盒及两棱位于
带面内的情形。贴平后材料分界越过面压力见证点仍待验证。

候选 Linux Bullet SHA-256 为 `a087fc393424f2c5c5a2c4045bfa2e16794d322caa134c0864c934e22c5a39e9`，
Windows x64 为 `c614bda81407fd10b13090e379d2790d132c65e53f25c640ff717b392b46226a`。
使用实际双精度 60 Hz、单子步、20 次迭代。Linux 和 Windows JVM／Proton Wine 11 的
JNI 各 129/129、加载包内资源的 Forge Level 各 17/17，Linux 定向原生 38/38。

## 旋转棱边跨过材料分界

`FoldWorldContactTest.aMovingMaterialCutTransfersTheRotatingEdgeLoad` 从原承载场景横移盒心
±0.70 m，折点以 ±0.60 m/s 移动。冻结 `c4b5841b` 的 19 项定向 JNI 测试有一项失败。
两个镜像的首步正常，次步法向冲量均为零，实际安装凸体穿入 0.554845 mm。
独立参考先复算首步末态，再积分相对能量，在次步 9.427323205 ms 定位棱边与分界的
交点。交接前后各段的压力积分为 0.01952669927 和 0.01498313771 N·s。

只改连续求解的候选通过 JNI。Forge Level 同时发现首步形状刷新后的相邻段零冲量点被
发布为求解结果，两侧见证点相隔 5.935567 mm。提交事务现在明确标记由连续求解接管的
碰撞对。实际 Forge 保留原见证点与冲量断言，通过交接两侧的分载及同子步回调顺序。

| Bullet 制品 | SHA-256 |
|---|---|
| 冻结 Linux | `c4b5841b00ded9bf88aaa07a8febb2828e4c7ef5a19248f21c5ec6ff41e5b188` |
| 候选 Linux | `98c4d45e7a4d430f56ca07e0b70f39a89a6063fa542be322fabb27ab772cd47a` |
| 候选 Windows x64 | `eaac64e1f410e31d2901946fc4b508ca883cf360935268e207d5b5c8507b8105` |

实际双精度 60 Hz、单子步、20 次迭代。Linux 和 Windows Zulu 17／Proton Wine 11 各通过
127/127 JNI 和 16/16 包内 Forge Level，Linux 定向原生 38/38。同一 JAR 核对了四个双精度
资源及各自的内置摘要，独立 JVM 核对两平台的单双精度加载与双精度入口。阶段记录见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 旋转盒的跨步棱边承载

`FoldWorldContactTest.spinningBoxKeepsBearingOnItsEdgeOnTheFollowingStep` 复用首步承载用例，
从实际提交的姿态与速度再走一个子步，保持 −12 N 盒外力。冻结版 `34c28d39` 的 18 项
定向 JNI 测试有一项失败，两镜像的次步法向与角冲量为零，最低棱边穿入 0.554845 mm。
实际 Forge Level 扩展原首撞用例，在紧接的 `PPhase.PRE` 重施原力。冻结版次步角速度为
−0.1860208353 rad/s，安装间隙为 0.930040 µm，触发原边界和轨迹检查。

独立参考以系统质心运动和约束的相对能量积分第二步，得到 0.03450983698 N·s 法向冲量、
镜像角冲量 ∓0.02361540690 N·m·s 和末角速度 ∓0.18595237421 rad/s。候选在测得的间隙
和整个子步的线性漂移均处于数值舍入范围时，从步初接续压力。JNI 核对真实安装边界、
线角动量和外力做功，Forge 核对两侧同子步的压力回调及其冲量和力矩。

| Bullet 制品 | SHA-256 |
|---|---|
| 冻结 Linux | `34c28d39d9cc67a11b97f5c2fc2711564a718fffe264ae6bf595060aa904de4a` |
| 候选 Linux | `c4b5841b00ded9bf88aaa07a8febb2828e4c7ef5a19248f21c5ec6ff41e5b188` |
| 候选 Windows x64 | `530725987003133b5b24eceb7f92f3491497e9d2a74f1c713a6cf4d796ff1b9a` |

实际 60 Hz、单子步、20 次迭代。Linux 和 Windows Zulu 17／Proton Wine 11 双精度
JNI 各 126/126、包内 Forge Level 各 15/15，Linux 定向原生 38/38。同一候选 JAR 的
两平台双精度原生资源及内置摘要已比对，独立 JVM 验证两档精度加载和双精度 API。
连续承载证据覆盖同一棱边及同一材料段。阶段记录见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 旋转刚体的步内棱边首撞

`FoldWorldContactTest` 从带面到最低盒棱 3.5 mm 的正间隙出发。初始倾角及角速度为
±0.1 rad 和 ±0.30 rad/s。两个用例在法向外力为 0 或 −12 N 时验证各自两组镜像。
冻结 `60659933` 的两项新增回归冲量均为零，实际棱边穿入 6.917676 和 7.473232 mm。
单独接通刚体角响应和姿态提交的 `dbb97f84` 保持 15 项通过、两项原失败及全部诊断。
实际 Forge Level 在共同重力下重现带外力用例的穿入。

独立参考用圆弧间隙及接触力矩臂计算 5.598584 和 5.549321 ms 的首撞。无外力的
余时自由轨迹给出 0.231550 µm 步末正间隙。持续承载时按角向方程积分并由质心和
棱边间隙重建两侧平移，得到 0.684219 N·s 总冲量。
同一候选通过原位移、速度、角动量、能量和已安装边界。Forge Level 核对首撞和持续
压力的分次回调、双方反向冲量及同一子步编号。独立参考与约束见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

| Bullet 制品 | SHA-256 |
|---|---|
| 冻结 Linux | `606599333b60f612dc85e751a701130633212cfca446790ad7b41deb7ff2af1e` |
| 候选 Linux | `34c28d39d9cc67a11b97f5c2fc2711564a718fffe264ae6bf595060aa904de4a` |
| 候选 Windows x64 | `eb6439bc2a492586e1ea9e900a7d20dfc5b9c9c1b47bea3ba7eb8845fcbcab8b` |

实际 60 Hz、单子步、20 次迭代。Linux 和 Windows Zulu 17／Proton Wine 11 双精度
JNI 各 125/125、包内 Forge Level 各 15/15，Linux 定向原生 38/38。
定向入口为 `articulationPrecisionTest --tests '*FoldWorldContactTest'`。Forge 入口为
`runGameTestServer -ParticulationLevelGameTest -ParticulationNativeRoot=<staging directory>`。
独立 JVM 从同一 JAR 核对两平台开关的精度和双精度 API。
[跨步承载](#旋转盒的跨步棱边承载)

## 纵轴垂直的双段机构持续承载

`FoldWorldContactTest` 的两项垂直布置回归从 3.5 mm 正间隙出发。两条直铺带面的法向
导向平行，纵轴相差 90°。冻结 `c7460d99` 在持续承载时回到离散试算，冲量为零，
两个观察方向均量得 4.055556 mm 步末穿入。先单独提取共用面片裁剪，`ac0fd539`
维持同样的 13 项通过、2 项失败及原失败诊断。冻结 Forge Level 也复现两套机构速度分离。

独立方程给出 8.174242 ms 首撞、余时 4 N 法向载荷和 0.906666667 N·s 总冲量。
交叠区宽 0.5 m，两个折点于 8.333333 和 10 ms 越边。候选通过原位移、速度、冲量
及其第一矩、扣除外力功后的动能变化和已安装边界断言。Forge Level 核对四对段各自的
分载、两侧反向冲量和同一子步编号。独立斜边诊断验证两切线的交点越出重叠多边形。

Linux 和 Windows Zulu 17／Proton Wine 11 双精度 JNI 各 123/123、包内 Forge Level
各 14/14，Linux 定向原生 38/38。实际 60 Hz、单子步、20 次迭代。

| Bullet 制品 | SHA-256 |
|---|---|
| 冻结 Linux | `c7460d994ea6824720321920f410f00073987cd7e0ecf99931281fe3b8316662` |
| 候选 Linux | `606599333b60f612dc85e751a701130633212cfca446790ad7b41deb7ff2af1e` |
| 候选 Windows x64 | `2b31f39850583d52b7e79836b117fafec78f516d7f1afe2e59256c7728f36a9f` |

定向入口为 `articulationPrecisionTest --tests '*FoldWorldContactTest'`。Forge 入口为
`runGameTestServer -ParticulationLevelGameTest -ParticulationNativeRoot=<staging directory>`。
独立 JVM 从同一候选 JAR 核对两平台的精度开关和双精度 API。

## 固定尺寸夹具的分载向量化复测

保留原双精度 60 Hz、单子步、20 次迭代的 55 吨固定尺寸夹具。使用
`SPARK_ARTICULATION_STICKING=1 articulation_precision full 60 predictive` 在同一 CPU 核
串行对照。冻结版两次均值 64.87、65.51 ms/步，仅扩大分载仿射分解的向量宽度后分别
为 61.34 ms/步（AVX2）和 59.24 ms/步（AVX-512）。四次均通过 2700/2700 次求解、
原能量、独立悬挂和摩擦圆盘断言，最大安装残差保持 9.9017521362e−9 m/s。
隔离编译制品、最大耗时及可重复入口见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。
完整变长物理线程的 16.67 ms/步与欠时仍待验证。

## 双段机构持续承载时的折点交叉

`FoldWorldContactTest.crossingFoldsContinueToLoadTheirLowerOwner` 和
`crossingFoldsContinueToLoadTheirUpperOwner` 从 3.5 mm 正间隙、分别位于 −6、+6 mm
的折点出发。上部机构受 −12 N 法向外力。冻结 `8d9c9baa` 的首撞路径在余时自由
运动发生穿入时回到离散试算。实际步末穿入 4.055556 mm，冲量为零，其他十一项接触
用例仍通过。单独提取常加速度积分后的 `d790d0c7` 保持原断言结果和失败诊断。

独立参考给出 8.174242 ms 首撞、0.872696969 N·s 首撞冲量、4 N 余时承载和
0.906666667 N·s 总冲量。两个折点在 12.5 ms 交叉，较晚出现的面片获得
0.000016667 N·s。实际位移、法向速度、左右分载、已安装间隙及扣除外力功后的
0.1904 J 动能损失通过原断言。Forge Level 在共同重力下核对四对材料段各自的冲量，
包括交叉后的新面片，双方快照共享子步编号。

Linux 和 Windows Zulu 17／Proton Wine 11 的双精度 JNI 各 121/121、包内 Forge
Level 各 13/13，Linux 定向原生 38/38。实际 60 Hz、单子步、20 次迭代。

| Bullet 制品 | SHA-256 |
|---|---|
| 冻结 Linux | `8d9c9baa71a68e77c30e945eb486b981adce5fc5fa65741a22197dabdda9f9ed` |
| 候选 Linux | `c7460d994ea6824720321920f410f00073987cd7e0ecf99931281fe3b8316662` |
| 候选 Windows x64 | `0d03bba668b37a2c2a123abdf08b910c98ae3f817e57b0c664a34611974c7c57` |

定向 JNI 使用 `articulationPrecisionTest --tests '*FoldWorldContactTest'`。实际 Level
使用 `runGameTestServer -ParticulationLevelGameTest -ParticulationNativeRoot=<staging directory>`。
余时承载验证范围为纵向对齐、固定法向导向及零摩擦、零恢复系数的直铺双段。

## 两套变长双段的步内首撞

`FoldWorldContactTest` 的两项首撞回归从 3.5 mm 正间隙出发。两条直铺机构各有
两个材料段，折点分别以 +0.60 和 −0.36 m/s 运动。冻结 `8fbeb2f6` 在接触发生前
执行离散检测，两侧冲量均为零，已安装凸体步末穿入 3.5 mm。九项旧定向用例通过。
单独抽取共用直铺几何和首撞时间后，十一项定向结果与原失败诊断逐项一致。

独立动量与运动方程给出 8.333333 ms 首撞、−0.16 m/s 共同法向速度、0.84 N·s
冲量与 0.1764 J 动能损失。两个折点分出三个实际重叠面片，按面积计算的冲量分别为
0.41874、0.00336 和 0.41790 N·s。候选在双精度同一子步内预检并提交两套形状，
通过原轨迹、速度、面片分载和已安装间隙断言。JNI 可从任一树读取自身的冲量记录。
Forge Level 在共同重力和单向允许的过滤条件下，核对三个面片的逐对回调、反号冲量、
闭合速度、求解时接触位置及共同子步编号。

实际 60 Hz、单子步、20 次迭代。Linux 和 Windows Zulu 17／Proton Wine 11 的双精度
JNI 各 119/119、包内 Forge Level 各 12/12，Linux 定向原生 38/38。

| Bullet 制品 | SHA-256 |
|---|---|
| 冻结 Linux | `8fbeb2f6584d464f8ad68fb24732d3cf3b84900a429e7f501207f549f5a6a71f` |
| 候选 Linux | `8d9c9baa71a68e77c30e945eb486b981adce5fc5fa65741a22197dabdda9f9ed` |
| 候选 Windows x64 | `d88cec3238624d4dff5e63c760435d66ebde04b646a7f633f08f5e2011f2b9ed` |

定向入口为 `articulationPrecisionTest --tests '*FoldWorldContactTest'`。Forge 入口为
`runGameTestServer -ParticulationLevelGameTest -ParticulationNativeRoot=<staging directory>`。
使用候选 JAR 的独立 JVM 已通过两平台的单、双精度选择和双精度 API 调用。原生 Windows
主机、首撞后的持续压紧和完整物理线程性能待验。

## 步中撞击后的持续承载与折点越边

`FoldWorldContactTest.rigidBoxContinuesToLoadTheStripAfterImpactAsTheFoldCrossesTheBoxEdge`
从 3.5 mm 正间隙出发，动态盒受 −12 N 竖向力。冻结 `0ceccbf3` 在碰撞后的自由延续会
产生穿入，因而退回离散路径。实测步末穿入 4.055556 mm，两段接触冲量为零，其他八个
旧接触用例通过。

独立方程给出 8.174242 ms 首撞、0.872696969 N·s 撞击冲量和余时 4 N 持续承载力。
折点在 10 ms 越过盒边，右段的接触面积随时间线性缩至零。总法向冲量为 0.906666667 N·s，
右段为 0.000954274 N·s，扣除外力功后的动能损失为 0.1904 J。候选保留首撞求解，在余时
用同一质量响应计算单边压力，并复用轴向切分的面积积分和凸体提交。原速度、位移、分载、
已安装间隙及做功断言全部通过。实际 Forge Level 另核对带外力的两侧冲量和共同子步编号。

实际双精度 60 Hz、单子步、20 次迭代。Linux 和 Windows Zulu 17／Proton Wine 11 的
JNI 各 117/117，Forge Level 各 11/11，Linux 定向原生 38/38。Linux Bullet SHA-256 为
`8fbeb2f6584d464f8ad68fb24732d3cf3b84900a429e7f501207f549f5a6a71f`，Windows 为
`e08951710bfe24a1db0ea4c422de9b1115d324f115881859f7ed19f4302efa36`。两平台 Forge
从包内资源加载同一候选，独立 JVM 从 JAR 核对开关两种精度及双精度 API。
该承载路径适用于正对的平面盒及锁转、零摩擦条件。多套变长机构相互接触及完整物理线程的实时验收待继续。

## 变长双段与动态盒的步中首撞

`FoldWorldContactTest.separatedRigidBoxMeetsTheDeformingStripInsideTheStep` 从 3.5 mm
正间隙出发。两个质量分别为 3 kg 和 6 kg，初始法向速度分别为 +0.12 和 −0.30 m/s。
折点还沿切向以 0.60 m/s 运动。独立动量和能量方程给出 8.333333 ms 首撞、共同法向
速度 −0.16 m/s、冲量 0.84 N·s 和动能损失 0.1764 J。冻结 `2a3d8dbf` 保持自由运动，
接触冲量为零，已安装凸体在步末穿入 3.5 mm。同组旧接触用例 7/7。

候选按真实板面间隙和两侧运动确定碰撞时刻，联立两侧法向质量响应。在接触平面裁剪实际
凸体，按两段的相同法向响应和接触面积分载，一次世界步进写入两侧冲量和分段积分位移。
原位移、速度、冲量、动能、切向输运与实际碰撞边界断言均通过。实际 Forge Level 的
`separatedRigidImpactPublishesBothSidesInOneSubstep` 在共同重力下核对双方的位移、凸体
边界、冲量及子步编号。验证覆盖直铺、有限长度、零摩擦、零恢复系数和刚体锁转的首撞。

双精度 60 Hz、单子步、20 次迭代。Linux 与 Windows Zulu 17／Proton Wine 11 的 JNI
各 116/116，Forge Level 各 10/10，Linux 定向原生 38/38。Linux Bullet SHA-256 为
`0ceccbf3653c40ad8d8b8d7d872e5b9a733207c642a6df917ed189a418affb5e`，Windows 为
`d5fc4cfce41f5fe5da0396fc52bb98bc465c865651dc2b8f9add62c771104ba0`。JNI 使用显式库路径的
`articulationPrecisionTest`。定向复现使用 `--tests '*FoldWorldContactTest'`。
接触后持续受压、动态体转动、多个相互作用的变长折面及完整 worker 实时门继续验证。

## 可选双精度 JAR 与实际 Level 加载

冻结版只设置 `spark.physics.articulation.level=true` 时，Forge 加载了默认单精度
Bullet，随后在创建多体 Level 时触发 `Pinned thread-safe double Bullet 23.2.0 required`。
候选通过 `-ParticulationNativeRoot` 生成 `-articulation.jar`，其中四个 Linux 和 Windows
x64 原生文件均与包内 SHA-256 一致。实际包的 SHA-256 为
`9cbb74d762748f05da15f7e276e317668da52adb7accad68fa650ff5245b17ed`。

独立 Linux 和 Windows Wine JVM 从 JAR 分别验证开关两种状态。默认加载单精度 Bullet，
启用后加载双精度 Bullet 并调用配套 API。Linux 另用 API 文件与摘要不符的副本验证在
加载 Bullet 前拒绝。`runGameTestServer -ParticulationLevelGameTest` 启用包内资源及
Level 开关，Linux 与 Windows Zulu 17 / Proton Wine 11 各通过 9/9，采用实际 60 Hz、
单子步、20 次迭代。真实 Windows 主机验收待进行。

随后省略 `-ParticulationNativeRoot` 重新构建，普通 JAR 内 `natives/articulation/`
文件数为 0。普通加载器用例 3/3，Linux 显式路径的双精度 JNI 115/115，均无失败或跳过。
[构建与启用](ARTICULATION_API.md#opt-in-native-package)

## 独立双段机构的同子步棱边交接

`RidgeHandoffTest` 将原带载变长双段和它的镜像放在同一世界，碰撞掩码隔离两机构。
冻结版的连续入口只接收一对材料段，两套机构进入离散试算，次棱穿入 28.9183 和
29.7440 mm。候选先按约束与共享刚体锚点分组，再用实际碰撞过滤确认组间隔离。所有
独立组先完成连续试算，由一次世界步进提交实际凸体边界和接触冲量。两镜像各用 16 次
更新，步末最小正间隙均约 0.131 nm，次棱法向冲量均约 13.85687735 N·s。位移、速度
和做功通过原参考断言。

`publishesAllIndependentRidgeTransfersInOneSubstep` 在真实 Level 核对两组首棱和次棱冲量，
以及碰撞双方的反向冲量和相同子步编号。以实际 60 Hz、单子步、20 次迭代运行，Linux 与
Windows Zulu 17 / Proton Wine 11 的双精度 JNI 各 115/115，Forge Level 各 9/9。Linux
定向原生 38/38，含固定尺寸规模夹具 2700/2700。该次夹具均值 102.28 ms/步，P95
112.56 ms/步。相互作用机构的连续接触、Windows 主机部署与完整 worker 实时门仍待验证。

| Bullet 制品 | SHA-256 |
|---|---|
| 冻结 Linux | `7deefa62135b383cae3472e92865af1b076161fdebfd33c7c082b1d92317e755` |
| 候选 Linux | `2a3d8dbf8460f98428d7fd2bcaabd37fab08e252f23710f3dffcd4d907b9a614` |
| 候选 Windows x64 | `22bcf1640e2f47bdf902281cdf4766086eed7c525120eb625363b6ca443a3053` |

复用 `articulationPrecisionTest` 的双精度库参数，通过 `--tests '*RidgeHandoffTest'`
运行定向 JNI 用例。完整 JNI 省略过滤项。Forge 用 `runGameTestServer
-ParticulationLevelGameTest` 与对应平台的 Bullet 和 API 制品。

## 动态锚点参与步内棱边交接

`RigidAnchorRidgeHandoffTest` 在同一对变长段上连接 4 kg 动态刚体的质心，并保持碰撞掩码隔离。
冻结版在两个镜像均未向次棱传递冲量，步末穿入 28.54 至 29.38 mm。捕获冲量超限输入也未拒绝。
独立参考 `src/test/native/articulation/rigid_anchor_ridge_reference.py` 按实际 60 Hz 步长
计算离地、撞击和余时承载，并积分外端捕获力。连续试算现在纳入锚点的平移质量响应，使用
同一路径核对材料和锚点的位移、速度、捕获冲量、碰撞边界和能量。19 次更新内算得次棱累计
法向冲量 15.80969414 N·s，步末正间隙约 0.123 nm。捕获超限时原状态可重试。

Linux 与 Windows Zulu 17 / Proton Wine 11 的双精度 JNI 各 113/113，Forge Level 各
8/8。Linux 定向原生 38/38，包含原固定尺寸规模回放。Windows 主机与生产部署仍待核验。

| Bullet 制品 | SHA-256 |
|---|---|
| 冻结 Linux | `46d5b578b97e076e3f00af29f995fc52e62f2574751a32f9f4303536de033220` |
| 候选 Linux | `7deefa62135b383cae3472e92865af1b076161fdebfd33c7c082b1d92317e755` |
| 候选 Windows x64 | `4176cd8a34a6f2b3f8132d304dde1ec6a29c87b5ca6f0e374c687cc344730198` |

复用下面的 `articulationPrecisionTest` 库参数，使用 `--tests '*RigidAnchorRidgeHandoffTest'`
复现三个定向用例。完整 JNI 回归省略测试过滤项。Forge Level 使用
`runGameTestServer -ParticulationLevelGameTest` 和各平台对应的 Bullet 与 API 制品。

## 动态刚体锚点参与变长双段求解

`BentFoldTerrainTest.aRigidEndCaptureDoesNotAdvanceWhenTheMiterRejects` 在原短斜接面场景
使用碰撞掩码隔离的动态刚体作为有限捕获的外端锚点。冻结版先推进才报告斜接面越界，折点
轴向移动 46.209808 mm，流形由 0 增为 2。候选保留原错误及断言，折点、外端、锚点位姿
和速度、捕获冲量、已安装边界及流形均保持原值。

`FoldWorldContactTest.aRigidEndCaptureAndMaterialContactShareTheSameVelocitySolve`
验证变长双段同时向外端锚点传力并与动态盒接触。给 4 kg 锚点施加 24 N 外力，独立求解
三体动量和隐式弹簧阻尼方程，核对约束冲量、材料接触冲量、速度和已安装边界。

实际 60 Hz、单子步、20 次迭代。Linux 与 Windows Wine 双精度 JNI 各 110/110，Forge
Level 各 8/8，Linux 定向原生 38/38。动态参与体的步内连续接触和多个同时变形机构的带载
交接继续开放。

| Bullet 制品 | SHA-256 |
|---|---|
| 冻结 Linux | `19fce126de683ff07ab5cb5c33f6074a077e3796e6a8a0ff7e7cada44aa74aef` |
| 候选 Linux | `46d5b578b97e076e3f00af29f995fc52e62f2574751a32f9f4303536de033220` |
| 候选 Windows x64 | `5e692565265f256ad0043dd21e7da634414292529c28674f1a4657ae1039da6a` |

```sh
./gradlew --offline articulationPrecisionTest \
  --tests '*BentFoldTerrainTest.aRigidEndCaptureDoesNotAdvanceWhenTheMiterRejects' \
  --tests '*FoldWorldContactTest.aRigidEndCaptureAndMaterialContactShareTheSameVelocitySolve' \
  -ParticulationBulletLibrary=build/articulation-dp/libbulletjme.so \
  -ParticulationRowsLibrary=build/articulation-dp/libarticulation_rows.so \
  -ParticulationStateLibrary=build/articulation-dp/libarticulation_state.so \
  -ParticulationApiLibrary=build/articulation-dp/libarticulation_api.so
```

完整 JNI 运行使用同一入口和库，省略两个 `--tests` 选项。Forge Level 使用
`runGameTestServer -ParticulationLevelGameTest` 和同一 Bullet 与 API 制品。

## 响应式动态刚体的共同求解与回滚

`BentFoldTerrainTest.aResponsiveRigidBodyDoesNotAdvanceWhenTheMiterRejects`
保留短斜接面的原输入。冻结版遇到掩码允许接触的动态刚体时跳过副本试算，报错前折点从
−0.920 m 移至 −0.966209808 m，流形从 0 增至 2。候选在私有 Bullet 世界求解并预检，拒绝后
折点、两外端、刚体位姿和速度、已安装边界及缓存均保持。该负例中的刚体由碰撞掩码准入，
当前位置与材料段分离。

`FoldWorldContactTest` 验证接触刚体的线动量、偏心力矩与材料长度改变后的边界。独立
刚体岛的原穿透为 62.5 mm，单步平移修正为 12.5 mm，末速度为 0。首轮断言读取了仅用于
旋转的 `m_splitImpulseTurnErp`，得到错误的 78.125 mm 高度预期。冻结版和候选都为
75 mm。按固定 Bullet 的平移公式 `m_erp2` 重算，原输入和容差保留。

新增的 Forge Level 用例核对变长段与动态盒之间的实际冲量、两侧回调时间戳、已安装凸体
及移除。实际 60 Hz、单子步、20 次迭代。Linux 与 Windows Wine 的双精度 JNI 各
108/108，Forge Level 各 8/8，Linux 定向原生 38/38。多个同时变形机构的连续碰撞交接
与完整 worker 的实时预算仍开放。

| Bullet 制品 | SHA-256 |
|---|---|
| 冻结 Linux | `ffcac7e1999815167d86ff55b2433b2b38478e768ce69a3d74218161d5ffb7be` |
| 候选 Linux | `19fce126de683ff07ab5cb5c33f6074a077e3796e6a8a0ff7e7cada44aa74aef` |
| 候选 Windows x64 | `c5bb9fb1300063a3e26f1aa0888c23ed3fda9a93c52c2dd9afaf11e75552bd90` |

## 普通多体连杆和步前输入的事务预检

`BentFoldTerrainTest.anOrdinaryLinkColliderKeepsTheLoadedMiterRejectionTransactional`
在原短斜接面输入加入普通连杆盒。冻结版报错后折点已移至 −0.966209808 m，流形从 0
增至 2。副本使用实际配对过滤后，失败在写回前报告，原位姿、速度、面和流形保持。
`FoldWorldContactTest.deformingSpansAndAnOrdinaryLinkExchangeImpulse` 用有质量的
普通箱形连杆检验两侧动量及变长后已安装的共同切面。

`BentFoldTerrainTest.axialLoadFromPreTickParticipatesInTheFoldPreflight` 在物理步前回调
施加原轴向力 −675 N。候选先派发一次 `Pre`，拒绝时零次 `Post`，已存两条接触流形及
原位姿保持。Linux 和 Windows Wine 双精度 JNI 各 104/104、Forge Level 各 7/7，
定向原生含规模试算 38/38。

| Bullet 制品 | SHA-256 |
|---|---|
| 候选 Linux | `ffcac7e1999815167d86ff55b2433b2b38478e768ce69a3d74218161d5ffb7be` |
| 候选 Windows x64 | `10626c160140882139ff046f38437593799a7f208f41989fc2bce43af41c92c5` |

## 棱边接替与隔离刚体同世界

`RidgeHandoffTest.aCollisionFilteredRigidBodySharesTheDeformingRidgeStep` 复用带载
移动外端场景，加入掩码隔离的 4 kg 普通刚体。冻结版次棱穿入 28.918304 mm，
控制体首步自由落体通过。候选保留原材料碰撞及冲量断言，控制体按 60 Hz 步末速度
积分两次。Linux 与 Windows Wine 的双精度 JNI 各 101/101、Forge Level 各 7/7。

| Bullet 制品 | SHA-256 |
|---|---|
| 候选 Linux | `59151d19376fa5bc504d898baac69ed1bea45739a98bf726e8f0fd8607b9c1d5` |
| 候选 Windows x64 | `218cb04687639bc4ff675ee8c0f5e161e830a215c8cf5d715fd65e34ccb09bc4` |

## 实际 Level 的步内棱边冲量

`ArticulationLevelGameTests.publishesRidgeImpulsesThroughTheEndOfTheSubstep` 重放
`RidgeHandoffTest` 的带载移动外端。独立参考为
`src/test/native/articulation/deforming_ridge_reference.py`。冻结版通过位移及碰撞边界断言，
两条棱边的回调法向冲量为 0 和 0 N·s。脱离首棱后流形退出，次棱步末的流形也无法还原
此前的撞击和余时载荷。

安装材料形状后，连续阶段把实际求解见证点、法向和总冲量发布给两侧订阅者。原用例通过
0.1404794 和 13.8568772 N·s 的两棱冲量、位移、已安装间隙和同子步作用反作用检查。
Linux 与 Windows Wine 的 Forge Level 各 7/7，双精度 JNI 各 100/100，Linux 定向原生
37/37。使用 `runGameTestServer -ParticulationLevelGameTest` 和 `articulationPrecisionTest`，
按后续平台章节的显式加载方式启动。

| Bullet 制品 | SHA-256 |
|---|---|
| 冻结 Linux | `a6482474af7018ddab2dea50f1a4934cedef149bccb167c955b59c6586493866` |
| 候选 Linux | `de967788b4d3cafcbd3d508c18fa1d272562a3c38f3fcedfa57cfb9a9b43ba19` |
| 候选 Windows x64 | `4810696b384555208a9c7d83e87531fb45349d4268ab4873bd6a8273c228106b` |

## 折点独立移动时的离地与撞击

`RidgeHandoffTest.aFoldMovingRelativeToBothEndsLiftsOffAndMeetsTheNextRidge` 在
固定导向的一对材料凸体上验证两侧镜像。参考脚本 `src/test/native/articulation/moving_fold_reference.py`
用三自由度的质量矩阵、常加速度自由传播和接触雅可比独立计算撞击时刻、冲量及做功。
起步首棱间隙加速度为 +2.41337391258 m/s²。冻结库对首棱给出 0.648233909923 N·s，
次棱无冲量且穿入 24.8467119619 mm。候选复用同一输入和断言，首棱冲量为零，次棱冲量
22.4727188688 N·s，步末间隙 +0.172982224463 mm，机械能变化 −76.9434841159 J。

Linux 与 Windows Wine 的双精度 JNI 各 100/100，Forge Level 各 6/6，Linux 定向原生
37/37。JNI 使用 `articulationPrecisionTest` 和下列显式 Bullet 制品。同一输入的冻结复验
选择 `--tests '*RidgeHandoffTest.aFoldMovingRelativeToBothEndsLiftsOffAndMeetsTheNextRidge'`，
辅助库沿用上一轮双精度 Level 构建。Forge 沿用下节的开发服入口。

| Bullet 制品 | SHA-256 |
|---|---|
| 冻结 Linux | `2b5c98d27ce343d4582de71a9f61a24ffa80a559767e098cfe07ed7eb264a85e` |
| 候选 Linux | `a6482474af7018ddab2dea50f1a4934cedef149bccb167c955b59c6586493866` |
| 候选 Windows x64 | `5e1e0f578e792d7bf35f34ee318552cdf02f57de19f5eea827dedea3ee847d92` |

此用例覆盖 60 Hz 单子步内的固定基移动副、无捕获及悬挂行的离地再撞击。真实地形
角点身份、浮动悬挂和有摩擦的带载形状交接仍须联验。阶段证据见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## Windows DLL 的 Forge Level 回归

从 Linux ForgeGradle 日志保留 `forgegametestserveruserdev` 的完整启动参数。将模块路径、
类路径、路径文件和 `MOD_CLASSES` 转换为 Windows 格式，在独立目录以 Windows Zulu
17.0.21.1 和 Proton Wine 11 启动相同 Forge 47.4.22 服务端。显式加载 Windows
双精度 Bullet `cbda8d7a` 和 API `9fc2112e`，日志确认 `Dp_Mt_Libbulletjme 23.2.0`。

Linux 与 Windows Wine Forge 各 6/6。覆盖混合刚体/多体重建、带载移除和重绑、跨机构冲量、
已提交运动快照、实际方块承载与远坐标的半砖编辑和释放。Windows Wine 进程正常退出。
实际 Windows 主机与生产包部署仍待验证。

## 双精度 Level 的真实方块盒

实际 Forge Level 在 X=16,777,232 的区段接缝放置四块石半砖。首个测试位置与远处
生成的深板岩重叠，现从该场地的高度图取得地面并在其上方布置半砖。修正夹具后，
冻结版本仍漏掉 X=16,777,230 的首块半砖。Voxel plan 保留 double 边界，旧缓存最终用
Float 盒中心和半尺寸安装。此处 Float 相邻表示间隔为 2 m，旧路径可以把一块宽 1 m
的盒放偏 0.5 m，或把两块合并后的中心移偏 1 m。

在可选双精度世界使用合并边界创建独立的零边距原生盒，盒中心与半尺寸均以 double
传入。原位半高、两侧合并、移除一块后形成孔洞、释放后射线无碰撞均通过同一断言。
Linux Forge 6/6，Linux 和 Windows Wine 双精度 JNI 各 99/99，定向原生 37/37。
普通 JUnit 在显式提供现有约束适配器后 190/190。

普通单精度 Forge 的原 1 mm 高度断言失败。独立复现按实际命中的合并盒放置，中心为
(2065, −51.75, 7.5) m，半尺寸为 (15, 0.25, 0.5) m。同一盒的默认 SubSimplex
射线命中 Y=−51.497150421143 m，GJK 射线命中 Y=−51.5 m。保留默认算法的失败记录。

Bullet 仍用 `2b5c98d2` 和 `cbda8d7a`。此轮 Linux API SHA-256 为
`7b0cdb0fd4d88f08bf811df5634275b93608cc302878c2f98dbb55117c4763d8`，Windows API SHA-256 为
`9fc2112e6b908511af02d105bc036cd17a1711c24de94630ff7b0ea387eb9b63`。

## 真实 Level 的跨机构碰撞与接触快照

两个材料机构共用实际 Linux Forge Level。每套机构由竖直移动副和固定子连杆组成，
两套总运动质量分别是 3 和 6 kg。仅上侧碰撞掩码准入下侧组。接触前两侧以
0.12 和 −0.30 m/s 接近。按共同重力和非弹性碰撞验同一步的两侧速度、已安装
凸体边界、动能损失及接触回调的正负冲量。

冻结组合的物理响应符合独立计算。旧 `ContactSnapshot` 对每个流形点调用 Float getter，
合计 0.8399999737739585 N·s，与 0.84 N·s 的单精度转换相差约 2.2×10⁻¹⁵ N·s。
双精度 Level 现在从原生流形点一次读取见证位置、法向和冲量向量。原双侧 10⁻¹⁰ N·s
断言通过。兼容字段 `normalImpulse` 保留 Float 类型。该回归验证已解算流形上的冲量，
多体材料点的接近速度及步内退役接触的 Level 发布继续验证。

Linux Forge 5/5，Linux 和 Windows Wine 双精度 JNI 各 98/98。Bullet 沿用下节版本，
此轮 Linux API SHA-256 为 `a3e831e152e3a469366de84f3eabf918332b606cc8fe16dff8a39be5b732a641`，
Windows API SHA-256 为 `060da9cbe72e41d89f809451a7707169c0d60e233f6236e6d1d2e3b97ac6b7e8`。

## 额外地形下的双段棱边接替

保留 `TangentRidgeHandoffTest` 的两步独立轨迹、浮动悬挂、两端公切线捕获、摩擦与重力。
在碰撞组中加入一个纵向投影位于右段下的低棱和一个横倾盒。两个附加盒均在原两步轨迹
的扫掠范围外。冻结的 `a45b3651` 因世界有四块地形而回到离散求解，首步次棱冲量为零，
步末穿入 28.6192583044 mm。同库原八项通过。

现在按碰撞过滤和实际凸体选择参与的棱边。存在多个接近候选时，用同一姿态的间隙、速度
和加速度估计到达顺序。接受仍依赖实际事件根、几何预检、动量和做功，各阶段还用两段
凸体的端点及截面扫掠界检查其他地形。超出已支持接触拓扑的候选继续由既有路径处理。
两镜像的首步接替和次步续载分别为 15.8931952461 和 9.78850014954 N·s，前后与
原两块地形候选的对应输出一致。独立轨迹仍用 `tangent_ridge_reference.py` 复算。

另在正在接近的右侧外端放置横倾盒，验实际接触时仍由共同离散步进计入墙面。
冻结版与候选分别得到相同的反向墙面冲量 52.0153126174 N·s、见证点间隙
−6.28×10⁻¹² m。将该近场对照纳入 JNI 回归，与远处地形用例一起复验。

Linux 和 Windows Wine 双精度 JNI 各 98/98，定向原生 37/37，Linux Forge 4/4。

- Linux Bullet SHA-256 `2b5c98d27ce343d4582de71a9f61a24ffa80a559767e098cfe07ed7eb264a85e`
- Windows Bullet SHA-256 `cbda8d7a676a7fde28b159885b9ab217b25eb228d5fa6f97943dfb958076397c`

## 多机构整步几何提交与回滚

`BentFoldTerrainTest` 让两棵承载的材料树进入同一个双精度世界，以 `minBatch=1`
分成独立求解批次。冻结的 `22b6e1b3` 遇到第二棵树的折面越过外端时，在报错前已推进两棵树。
原断言记录了两棵树的位置、广义速度和凸体边界变化。试算现在在一个私有世界收集各批次的冲量，
共同预检全部凸体。原输入被拒绝后，两棵树的位姿、速度、凸体与接触缓存均保持原值。
接受用例复核了两组的实际边界和支撑。

首个候选 `1d50106d` 在原 `TangentRidgeHandoffTest` 触发 `SIGSEGV`。
冻结日志与二进制反汇编显示，发布接触冲量时读取了地址 `0x8`。连续棱边试算已生成接触见证，
随后提交入口访问了只由离散试算分配的逐树数组。两种求解现在按同一机构顺序保存见证，
在写入世界前预留发布空间，在成功安装形状和约束后按机构发布。

同一份源码的 Linux 和 Windows Wine 双精度 JNI 各 97/97，原生定向 37/37，
Linux 可选 Forge Level 4/4。`FoldWorldContactTest` 分别观测两棵材料树，使用无摩擦
共面接触的动量、动能损失、实际安装边界和一次步进独立核对两侧冲量。
Windows Forge、真实 Level 中的跨机构动态交互和带载折点身份接力仍待验证。

- Linux Bullet SHA-256 `a45b36510bc6820e741d434f81016e21fefefac8a21015e59bfb65e25645a251`
- Windows Bullet SHA-256 `2bdab206238967d9910dacd6c25e450e72ba69120eb96901810e5a7dd2ebb622`
- 崩溃候选 Linux Bullet SHA-256 `1d50106d307a8812d22e46eedee90641048aa14d8a39543a2145268772c8eae1`

## 真实 Level 的带载移除重建与快照精度

使用 `runGameTestServer -ParticulationLevelGameTest`。两个可独立退休的材料机构在
同一 Level 以实际 60 Hz、单子步、20 次迭代承载。按 `(m*g+2 N)/60` 核对各机构
支撑冲量。移除第一套后第二套继续承载且世界 epoch 相同。世界重建会使旧材料形状、
查询和悬挂句柄失效，复用第二套树与静态支撑，重绑后再次承载。

同一 Level 上保留一个带非整数初态的旋转多体树及对照刚体。冻结实现读取 Float
位置和刚体速度，基座、连杆的快照速度均为零。旧发布路径相对同一步独立原生读数的
基座位置误差约 1.55 µm、线速度误差约 0.508 m/s、角速度误差约 0.165 rad/s。
可选双精度路径现在从实际碰撞体读取位置，对各多体树一次读取全部质心的世界线速度
和角速度。旋转多体的基座、连杆及普通刚体的同帧对照通过原 10⁻¹² 断言。
JNI 还将五类关节的批量读数和独立逐点读数比较，验证移除后原世界拒绝读取该树。

Linux Forge 4/4，Linux 和 Windows Wine 双精度 JNI 各 93/93。Bullet 沿用下节哈希，
新 API SHA-256 在 Linux 为 `65d8e774add525a5b45694e4f7c5854d21faf4e437f47fae7bcf1f6b8e1febe5`，
在 Windows 为 `cb5d6d80124cf5c0b118a6dcbe674eb5e3e983cf394aa5b84f03d5993f1b3ab4`。
真实 Level 的双机构承载覆盖独立机构和公共静态支撑，动态交互及 Windows Forge 待验。

## 同期棱边承载与步内失压

`TangentRidgeHandoffTest` 扩展到两条棱在同一步内承载。保持材料尺寸、摩擦、浮动悬挂
和公切线捕获。初始两处法向速度为零，由下表面导数确定第二外端的速度。
`python3 -B src/test/native/articulation/simultaneous_ridge_reference.py` 独立加密求解
受力与做功。1 m/s 用例两处持续承载，原 6 m/s 用例左棱于约 4.0100889 ms 失压。
冻结 `3e2c545e` 和只支持持续共解的 `ee2c056e` 在失压用例均留下 9.066125 mm
右板穿入和约 0.751344 N·s 右棱冲量。

最终候选正向与镜像通过。持续承载以 15 次评估得到 0.58690033、0.52265750 N·s。
失压场景以 20 次评估得到 0.01503833、4.44606622 N·s，右板步末正间隙约
2.15 nm，做功残差 8.49×10⁻⁸ J。阶段积分核对基座运动、两悬挂速率、两处捕获冲量
和总动量。双棱超限回滚后保持原位姿、速度、凸体、接触缓存与原行冲量，同输入重试通过。

Linux 双精度 JNI 93/93、定向原生 37/37、Forge 恢复与地形 2/2，Windows Wine JNI 93/93。
Linux Bullet SHA-256 `22b6e1b39cadf715d17493310e10997d49a8cb1042b874ca7d3619d162751c20`，
Windows DLL `71a01ce392a90e2990c5ed2d503a418eb7672a0303299928e678ada2d493ede1`。

## 移动公切线下的棱边交接

`TangentRidgeHandoffTest` 在原非共面两棱上运行浮动两悬挂和双段材料。
四个轮心组成两组三圆，以 `captureTangent` 持续捕获两端，保留原 5 mm 穿入门。
冻结版本 `dce855a7` 仅给首棱冲量，次棱为零，步末穿入 28.6192583044 mm。
原带载连续事件的准入不接受公切线约束。

`python3 -B src/test/native/articulation/tangent_ridge_reference.py` 从法线角平分线独立求
公切线交点、有限差分验 Jacobian、验力偶，并以加密轨迹计算两步的冲量和能量。
原浮动点捕获参考在抽取共用方程后 56 个物理量的最大变化约 2.08×10⁻¹⁷。
实际步进的接替和续载冲量分别为 15.8931952461 和 9.78850014954 N·s，步末间隙
均小于 6×10⁻¹¹ m。19 与 20 次评估下的做功残差分别为 5.26×10⁻⁷ 和 7.71×10⁻⁹ J。
实际基座位置和角速度、两滑块速度及两端捕获冲量通过独立轨迹，悬挂树线动量与合冲量一致。
镜像倒序及两次过限拒绝保持原生形状、接触缓存、原约束冲量和两树状态。

Linux 双精度 JNI 88/88、定向原生 37/37、Forge 恢复与地形 2/2，Windows Wine JNI 88/88。
Linux Bullet SHA-256 `3e2c545e63a68b062afa87e1d160d51f9657d34cc21685887d6d28e4c4646ddb`，
Windows DLL `1327d03141db4aa333fd2f13c7fd7df8389146a17fe5327b1a7dcb7a42fcb362`。
两空碰撞轮的浮动树和两固定 idler 提供惯性和捕获反力，地形由实际静态盒支撑。
该场景验证一对材料板的依序承载，同期棱边、新角点身份及完整机构继续验证。

## 浮动基座上的带载棱边交接

`FloatingRidgeHandoffTest` 在真实双精度世界调用 `step60WithMaterialImpulses`。
两处有限点捕获和独立悬挂随浮动车体共同参与两条非共面地形棱边的交接及持续承载。
冻结入口的次棱冲量为零，已安装凸体步末穿入 28.6975022341 mm。
保留同一材料尺寸、摩擦、重力、初始速度和原连接及做功断言。

使用 `python3 -B src/test/native/articulation/floating_ridge_reference.py` 独立复算轨迹、
冲量和能量。首步次棱冲量 15.9018219108 N·s，步末间隙 5.99×10⁻¹¹ m，做功残差
4.79×10⁻⁷ J，共 19 次评估。第二步次棱冲量约 9.79050 N·s，做功残差约 1.11×10⁻⁸ J，
共 20 次评估。两个场景方向和相反地形加入顺序通过。首次与次步过限拒绝保持两树状态、
实际碰撞形状、流形、接触缓存和所有原连接冲量。恢复上限后重试。

Linux 双精度 JNI 85/85、定向原生 37/37、Forge 地形和世界恢复 2/2。Windows x64
交叉构建的 JNI 在 Wine 下 85/85。双精度 Bullet SHA-256 在 Linux 为
`dce855a715da30bb46772149a44e0b29c45459bd48eb694c6f8c673ffe683f92`，
Windows 为 `fec0d7a35f082fdeb52496a16f5abcc54ece8d68a950482b455435eb4927edd3`。
目前回归覆盖一对真实变形材料段、有限点捕获及依序承载。
移动公切线与同期活动棱边待同一试算验证。

## 同一候选冲量的全行残差复用

用原生 8 项对照复验求解器。在候选冲量变动时重算完整残差，给同一候选的活动集及摩擦
判定共用。保持输出的 56 行状态、冲量、能量及残差逐行一致。固定尺寸 55 吨夹具
`articulation_sticking_full_tree_60` 接受 2700/2700 次求解，135 步用时 9.574417 s，
均值 70.905631 ms/步，P95 80.132662 ms/步。完整 60 Hz 步进的 16.67 ms 预算仍开放。

2026-11-20 同一原生可执行文件 `980789a2` 复核了 CTest 的两个 60 Hz 入口。
`articulation_full_tree_60` 关闭预测和粘着，脉冲阶段增能 29.3522115737 J，触发原
1 J 断言。既定规模入口 `articulation_sticking_full_tree_60` 同时启用预测和粘着，
保留 135 步和全部断言。2700/2700 次求解通过，脉冲增能为 0，实际安装残差为
9.9017521362×10⁻⁹ m/s。均值 67.705835 ms/步，P95 76.536340 ms/步。
两个结果来自固定尺寸规模夹具，完整变形履带与实际物理线程仍待测量。

## 多体碰撞体入场与带载悬挂行程

把原 1000 kg 车体、100 kg 滑块、50 kg 负载盒、静态地面、±0.1 m 硬限位及 1000 N
限力输入接到 `MultiBodySteps.step60`，同时运行无悬挂弹簧的对照。Java 使用现有
Float 重力入口，其实际读回值约为 9.81000042 m/s²。测试沿用原 5 mm 穿入和行程误差、
1 J 全局及单步能量限值，并对全 120 步计算能量。在有弹簧用例按实际位移独立核对
截断力律和有界储能。旧原生二次储能与 stock 诊断分别保留。

基线 `5bc54637` 的轮心读回 y=0.3 m，入场碰撞体的 y 却为零，首步流形出现
约 0.2 m 假穿入。首步最大增能约 986.48 J。入场时在建立宽相代理前同步双精度
基座和连杆碰撞姿态，原首步改为耗能。仅同步姿态时，带限力用例仍穿入 25.85 mm，
在第九步因独立估算的限位触达时间遇到接触共同冲量而越过行程。

分项对照中，共同接触单独收敛时带弹簧的穿入约 1.10 µm，行程达到 0.23536 m。
仅改为同周期行程速度界时，穿入仍为 20.19 mm。两者在同一 Bullet 岛联立后，
受载行程最大为 0.100 m，有弹簧和无弹簧的最大单步增能分别为 1.82×10⁻¹² J 和
4.37×10⁻¹⁰ J，全局增能为零。稳态轮端及地面冲量符合各自支持质量。弹簧冲量达到
16.6666666667 N·s，最大储能加做功差为 3.55×10⁻¹⁵ J。两组都在实际碰撞体入场后
读取初始姿态。地面接触与止挡行按已接触岛归并，独立的未接触止挡保留步中触限。

共同求解及摩擦分载数学移入 Core 原生模块。历史环境开关和重放场景放在测试适配器。
抽取及格式整理前后，8 项原生对照的 56 行冲量、状态、能量和残差输出逐行相同。
最终 Linux 双精度 JNI 81/81、定向原生 38/38、Forge 恢复和地形 2/2。
Windows x64 交叉构建后在 Wine 下双精度 JNI 81/81。Linux 双精度库 SHA-256
`7b343e1251a0e5a83c9bc583cb9a70c4c2ff5db6111a5ec01ad406e9b172ee72`，
Windows DLL 为 `69c8b02dfc5f087a79871dba52a67fdc5c4560be1b21a44fefdf082402f2f1e2`。
共同速度界覆盖步末行程。一般带载碰撞事件、滑移和整车规模的 Core 世界验收继续开放。

## 固定导向双悬挂的棱边接替与后续承载

沿用两条非共面盒棱、材料截面、重力和摩擦。在左右外端接上纵向导向车体的两个竖直
悬挂。原 `c113d04a` 的离散步进给次棱零冲量，步末穿入 28.661674 mm。
固定基座的纯移动副具有恒定质量矩阵，端点捕获和悬挂位移对关节坐标是仿射量。
接触试算将两端捕获、悬挂和地形的冲量与做功一起积分，再进入实际 Bullet 步进。
首步采用 19 次事件及反力评估。次棱法向冲量 15.9012128769 N·s，步末正间隙
约 6.01×10⁻¹¹ m。右端冲量限为 1 N·s 时预提交拒绝，恢复 5 N·s 后原状态重试。

首步候选 `23189fd4` 的第二步几何和冲击试算通过。两段 Cash–Karp 的做功残差
3.44422147×10⁻⁶ J 超过原 10⁻⁶ J 门，普通离散路径随后前进，绕过了原场景应有的
超限拒绝。独立六坐标轨迹比较了同一作用力下的积分误差。Fehlberg 八阶公式用 13 次
反力评估和非负积分权重，第二步共 16 次评估，做功残差约 1.03×10⁻⁸ J。
在首步和次步间保留右端的 2 N·s 限值，第二步拒绝。已安装形状、两个多体的点状态和
广义速度、活动接触缓存以及有限捕获和悬挂冲量逐项一致。恢复 5 N·s 后重试，次棱
法向冲量 9.78315510120 N·s，右端 Y 捕获量 4.12861366778 N·s，机械能变化
−33.6546707689 J。两步参考由 `python3 -B src/test/native/articulation/suspended_ridge_reference.py`
独立复算，细化、逐体动量及功门通过。[Fehlberg 报告](https://ntrs.nasa.gov/citations/19680027281)

Linux 双精度 JNI 79/79、定向原生 36/36、Forge 恢复和地形 2/2。Windows x64 交叉构建后
在 Wine 下双精度 JNI 79/79。Linux `libbulletjme.so` SHA-256
`5bc5463767a2e187ed87e748c6824deeac88825b81f0825df722eaaf06a133a9`，Windows DLL
`4478d74dbb4668513df806c64b4385c256bce58c9302f8a3b55d5f60c0f0a799`。
当前回归覆盖一对材料板、一组固定导向悬挂和依序施载的两条地形棱。浮动基座转动和同期
多接触仍待验证。

## 移动外端接替后的次步承载

用首次交接通过的原输入继续一个 60 Hz 物理步。旧库 `1a520683` 只在步初接触时
启动分段计算。首步遗留 1.31×10⁻¹⁰ m 的正间隙，次步转入离散求解。次棱法向冲量仅
0.431690949472 N·s，实际凸体穿入 6.522781 mm。独立轨迹得到次步法向冲量
3.00133022066539 N·s。

现根据步初间隙、法向速度和加速度定位自由接触。原输入在次步约 2.16 μs 重新接触，
随后持续承载。反力积分使用两段五阶 Cash–Karp 求积，整个物理步共 15 次事件与反力评估。
被动地形对使用端点位置和速度构造的三次轨迹包围界，核对整个阶段的分离。原场景及镜像
倒序的次步法向冲量为 3.00133027088 N·s，实际距离 2.13685×10⁻¹⁰ m，累计能量
−51.8402455186 J。两步的端点、动量和能量均与独立复算一致。

Linux 双精度 `libbulletjme.so` SHA-256
`c113d04a5ccbe07d175ee332bfef7cc9caf95f42c6809a5c932b40815a550080`，
JNI 75/75，定向原生 36/36，Forge 恢复与地形 2/2。Windows Wine JNI 75/75，
DLL SHA-256 `1170679696fc9e75720d039c0c368f5942b2aa0b59b1bb5d4892819a1f7a3951`。

## 移动外端下的真实棱边接替

沿用固定折角用例的两块斜盒、截面、重力和摩擦。在右外端加入 1 kg 的独立竖向
质量和 −0.8 m/s 初始相对速度，共同平移仍等效为 7 kg 与 5 kg。原 `d7f3cd52` 走
离散试算，仅给首棱 0.628436384656 N·s，次棱为零。下一棱在步末距实际安装凸体
−28.918304 mm，按步末板端独立重算得到同值。折角从 0.755104 到 0.743384 rad。

用 `python3 src/test/native/articulation/deforming_ridge_reference.py` 复算。参考轨迹使用
实际下表面和公共斜接面，保留各质点独立动量和材料牵引做功。首棱在 3.725108 ms 离开，
次棱在 11.196115 ms 撞击；首棱、次棱冲击、余时承载各为 0.1404794、13.0628799、
0.7939973 N·s。独立机械能与接触做功约 −48.397621 J。采用分段积分的数值诊断用了
15 次事件和反力评估，与细化参考的能量差为 5.21×10⁻⁷ J。

实际 Bullet 步进接入了固定基座纯移动副的分段积分。导出棱边离开后自由运动，撞击时
应用真实材料反力，再用撞击后的端点速度重算下表面间隙曲率。出端反力在离开前的
有效接触点采样。原输入及镜像倒序加入地形通过。两条棱边的总法向冲量为
0.140479402811 和 13.8568773492 N·s，步末实测距离 1.31317×10⁻¹⁰ m，机械能变化
−48.3976216652 J，冲量、位置、速度和独立能量断言通过。本步使用 16 次事件及反力评估。

Linux `libbulletjme.so` SHA-256 `1a5206830ce71ecb7f0651ab791955f45c334ba1ed1da38f35c18393d65b4766`，
JNI 73/73、定向原生 36/36、Forge 恢复与地形 2/2。Windows DLL
SHA-256 `2d69adeb114ba3a3c6b73f82f019b7dd1434ea77d5ba6c88d361ec4fd56c931c`，Wine JNI 73/73。
当前场景为一对材料、两块静态盒、一个外端独立移动。下一步继续承载、同期法向、
外端捕获与浮动悬挂的共同交接仍待验证。

## Windows x64 双精度编译、加载与暂存包

使用 MinGW-w64 GCC 14、Windows Zulu 17 和固定的 Libbulletjme 23.2.0 源码构建
四个 PE32+ DLL。跨编译补齐上游 `Winsock2.h` 的大小写和 `ws2_32` 链接。向量核的
GCC 动态分派依赖 ELF，PE 使用相同方程的通用编译路径。

统一测试类路径后，首个 Windows 候选为 66/71。五个限位用例在首段就耗尽 20 次更新。
JVM 线程的 x87 控制字为 `0x0a7f`，区间运算实际使用 53 位，分解退回逐行迭代。
区间分解在操作内启用 64 位有效数，退出时恢复调用线程的精度和舍入模式。复验为
70/71。最后一个倾斜场景的限位冲量已稳定在约 7.44 N·s，但 1.916×10⁻¹⁶ N·s 的
法向冲量在相邻浮点数间往返，耗尽余时预算。现在通过已安装速度增量检查实际限位方程、
法向互补和摩擦圆盘，当原方程达到按运算规模计算的舍入误差范围时结束冲击阶段。

Windows x64 JNI 71/71，使用 Proton Wine 11 和 Windows Zulu 17 执行。
采用静态编译器和 OpenMP 运行库的四个 DLL 只导入 Windows 系统库。重新打包后从
ZIP 解包，先由 JAR 中的 `NativePhysicsLoader` 校验并加载，再以同一 DLL 执行 71/71，
零跳过。Windows `libbulletjme.dll` SHA-256
`9a075022a282c8d172a22401db0f5da8626ee968560b79d6a95a3932556eaed7`。
Linux 同源码 `libbulletjme.so` SHA-256
`d7f3cd525ac7f93dc26f45dc525886f124c6c3bda36d6ed8f6577a80e2716ffe`，JNI 71/71、
定向原生 36/36、Forge 世界恢复与地形 2/2。生产 JAR 的默认路径仍加载各平台
单精度 23.2.0 库，双精度暂存包通过现有显式路径和 SHA-256 启用。真实 Windows
主机的 Forge 世界与完整整车待验证。

## 固定折角双段的棱边接替

两段板共用两个平移自由度，折角固定。第一个斜盒棱边在 3.72473 ms 离开板外端。
第二个斜盒棱边在 12.40980 ms 碰撞另一板底面。原库将首棱承载持续到步末，漏解
第二棱，安装后穿入 19.53437 mm。先前扫掠候选还会被远处绕纵轴倾斜的盒拒绝，
重现同一穿入。原失败库分别为 `34a4996f4d63782ece3a23fa41ee2119e468d754c8e38c92926945a7dac72171`
和 `cb4fcdfd107f72f78eedff06d3d7b7da77486ec58589ccbaec800a005f3ed839`。

按实际挤出截面的分离轴求离开、碰撞与余时，累计一次 Bullet 步进的冲量和积分位移。
不符合平面模型的静态盒只在全阶段扫掠包围盒与其含接触余量的包围盒严格分离时略过。
原输入、镜像、地形加入顺序以及远处倾斜盒用例通过。首棱法向冲量为 0.172488785874 N·s，
次棱法向冲量为 24.6002126501 N·s，末态距离为零，机械能变化 −80.4734812527 J，
与独立的分段动量及做功一致。

撞击时刻移到步末之后 20 μs 时，初版扫掠只准入步初有承载的情况，次步碰撞提前由
离散求解处理，实测 25.4015483858 N·s 对解析 25.4310692392 N·s。修复后允许无穿入的
自由初态进入扫掠，原解析冲量、状态和做功通过。步末之前 20 μs 的对照同版通过。

Linux `libbulletjme.so` SHA-256 `966daa1b2519230b7e313e3af33ab32d9386be9a246772341926f0f9e63a8616`。
双精度 60 Hz、一个子步、20 次更新预算，JUnit 71/71，定向原生 36/36，Forge 世界恢复与
地形 2/2。该组用例覆盖固定折角的平移，同期多法向、滑移反向及外端运动引起的折角变化待验证。

## 同一树上两对带载履带的几何提交

同一多体树的两对材料段分别在两条真实棱边上承载。旧库在一对材料段的折面异常前已将
另一对折点推进约 1.87 mm。新库以同一岛内的试算姿态检查全部材料段，并在写入任何一段
以前计算同组流形的见证输运。拒绝时保持两对姿态、广义速度、安装距离与流形。
接受步核对两对各自实际地形见证和广义冲量。Linux 双精度 JNI 64/64、定向原生 36/36、
Forge 世界恢复与地形 2/2。

`libbulletjme.so` SHA-256 `34a4996f4d63782ece3a23fa41ee2119e468d754c8e38c92926945a7dac72171`。
覆盖范围为同一材料树上的两对已安装折面，活动角点随地形变化的同一步接替仍开放。

## 浮动悬挂与弯折双段共同试算

在两块斜盒的原短段输入上连接两处有限捕获、两个独立弹簧和浮动车体。旧步进在折面
报错前已把有效裁切长度从 56.15 mm 推到 −3.49 mm，并建立了六个流形。现在将原双侧
约束与碰撞一并在副本求解。三组拒绝测试逐项比较轮端和车体状态、捕获与弹簧冲量、
材料状态及碰撞缓存，包含已有承载缓存的输入。

接受步在两组带摩擦的非平行接触中，从原位姿的力臂和实际冲量独立复算车体与双轮线
角动量、弹簧和捕获本构，以及材料段速度和做功。安装从求解器实际行的 `Jᵀλ` 回传。
Linux 双精度 JNI 62/62、定向原生 36/36、Forge 世界恢复与地形 2/2。
`libbulletjme.so` SHA-256 `1c43c2b7d5d4ed63632cb3a22af859099a51f7425426f9635662ccb0e651cb18`。
试算覆盖同一岛内的一对材料段及关节树。真实地形角点接替仍在验证。

## 弯折双段的带载几何拒绝

两块零边距静态盒分别以真实棱边接触两块材料板，接触法向不同。双向轴速、两种地形
加入顺序、摩擦系数 0 和 0.4 共八组，逐样本核对见证点、反作用、冲量与独立做功。
最深已安装穿入 2.81 μm。

短段有效裁切长度为 56.15 mm 的输入在旧步进中推进到 −3.93 mm 后抛出折面异常。
已有流形的输入从 16.38 mm 走到 −13.62 mm。另用承载步保留真实接触冲量，再施加
−675 N 轴向恒力。旧库在报错前把 59.30 mm 的有效长度推进到 −9.71 mm。
同一输入在隔离试算中拒绝。原世界保留两外端、折点、广义速度、实际已安装边界、
流形和接触冲量。已接受的弯折冲量在同一物理步写回，原有流形见证及做功断言通过。

Linux 双精度 JNI 60/60、定向原生 36/36、Forge 地形及世界恢复 2/2。
`libbulletjme.so` SHA-256 `96de32bbcc66654adf484e03016be20b581ffc24e60e7726989e01754ab41385`。
双段隔离试算覆盖单树和静态支撑。带附加闭合或悬挂的非平行法向交接继续验证。

## 斜盒支撑边的带载触限

`LoadedTravelTest` 保留非共面邻盒失败的输入和 1 N·s 限位拒绝断言，并对照仅由斜盒
顶边承载的输入。旧库的两项测试均失败。新库从真实凸体提取轴向顶边，在分离平面中逐段
裁切。平盒的面和斜盒的边共用导轨法向约束。面接触按面积分配压力，只有线接触时按长度
分配压力。原形状和公共边见证保留。

两端拒绝的折点、悬挂状态、限位冲量、已安装边界距离和流形列表逐项相同。原状态重试并
连续走两步，单边承载与等轴向范围平盒逐板冲量一致，第二步长段承载 1.48574191310 N·s。
逐样本核对实际支撑位置、法向、摩擦方向和冲量界。

Linux 双精度 JNI 56/56，定向原生 36/36，Forge 世界恢复与地形 2/2。
`libbulletjme.so` SHA-256 `ef7ccaa15b2c2460a95a0313203b70fd244f721892c71ccbc2d43ff7fa6cabbd`。
当前范围为固定直导轨、静态盒与同一个分离平面。非平行接触法向的连续事件仍在验证。

## 已安装材料凸体的只读距离

实际 Linux 双精度 JNI 54/54，定向原生 36/36，Forge 地形与世界恢复 2/2。候选
`libbulletjme.so` SHA-256 `d38722b5aab9dc6e9bae72e2a0e41c644930f3550b9dc915328a459ab1bbe404`。
独立解析探针覆盖旋转平移后的 40 μm 厚凸体、内部负距离、面棱顶点的外部欧氏距离和探针半径。
原弯折承载输入核对两个凸体的公共端面，原步末触限两端镜像核对短段归零后为空和长段仍承载。
查询后读取的折点位置与速度逐项相同。错误线程与已替换形状会被拒绝。

同库另做非共面邻盒诊断。保留共面分割用例的浮动悬挂、±3.75 m/s 入射、摩擦及 1 N·s
拒绝时的原状态断言，把第二个盒绕共有顶边倾斜。两端在抛出折面异常前各越过限位 26.97 mm，
近端行已写入 1 N·s。原共面分割回归通过。几何输入及根因记录见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 沿导轨重力下的折点触限与再展开

加入 ±1.25 m/s² 的沿轨重力，原步进在导轨准入处退出。受限试算抛错前把折点推进到 −1.027291736291673 m 与 1.0266435895724668 m。事务在有限时长阶段对材料轴向动量施加重力。在端点以限位承受向外分量，静摩擦在有容量时承受向内分量。原步骤的 1 N·s 拒绝和 100 N·s 原状态重试保留。所有方向的第二步独立复算导轨动量、车体与两悬挂的外部冲量。

无摩擦支撑的向内重力使短段在触限后同一步从零长度重新展开。原版本抛出静摩擦不足错误。引入由零起速的余时滑移，使用实际中点裁切面和摩擦容量求新的折点速度及位置。有限摩擦负例的诊断发现旧试算把无摩擦上界的残差当成驱动冲量，连用十次仍剩约 4.194e−7 N·s。现在由实际裁切面求该上界残差，原迭代预算和门限保留。动量复算从输出见证点独立得到向外两段的事件时间与冲量，以及向内余时的库仑摩擦、位移和承载。

另以 62.5 mm 初始距离、±3.75 m/s 入射和反向重力重放无摩擦镜像。重力让触限时刻超过 1/60 s，原实现拒绝整个阶段。现将阶段截在步末并重新求该位置的中点接触。两端步末距界 0.173611 mm，仍有入射速度 3.729167 m/s，限位冲量为零。阶段仍在同一实际 60 Hz 单子步的 20 次更新预算内。真实多轴折点、一般空间接地、同一步多次换向与非共面角点交接继续开放。

Linux 双精度 Bullet 库 SHA-256 `d74d19ec653d3cea15aa0e6027eef63762d8be64ac0ac9b264539ae2f21e34be`。JNI 53/53，定向原生 36/36，Forge 生命周期和地形 2/2。

## 相邻共面地形盒带载交接

以同一浮动悬挂与固定导轨夹具重放，在带载盒的横向中线拆分为两个不同深度的静态盒。保留完整的支撑面与真实盒并集。修复前两方向的 1 N·s 限值试算均把折点从 ±0.96875 m 推到 ±1.0269675343272775 m。周边包围盒检查把第二块承载盒当作独立干涉体，普通步进在抛出几何异常前已推进。

浮动悬挂事务按实际相邻零边距盒的无内域重叠共面顶面收集支持集。各段与每块盒分别裁切，法向反力按实际接触面积分配，按各面对材料点的局部摩擦与轴向导数合计反作用。先核验整步动量和限值，再安装一次，并只退休本次支持集的旧见证点。把两个实际盒的见证分别按横向位置复算，两盒每步等量分载。接替长段第二步为 1.48574191310 N·s，缩短段为零，与同顶面单盒对照一致。此对照覆盖横向分割。不同法向、带切向重力、多机构及折角接替仍需验证。

Linux 双精度 `libbulletjme.so` SHA-256 `15ce06d400b6053c83095e92d3b470e67d7121a5cd227082a40afd4cdf5aeed7`，JNI 49/49，定向原生 36/36，Forge 的实际 60 Hz 世界恢复与地形碰撞 2/2。Forge 加载 `libarticulation_api.so` SHA-256 `82c28b3a176d46733a5da08eb4ded13c09ed5b0616346e05781c7d3ef0f11972`。世界恢复和地形用例覆盖最新库的生命周期与基础接触。

## 接触分载的列尾范数更新

冻结 516 行真实夹具矩阵，对一致目标的独立复算中，秩均为 194，原 516 行最大残差由 2.66e−15 变为 5.11e−15。分解中位数由约 72.7 ms 降至 51.6 ms。Householder 更新后扣去新首项平方，范数接近数值抵消或原秩门时以实际列尾重算。原面积、独立圆盘、限力、安装残差和能量断言保持。

Linux x86-64 的 `articulation_precision` SHA-256 `39bbd439ef9fab8b87cdbcf6f89f0e2424c3adfd2380d3655f9d31cd3e3a7a34`。实际 60 Hz、单子步、20 次迭代，135 步全部通过，均值 228.38 ms，P95 281.94 ms，最大 290.87 ms。最大安装残差 9.9018e−9 m/s，375920 个圆盘零异常，静载和悬挂脉冲增能为零。Forge 并发运行时同一规模测试通过，耗时 54.27 s。定向原生 36/36。16.67 ms 实时门继续开放。

## 浮动公切线交点在静态支撑上的带载到达

在固定材料导轨上保留两个真实材料段、3.75 m/s 的入射速度、外端有限捕获和锐边支撑盒。四个轮站含两个独立滑块、两个固定于浮动基座的导轮。轮半径 0.375 m，轮组纵向预载位移 62.5 mm，使相邻圆心的切点导数参与受力。初次测试在两端的 1 N·s 拒绝后均读到越界 26.965844 mm。旧阶段要求全部子链接为滑块并拒绝公切线捕获，实际世界已经走过普通步进。

浮动阶段现允许固定子链接参与质量与惯量，对每个捕获按实际三轮切线交会求位置和速度，按同一转置分配三个圆心反力与参考系力偶。固定子链接贡献质量和角动量，广义坐标积累仅遍历活动滑块。1 N·s 拒绝前后快照一致；100 N·s 重试后第二步短段支撑为零、长段 1.53244647482 N·s，折点静止。次步从实际世界中的五体位置、线角速度和两处捕获/弹簧冲量重算总角动量与两个滑块的轴向动量。独立审计用平面半角公式重建交点、对每个轮端位移作中心差分。原 60 Hz 单子步双精度 JNI 48/48，定向原生 36/36。`libbulletjme.so` SHA-256 `e77031a0a52b2249d468febf13729086ce3da2265b77e6ea7b1269be0d5dedd4`。真实地形折角下两外端的空间运动、活动接触切换及完整规模性能仍待验证。

## 静态支撑上浮动悬挂的触限与冲量安装

同一阶段联立悬挂树线角动量、两轮滑块动量、原有限捕获弹簧、材料滑移和到达时刻。原生阶段使用 Bullet 的空间位姿与局部惯量，单步接触分载使用两段实际截面与支撑的重叠面积。安装在普通岛内按各阶段外部冲量、力矩和滑块轴输运累积，再扣除 Bullet 已积分的自由动量。位移和转角随已验证的阶段轨迹在正常位置积分中输运。

最初的安装候选保留了拒绝前快照，但返回 `Expected an undamped free base driven by gravity and registered rows`。`inertiaSnapshot` 建立新树时沿用了 Bullet 的 0.04 默认阻尼。阶段副本现继承源树阻尼、基座施力及积分模式。两镜像 1 N·s 限值在真实世界步进前拒绝，100 N·s 原状态重试通过。触限时刻 0.00836010186372 s，所需反力大小 7.43962158509 N·s。次步接替长段 1.48574191310 N·s，短段为零。JNI 从安装后的世界读取基座位置、角速度及三体总线动量，另验证平移、偏航、倾斜并随之旋转重力。

Linux 可选双精度库 SHA-256 `b32fc5d07887b886e13b1546424a30be117f18b4905a4cdf19eaaa2c88eb4480`。`articulationPrecisionTest` 47/47，定向 CTest 36/36。独立原生对照首步含冲击共 12 次非线性更新；数值雅可比逐列重算阶段，实时成本待测。当前支撑面静止，材料导轨基座固定，悬挂树可浮动。移动公切线带载交接、多支撑面、带切向重力和一般三维几何、平台与实时门继续开放。

## 浮动悬挂基座带载到达与拒绝后越界

材料导轨固定，悬挂基座可自由平移和转动，两轮质量 2、3 kg，轴距 2 m，储能、限力、摩擦和地形沿用原 JNI 输入。首步 1 N·s 限位上限应在安装前拒绝。`GuidedFoldSuspension::parallelSliders` 要求固定基座，事务返回后进入普通世界步进，折点由 ±0.96875 m 走到 ±1.0269675343272775 m，随后计算对向材料面的交会时报 `Opposed spans have no finite shared face`。两个方向独立执行，原异常文字、拒绝前后状态和原状态重试断言全部保留。候选 `libbulletjme.so` SHA-256 为 `cebcf83186877389e4d8f8b1e4245222a7070ae90defe7e01c49d166d216b7c4`。全量 `articulationPrecisionTest` 为 45/46。

仅为测量而允许阶段副本计算浮动基座、在安装前强制退出，诊断库 SHA-256 为 `c3c7c57961dc9006d74d47c370f14bc916633449b5908921a02ccc506f36c095`。两方向的实际阶段数据冻结在 Core 的 `src/test/native/articulation/floating_suspension_phases.csv`。在该目录运行 `python3 floating_suspension_balance.py`。按冻结姿态复算的捕获本构最大冲量差 5.59e−16 N·s。首阶段仅改变姿态就产生 7.22939e−5 N·s 横向偏差；整步横向、竖向和绕世界原点的角动量差分别为 0.00164470841 N·s、9.81344e−7 N·s、−0.000202409593 N·m·s。零时冲击阶段没有悬挂冲量。两镜像在原 1e−9 N·s 线动量门失败。

同目录 `python3 floating_suspension_arrival.py` 由原质量、初态、捕获、弹簧与平面盒接触宽度独立联立两轮滑块、车体线角动量及滑移事件时长。力矩使用阶段步初力臂，捕获沿原步初雅可比评价，步末动量用输运后姿态。两方向的触限时刻为 0.008360101863718217 s，限位反力大小 7.43962158509 N·s。首步计算了 11 次非线性残差迭代（含各阶段初猜），另计一次冲击，求导另有逐列评估。各有限阶段的悬挂机械能下降。平面独立参考尚未安装到 JNI，也尚未验证一般三维功率收支与实时成本。

## 带载短段恰在步末到达

静态零摩擦支撑，2 kg 轴向材料以 ±3.75 m/s 跨越最后 62.5 mm，解析到达时刻为 1/60 s。两块板在此步均有地面载荷。首次 JNI 试验报 `Contact phase requires positive finite duration`。求解器在累计阶段时长已等于整步时仍请求冲击与余时支撑。自由导轨和双悬挂路径分别复现。现在在实际到达阶段结束本步，保留该阶段全部材料和悬挂冲量、入射速度及步末位姿。下一步由端点限位提供反向 7.5 N·s。测试在两端镜像直接读回限位、轴速、已安装接触及独立轮端动量。步中到达仍在到达所在步施加冲击。

静态盒带载短段恰在步末归零的两端镜像通过，含双悬挂的实际两步动量。定向原生 35/35、双精度 JNI 45/45。

## 接触范围外的静态地形

在导轨支撑盒之外先加入两个相邻的静态盒，原 1 N·s 限位拒绝报 `Opposed spans have no finite shared face`。原周边检查拒绝一切额外静态刚体，悬挂阶段副本也要求复制每个碰撞参与者。现在先用整个物理步的导轨、支撑与自由刚体扫掠范围（含接触打破距离）检验静态盒是否分离。通过检查的静态物体保留在实际世界，阶段副本按同一集合筛选。静态盒互相接触不产生求解行。两端镜像、双悬挂及无悬挂均与孤立原场景逐步比较位置、速度和逐板冲量。

最终定向原生 35/35，Linux 双精度 JNI 44/44。原生库 SHA-256 `ebc918781be21fdaee6a62188961a4a2a41d7cdd572bc2b79980b38911cf1667`。求解区域内存在多个真实支撑面时的共同分载仍开放。

## 静态支撑上的带载触限

原 Java 双段导轨使用 4 kg 竖向滑块、2 kg 轴向滑块，距端点 31.25 mm，入射速度 3.75 m/s。将支撑换成静态盒，首步 1 N·s 限冲量拒绝时原入口先报 `Opposed spans have no finite shared face`。固定地形不满足原来的运动学物体与非零位移条件。独立动量断言覆盖两侧、带或不带两处悬挂、两步实际安装。首个候选保留了接触冲量，但向左到达后的残余 −4.44e−16 m/s 在第二步触发无效到达预测。原中部支撑夹具还出现一次零余时异常，以及从步末流形读取的接替板支撑丢失。

静止支撑上，单调收拢段的接地范围只会缩小。按该段步初实际接触面积选择是否需要交接；支撑仅在长段时继续走原 Bullet 支撑路径。发生交接时，依阶段冲量与整步轴向动量独立核验非弹性反力。余时法向承载、无切向外力的静止解及次步摩擦与限位冲量分别验证。

静态锐边支撑盒上，两端镜像的带载收拢、原状态拒绝重试、次步承载通过。含双悬挂时，次步长段承担 1.51330479596 N·s，短段载荷、折点速度和继续限位冲量均为零。 Linux 双精度 JNI 43/43，定向原生 35/35。`libbulletjme.so` SHA-256 `6144b9142aaa1eaa97411fc7eaf9052891b2c7ae4cc94c6332544ca2e14078d0`。当前证据限定在固定导轨、共线双段、步中到达和重力沿支撑法向。

## 2026-11-19 带载导轨的旋转对照

`LoadedTravelTest.loadedTravelUsesTheGuideFrameAfterTiltingGravityAndTheWholeScene`
沿用原固定基座导轨、两处有限捕获与独立悬挂、支撑盒与止挡。将场景平移至
`(32, 0, −64)` m，再整体偏航 37° 并绕世界 Z 轴旋转 `atan2(−3, 4)`。重力从
`(0, −10, 0)` 变为 `(−6, −8, 0)` m/s²，保持与支撑面垂直。
两端镜像、两种牵引方向、1 N·s 限位拒绝、原状态重试及连续两步的断言均保留。

旧入口把世界 Y 当成导轨法向，旋转输入绕过带载事务。读取实际导轨法向后，
以相邻四顶点支撑面核对切触几何。原 GJK 单点法向有侧向误差，一个无重叠
材料段的轴向间隔为 7.8125 mm。脱离世界的导轨阶段用共面面积判定这组见证点。
在树的局部坐标中计算短段和相邻段差向量，避免先加世界平移再相减。已经安装的
局部材料映射逐项相同的刷新直接保留原局部见证点。

旋转后的导轨法向速度残余为 2⁻⁵⁵ m/s。整步法向动量保留该项，捕获的三轴反力
投影到导轨广义方向。阶段分载按几何及响应核查后施加实际逐行冲量，再复核全行。
滑移区面积形心上的切向反力经实际材料转置与逆惯性计算，保留舍入尺度的横向分量。
两条重复法向的响应完全相同，目标差 1.388e−16 m/s。分解候选使用独立行，原行与
已安装响应均继续接受原逐行审计。

零时冲击保留硬限位。有限时长试算提供接触与悬挂自由响应，止挡互补条件在余时
动量方程中实施。旧余时试算重复装配硬止挡并读到约 3.06e−17 N·s，导致拒绝。
两组冻结的九行矩阵精确有理数解位于 binary64 相邻舍入分界附近。逐行稳定回退
各耗去 4 次更新。区间分解允许单个舍入分界并保留原残差及限值。

Linux Release 实际 60 Hz、单子步、20 次迭代。定向原生 35/35，全部双精度 JNI 42/42，
零失败、零跳过。`libbulletjme.so` SHA-256
`bbabc78803aa4b9602bfe6aa9ea729675070a00a958a035297b26016baf6ffa4`。
场景的底座固定、支撑只平移且重力垂直于支撑面。浮动基座与一般三维带载交接仍
需用真实混合岛验证。

## 同一步内复用活动集响应基

前 12 步沿原双精度 60 Hz、单子步、20 次迭代的固定尺寸材料输入诊断。第 2 步自由行从 443 减到 408 时秩恒为 170，共 36 次分解，无边界释放。前 12 步合计 220 次分解。原路径只在零空间方向下保留列基，满秩子空间求解撞到边界后会重复分解。离线候选的同一前缀分解 11 次，基内求解 177 次，240/240 次接受。自由列的响应基在一次活动集搜索内有效。已有枢轴被约束时用剩余自由列换基，对缩放后 Gram 逆矩阵做合同变换。边界释放、换基系数过小或当前原矩阵的基内残差检查失败时冷分解。完整原行、圆盘、安装残差和原断言保留。

对称镜像写入逆矩阵的试验在原 CTest 60 s 超时。诊断到第 52 步有 120 次重选分离约束，其中 114 次在已有代数候选上又执行摩擦分载。一次可见原切向冲量 9.12423e−9 N·s，重解将其法向负载置零，导致圆盘半径为零并重新分载。按当前原圆盘和完整摩擦定点合格后复用候选的试验移除了这组重复分载，但第 109 步接触求解 20/20 次未接受，候选仍超时。两次试验的失败保留。工作树用逐项计算合同变换的全矩阵版本，该版本通过原 135 步断言。

`articulation_precision` SHA-256 `dcf14b2848aa92ad8c80bc420ca913d9e2f8c898403a4cffaca6e7856473e66a`。Linux x86-64 Release，同一核串行回放冻结前版和当前版分别为 56.50 与 38.86 s，测试主机时序波动。当前版原 CTest 耗时 36.09 s，接受 2700/2700，累计真实轮端载荷 427854.944208 N·s，悬挂独立响应 18.368357 mm，静载及脉冲增能均为 0，最大已安装残差 9.9542e−9 m/s，383360 次圆盘核查无异常。完整回放共 134 次分解、2161 个基内方向、4897 个缓存零空间方向。定向原生回归 36/36。此性能改动属于原生规模求解的试验路径，JNI 产物仍为公切线带载资格测试所用的 e77031a0… 版本。规模夹具平均 267.20 ms/步、P95 308.32 ms、最大 323.42 ms，一步预算 16.67 ms。一般地形折角、完整变形机构及实际 worker 性能继续开放。

## 规模求解的活动集与摩擦分载采样

冻结 `articulation_precision` 的 SHA-256 为
`e7e353dfaca9fba98fb0a7c43d7d5f81b364196efa59ed7c0c0bb1d5d62da50d`。
以 `SPARK_ARTICULATION_STICKING=1` 运行 `articulation_precision full 60 predictive`。
原 135 步的预接触和粘着输入接受 2700/2700 次求解。只读诊断中，134 次分载的行变量图
均为一个连通块，保留秩为 194。尽管输入矩阵约九成为精确零，因正交反射造成填充，
实际参与循环的每四个连续反射系数中仅 4.53% 为全零组。

在同一 CPU 的完整回放中，参考 LAPACK 3.12.1 的带秩停止 QR、正交基展开和最小二乘
通过原残差、圆盘与能量断言，均值 101.59 ms/步，串行基线为 60.44 ms/步。
独立列更新使用 Bullet OpenMP 调度器的诊断中，同一组 CPU 亲和设置的两次串行基线
为 63.42 和 65.43 ms/步。两线程为 60.27 ms/步，四线程为 55.46 ms/步。三组并行
诊断的 12 行非计时物理输出逐行一致，含仅用一线程的调度对照。完整 60 Hz worker
持续 16.67 ms/步的验收仍开放。两种算法候选均归档为隔离诊断。

使用 SHA-256 `50dba4e7f0103f8c2a9bae589a7f7a37b117de0921cae89f715e944e6dda71c9` 的历史原生夹具和相同输入。`-pg` 采样构建的 135 步完整通过，`feasibleLcp` 占采样 CPU 自耗时 49.99%，`distributeSticking` 占 30.12%。第 2 步冻结的响应矩阵维数 516，非零占 11.35%，精确不同的行 392 个；归一化摩擦分载矩阵非零占 10.17%，秩 194。原物理断言同时检查 12 个悬挂载荷、24 个材料体及实际落地残差。

候选 `403fd7c612c0e37286303e477a19c3d1b61b3f626e162b0750682fd8046b4b3e` 在 Schur 更新中只略过精确为零的连续列块。原 CTest 在 60.03 s 超时；同二进制完整回放 74.26 s，均值 550.00 ms/步。相同主机这一轮的冻结基线回放为 83.68 s（619.78 ms/步），此前相同基线有 194.97 ms/步的测量，本次两次诊断首尾有重叠，尚不能量化加速比。两次完整回放的接受数 2700/2700、383400 个摩擦圆盘检查、分载、能量和安装残差输出一致。仍需在完整实时预算 16.67 ms/步下验证。

精确重复的归一化摩擦分载方程按出现次数加权，保留全部原始圆盘与残差检查。候选完整回放 2700/2700，135 步均值 524.75 ms，P95 894.71 ms。原 60 s CTest 超时，16.67 ms 实时门开放。 候选 `articulation_precision` SHA-256 `b747e44e8aac151c5842875c3a41079f307a9509e878fd29b94ba2fb462037e1`。相同系数行而目标不同的最小二乘问题等价于按出现次数加权的平均目标，三次、两次重复的小型独立解为 (3, −3, 0)。原规模回放耗时 70.85 s，静载和悬挂脉冲增能均为零。相邻测量的主机耗时变化较大，仍需稳定复测。

## 2026-11-19 规模夹具的活动集与摩擦分载

本阶段沿用 `articulation_sticking_full_tree_60` 的 55 吨通用结构、12 个活动悬挂、
24 个固定尺寸材料体和 1500 N·s 独立脉冲。实际双精度 60 Hz、单子步、20 次迭代。
冻结的旧求解器在 60 s 门超时。另用同一冻结二进制跑完原 135 步断言，耗 99.498 s。
旧二进制 SHA-256 `2556494c3c27ccb75829d2caf10a18d7a7245e641934e0be1a6ba372796c6734`。

前八步的诊断中，359 次完整活动集分解耗 3.019 s。摩擦分载的秩分解和最小二乘
分别耗 1.428 s 和 0.570 s，投影耗 0.021 s。352 次触边中有 226 次沿零空间方向，
原路径每次触边都重分解。单独略过精确零系数的消元更新仍超时。采用分组归约与
重正交的集成中间版也在原 60 s 门超时。延长该中间版的诊断运行至完整断言用了
83.456 s，原物理断言通过。

候选在同一次活动集搜索中保留缩放后响应列的基坐标。触边移除基列时，沿本次零空间
方向换入对应自由列。释放边界或出现小换基系数时重新分解。候选失败时保留已保存
活动集与冷分解后备。摩擦分载以列主元 Householder 分解求归一化方程的行空间，在该
空间内对所有原归一化行做最小二乘。常驻响应矩阵和分解工作区复用内存。原互补残差、
双切向圆盘、装入后的速度残差以及物理断言继续逐行验证。

Linux x86-64 Release，原 CTest 入口耗 26.33 s，接受 2700/2700 次求解。
十二个悬挂承载，累计轮端载荷 427854.94421 N·s，最大穿入 5.277e−9 m。
独立悬挂脉冲响应 18.368 mm，固定轮相对平移为零，静载与脉冲增能均为零。
最大安装残差 9.997e−9 m/s，383400 个二维圆盘归属检查零异常。
135 步原生世界步均值 194.97 ms，P95 233.66 ms，最大 283.74 ms。
定向原生回归 35/35，Linux 双精度 JNI 41/41，零跳过。
`articulation_precision` SHA-256
`50dba4e7f0103f8c2a9bae589a7f7a37b117de0921cae89f715e944e6dda71c9`。

```sh
ctest --test-dir build/articulation-dp -V -R '^articulation_sticking_full_tree_60$'
ctest --test-dir build/articulation-dp --output-on-failure \
  -R '^articulation_(dependent|inconsistent|mixed_friction|cone|refined|material_|capture_.*60$|bounded_spring)'
```

该夹具的世界步均值仍约为 16.667 ms 实时预算的 11.7 倍。完整变形机构、Minecraft
worker、放置和恢复仍需单独测量。

## 2026-11-19 多体资源随普通世界移除而退休

修复前，`ArticulationLifecycleTest.treeReadmissionInvalidatesPriorQueryAndConstraint`
移除并重加同一棵树后，旧查询仍读出状态，触发原 `IllegalStateException` 断言。
仅按查询时的世界成员资格无法捕获两次查询之间的移除。可选双精度 Libbulletjme 在
普通移除入口调用资源退休，再执行原 Bullet 移除。

相同测试验证旧查询与旧悬挂失效，重新绑定后的树继续步进。另两项验证刚体锚点移除后
旧捕获退休、其他物体继续自由落体并可建立新捕获，以及世界销毁时恢复原材料形状并
关闭查询和悬挂。Linux 双精度 `articulationPrecisionTest` 为 41/41，零失败、零跳过。
`libbulletjme.so` SHA-256
`61289bfc852b731cec147741d4e7a467217fb614411ea261fc4e69c3a29cf609`。
Minecraft `PhysicsLevel` 的多体安装、区块卸载和世界重建仍待集成。

## 2026-11-19 限力悬挂储能与相切盒

保留原 `articulation_saturated_60`。同一 1000 N 输入复现全局增能 634.39392482 J、
原储能加做功差 310.32114814 J。用 `SPARK_ARTICULATION_SPRING_TRACE=1` 从
`articulation_precision spring 60 saturated` 导出 120 个原物理步的位姿、速度、行冲量和能量。
逐步复算表明实际行冲量等于步末位移和速度决定的截断力。弹性力上限无法对应继续
无界增长的二次储能。将装配实际位移、冲量与有界储能独立复算后，启动第 10 步仍增能
2.911854619 J。物体位移与步末速度的积分差小于 6e−17 m，排除 split 位移。

盒顶与板底相切时，裁切深度的减法顺序产生舍入级负深度，接触被丢弃。
相邻负载盒的分离轴测试也把舍入级正间距当成确定分离。原首两步先出现 2.725 mm
底面穿入，再出现 5.995 mm 轮端穿入。后续位置误差项进入实际法向速度，
在悬挂已触限时用向上速度抬升重物。候选用坐标、半尺寸和 double 舍入尺度
识别两处数值边界，保留原有符号间距和原求解行。

`articulation_bounded_spring_60` 以同一初态、限力和时间步加载修正后的盒碰撞。
全 120 步检查原 1 J 限值，单步最大约 1.393e−7 J，全局为零，法向最大穿入
1.827e−10 m，力律误差为零，储能加离散外功的最大差 7.106e−15 J。
实测支撑和行程上限同时通过。启用相切盒修复并保留历史二次储能时仍能复现
601.820888771 J 的诊断增量。原始失败与候选各自保留。

`articulationPrecisionTest` 独立验证凸盒相切首步及 5 mm 正间隙、两个伸缩方向的
饱和与未饱和弹簧、实际冲量与位移和 `storedElasticEnergy()`，Linux 双精度 JNI
38/38，零跳过。SHA-256 `a7f2ecfcdce48afa8ab40b79439e139ca46e49afba785e87a1bdc9a44376e3ac`。

## 2026-11-19 双悬挂带载移动副交接

`articulation_material_fold_island_install_60` 沿用
`articulation_material_fold_island_transfer_60` 的两端镜像、两种牵引方向、
从支撑近边之前开始的输入和独立轮端方程。原先阶段副本通过，正常世界却一次性在步初
装配接触与悬挂。全步 1.26043727523 N·s 由单板承担。
向外越界 42.793 µm，向内步末速度为零，未重新展开到原解的 0.260296 mm。

普通入口按整世界的一棵树及一条移动副判定，跳过了阶段方案。原生装配还使用了
无材料归属接口的普通复合盒。换用 JNI 同一材料复合形状后，在原定姿分载、截面、
阶段运动的 28 条输出中，全部数值及断言结果逐行一致。提交过程中按
约束的类型映射反作用。Bullet 一维关节马达的两端均指向同树，实际只有第一端
雅可比非零。旧试算把它识别为点捕获并读取一个不存在的行。JNI 复验还发现一个
复合形状与空形状的持久流形有零个点。岛检查按接触点判定，保留对额外有效接触的拒绝。

两端镜像均执行 1 N·s 限位拒绝、原状态重试及次步承载。原生拒绝对照的 114 项数值
含凸包、AABB、流形、两树位置速度、约束反力和运动支撑状态，逐项相同且未发布接触。
向内首步的短段长 0.260296 mm，短、长段支撑分别为 0.397653、0.784832 N·s。
向外首步短段归零，次步由长段承载 1.513295 N·s。首步仍使用原 20 或 14 次更新，
原阶段逐轮位置、动量、做功和材料面分载断言保留。第二步从实际位姿、速度开始，
由逐轮隐式方程独立复算弹簧与捕获反力，接触历史复算导轨载荷及折点动量。

实际 60 Hz、单子步、20 次迭代。定向原生材料与捕获 27/27，Linux 双精度 JNI 32/32，
0 失败、0 跳过。`libbulletjme.so` SHA-256
`059d419688350866f8c8dd14b726a9589a5db52a1ccf91c1cbf0528f9dbdf7ca`，
`libarticulation_api.so` SHA-256
`82c28b3a176d46733a5da08eb4ded13c09ed5b0616346e05781c7d3ef0f11972`。
浮动基座、一般三维接触形状、Level 生命周期和实时预算仍待完成。

```sh
ctest --test-dir build/articulation-dp -V -R '^articulation_(material_|capture_.*60$)'
./gradlew --offline articulationPrecisionTest \
  -ParticulationBulletLibrary=build/articulation-dp/libbulletjme.so \
  -ParticulationRowsLibrary=build/articulation-dp/libarticulation_rows.so \
  -ParticulationStateLibrary=build/articulation-dp/libarticulation_state.so \
  -ParticulationApiLibrary=build/articulation-dp/libarticulation_api.so
```

### 已承载接触、碰撞过滤与坐标系复验

以实际物理步预热短板，法向冲量 1 N·s。随后使用原两端与两种牵引方向进入移动副限位。
原入口以旧流形的已存冲量为由拒绝收拢。阶段试算已接管支撑接触的整步冲量，提交时
只退役这对支撑接触的旧见证点。步前拒绝保留原接触缓存。原未参与交接的带载收拢
拒绝仍由原生回归覆盖。碰撞过滤对照给支撑加入两个板载体的忽略列表。原副本收到
原生世界未接纳的 20 个接触样本，导轨竖速为零。接通源世界的碰撞过滤后，四组
均得到空接触历史、−1/6 m/s 的竖直速度及独立计算的 7.5 N·s 限位冲量。

在原输入之外加入平移 (32, 0, −64) m 及绕竖轴旋转 37° 的刚性变换。
世界轴约束曾使第一组平移输入直接拒绝。改用移动副坐标后，偏航输入暴露三处数值问题。
短板材料见证点越界 1.1935e−14 m，小于端点及见证点双精度坐标的投影间距
1.4227e−14 m。材料反解按端面梯度传播坐标舍入量。面积积分原先把裁切顶点加回
世界原点再相减，法向合量变为 0.99999999999990874 N·s，超出原求和误差预算。
分布摩擦改用裁切原点的相对坐标，合力检查使用原门。共享端面判定原先用世界端点
相减后归一化，短段相对方向误差 5.52e−14，超过原角度判据 2.84e−14，
把内端面当成轴向障碍。改在多体基座坐标计算相对方向，原真实外端碰撞仍传力。
带悬挂偏航另有 2⁻⁵⁶ m/s 的叉积舍入残差，按速度和轴长度的乘积传播舍入量。

固定导轨及两只独立悬挂的对照均通过。在原位、平移、偏航各场景实际读回折点位姿、
速度及两板法向载荷，使用 1e−12 m、1e−10 m/s 和 1e−10 N·s 比对。
定向原生 27/27，双精度 JNI 36/36，零跳过。Linux `libbulletjme.so` SHA-256
`3f4d7e00373f95f6df91b06fba8aacb886be267a86bd21bdd3ad8ccc5585f27f`，
API 库同上一节。双悬挂夹具仍是固定基座和共面平动。

Java 材料二维斜向滑移及悬挂/有限捕获/接地共同求解回归 16/16，原生材料 8/8。原始方向错误、静态锚点崩溃和复验见 `SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

2026-11-19。`articulation_material_moving_span_60` 覆盖有载伸缩、预热保留与退役、带载收拢预检拒绝、空段自由再激活及步末凸包边界。材料原生 8/8。实际双精度 `articulationPrecisionTest` 13/13，含新增 `MultiBodyStepsTest` 的真实位移/步长、创建线程和每步回调计数。

隔离的双精度真实材料地面接触用例由 `articulation_material_ground` 提供。运行 `ctest --test-dir build/articulation-dp -R '^articulation_material_ground_' -V`。单步静摩擦与滑移分别使用含预测 12、9 次更新。原输入、原失败、独立动量与反作用审计见 `SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

2026-11-18支撑坐标接续：串行原生接触/事件/冲击/轨迹集合26/29，3个原物理门失败，
0超时、0跳过。Gauss支撑带载拒绝来自负法向力；离线刚性指数后段验证只使用给定的
事件状态，不安装到世界。并行8超时与更早的22项集合分开保留。详见
`SuperbWarfare:docs/physics/records/multibody-contact-event-2026-11-18.md`。

同一原生碰撞交接的隔离 C++ 指数后段已经自行完成非线性更新，计入前段共19次。
`articulation_capture_inverse_contracts`、`articulation_polynomial_exponential_contracts`、
`articulation_hermite_path_contracts` 3/3。独立 `audit_capture_exponential_native.py`
验证同一轨迹的算子、做功、动量和连续角反力。原生世界带载失败仍保留；没有安装新候选。

同进程 `articulation_support_exponential_detached_60` 随后用原带载初态完成原生前段、冲量
和指数后段，合计18次更新；原生整步收支及固定面连续反力证书和独立复算均通过，后段
原生角反力下界243.26N。设置 `-DARTICULATION_ENABLE_PYTHON_AUDITS=ON` 注册独立复算；
`articulation_validated_reaction_contracts` 的解析对照无需Python。相关定向9/9，未走Bullet
安装；原世界矩阵26/29及其三项物理失败保留。

后续隔离双精度 Bullet `articulation_common_bullet_*_60` 已验证原五体带载事件的实际安装、
原Gauss物理拒绝、指数候选的收敛后限力拒绝及重试、同固定面持续承载到第12步，仍保持
实际60Hz单步和每步最多20次更新。与固定面证书及同进程独立回放的定向集合6/6；持续
承载用例14.20s，保留原迭代第9步失败及未缓存 Anderson 的60s超时，不代表实时或释放、
重碰、三维、生产验收。

双精度 `articulation_support_exponential_release_rejection_60` 校验失压区间包含两体解析零点，
并要求拒绝前后状态及观测相同。`articulation_support_exponential_release_trace_60` 是明确不安装的
提前交接负例：同一步3次更新、步末和收支吻合解析对照，但撤去正反力后两角初始加速度均
向内。零点收紧和偏心剩余承载证据不替代释放相容性。定向9/9和旧候选22/27彼此独立。

`articulation_capture_single_corner_contracts` 双精度检查给定保留角的坐标往返、保留角高度和
速度、单位载荷惯性响应及独立笛卡尔加速度。原反向倾角保留为穿入负例；固定面的连续反力
证书不适用于单角坐标。镜像候选与原固定面、实际Bullet定向回归11/11，不构成可安装的释放。

`articulation_single_corner_continuation_60` 核对偏心两体保存流的第二次失压、斜率及同一窗口内
另一角的间隙。`articulation_single_corner_handoff_exact_60` 对保存的双精度值用精确分数复算，
锁定首次交接的向内加速度负例。两项和实际 Bullet、固定面定向集合共 13/13。
第二次失压还核对整段过零窗口内的无阻尼自由场间隙三阶导数及独立笛卡尔中点读数。
`articulation_support_release_oracle_60` 现覆盖偏心两体从精确零反力根进入单角承载、第二次失压
及自由分离到步末的连续区间证明。首次交接舍入负例由 `articulation_single_corner_handoff_exact_60` 独立保留。

2026-11-18共同质心接触/单次法向事件局部集合22项20通过/2失败，包含实际Bullet
world/loaded/supported/rejection四项、原落地及初始接触入射。原预测提前反弹和新增
整体自由落体的带载事件做功9.15e-4J失败均保留；独立同轨迹线积分已确认缺陷，
收敛状态未提交。详见`SuperbWarfare:docs/physics/records/multibody-contact-event-2026-11-18.md`。

2026-11-18再接续director Gauss平滑捕获与实际Bullet适配，原静载/能量/动量局部改善；
完整新增集合16/24通过、8失败、0跳过，保留接触过渡、Gauss受限端点与Radau守恒失败。
共同forest/捕获扩展后24/34通过、10失败；同点捕获的两差动位移门仍失败，独立拓扑响应
解释其范围。实际JNI完整12/12，含冷缓存FK写入缺陷的原输入回归；修复后warm/cold各
164个活动树分量变化0，随后一步动力学与未查询对照相同。没有完整worker性能通过。
受限滑动树改为约化坐标，阻尼/无阻尼/实际Bullet3项与独立Hamiltonian梯度检查通过；
这不构成统一捕获/接触、3D、生产或性能完成。详见
`SuperbWarfare:docs/physics/records/multibody-director-reduced-2026-11-18.md`。

2026-11-18接续：求解模块整理后284条根因记录及262条原CTest数值输出完全一致；重新
构建的相关矩阵仍41/64、23失败、0跳过。显式活动接触求导17项16通过/1失败，中点静载
0.487653378804Ns仍失败；后向角动量缺陷和步末阻尼正功保持开放。
新增[双精度多体API](ARTICULATION_API.md)及实际JNI定义/运动学/同树响应/生命周期测试，
7/7通过，其中1项仅保留旧Float非单位姿态负例。相同几何单位姿态修复后虚功误差约
9e-16，原输入约2.71e-7失败；原断言保留。纯材料几何/功/力矩测试3/3通过。
同版完整独立JNI11/11通过（含上述1项旧Float负例），既有60Hz重力/行写回/混合承载/摩擦
回归保持；未执行historical-240hz标签用例。
该切片不含共同世界非线性积分器、变形碰撞或生产Level迁移。完整证据见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`；
下一修复合同见[NONLINEAR_STEP_CONTRACT](NONLINEAR_STEP_CONTRACT.md)。

2026-11-18新增只读根因诊断及独立Decimal分析，整理场景/审计职责并加本地格式规则。
284条诊断记录整理前后数值完全一致，五个冻结求解/测试/CMake源未改。独立推导解释
中点静载、后向角动量和步末阻尼正功；径向不连续与接触速度交替已复现，物理失败仍保留。
复现与范围见[`ROOT_CAUSE_DIAGNOSTICS.md`](../src/test/native/articulation/ROOT_CAUSE_DIAGNOSTICS.md)。
这是诊断检查通过，不是候选物理通过；本轮未重跑历史41/64矩阵或更改公开API/生产资源。

2026-11-17再接续新增`implicit_planar.h`/`implicit_bullet_world.h`及独立可执行候选。
后向整步导数和中点/Cayley实际Bullet承载连接约.006–.009mm、无正增能；前者角动量
缺陷1.138e-5，后者原静载启动支撑误差.488Ns仍失败。无阻尼守恒、真实阻尼力偶、解析
本构/平衡和实际拒绝回滚分别验证；径向耗散/步末阻尼候选保持失败，不拼接成绩。
新目标和复现命令见`src/test/native/articulation/PLANAR_PROBE.md`，完整证据见
`SuperbWarfare:docs/physics/records/multibody-discrete-momentum-2026-11-17.md`。
这是限定无摩擦平面夹具的共同求解适配，没有接入生产、三维受限悬挂或真实变长履带。

2026-11-17接续新增`finite_capture.h`、`material_surface_map.h`和
`material_point_constraint.h`，均为隔离探针，不改变公开API/生产native。
8项惯性、本构/独立耗散、零秩反作用、材料导数/实际共同解、零长框架/空形状检查通过；
相关原生19/27、8失败、0跳过，基础/串联16/22和解析步3/5分别判断。
新增两项有限捕获承载严重增能保持失败；小速度残差不证明有限步末几何安全。
运行`ctest --test-dir build/articulation-dp -R '^articulation_(planar_|capture_|material_)' --output-on-failure`。
证据见`SuperbWarfare:docs/physics/records/multibody-capture-material-2026-11-17.md`。
以下首批及更早成绩保留为历史。

2026-11-17新增`planar_probe.cpp`与隔离目标`articulation_planar_stock`、
`articulation_planar_only`、`articulation_planar_probe`，分别为原版、仅平面修补和含混合
外力RHS修补候选。CMake固定校验btMultiBody.cpp/btMultiBodyConstraint.cpp SHA后在build
生成带修改标记的副本，只链接实验可执行文件，不改固定源码或生产/JNI资源。
反向平面轴NaN与角向Jacobian漏力矩已实测失败；修补候选有限差分、独立质量矩阵/ABA、
实际冲量/能量及同树/跨树/普通体无重力共同世界通过。真实承载的大转动闭合仍失败，
不能声称M1或全套通过。运行`ctest --test-dir build/articulation-dp -R articulation_planar
--output-on-failure`，原版负例用`articulation_planar_stock basis`、`kinematics`单独重放。
完整证据与SBW模型审计见`SuperbWarfare:docs/physics/records/multibody-cube-planar-2026-11-17.md`。
最小混合承载`planar_only external`未修补时13.625mm间隙/133.66J增能失败；
`planar_probe external`间隙3.79e-17m、增能1.83e-13J、总支撑10300.5Ns通过。
该修补仍只在隔离可执行文件，不代表生产API或真实变形履带已接线。
最终同版平面定向6/8、2失败、0跳过；偏心混合外力/力矩解析回归速度误差8.94e-19，
未修补对照.008258m/s失败。两项大转动承载连接76.89/10.30mm仍超原5mm门。
随后新增独立解析平面步候选3/5、串联坐标对照1/3，总10/16、6失败、0跳过。
解析步的带额外基体捕获诊断连接7.08e-16m但增能34.8727J，仍失败；未用它替代原装配。
串联坐标保持每物理体一个盒，两个massless无碰撞载体只作坐标对照，不进入生产结构。
运行方式与逐候选范围见`src/test/native/articulation/PLANAR_PROBE.md`。

2026-11-16用户决定后续只做实际60Hz单子步、20次迭代。独立articulation CTest仅注册
60Hz用例，原生默认入口也只运行60Hz；articulationPrecisionTest排除historical-240hz标签。
240Hz源码用例与历史失败保留，不再自动运行，测试数量变化是范围收敛，不是修复旧失败。
v408完整60Hz2700/2700、原能量/摩擦/安装响应/结构/销毁通过，耗123.447s仍超默认60s。

2026-11-16新增独立`src/test/native/articulation`：同精度完整Bullet/Libbulletjme JNI及
现有材料行扩展、真实状态探针，未进入main资源。配置`LIBBULLETJME_SOURCE`为固定源码，
`ARTICULATION_BUILD_JNI=ON`，Release构建后ctest；`articulationPrecisionTest`指定
`articulationBulletLibrary`、`articulationRowsLibrary`、`articulationStateLibrary`三项路径。
独立JVM包含240/60Hz真实积分及线/角约束写回4项，保留.001J门和float读回负例。
原生夹具覆盖同树交叉项、实际点导数/虚功及浮动树/材料刚体同世界捕获与拆卸重建。
v201原生通过、v200 JNI4/4；v199单精度原生55/55、普通185/185。v203主接口
double定向8项通过，完整SBW双精度定向回归进行中，不代表生产车型验收。

独立多体测试现含预测行程、隐式弹簧、限力、真实材料体/轮/地面接触，以及16轮/12滑块/
24材料体55吨规模。共同法向求解保留同树交叉项与所有原始互补行；相关矩阵可用
`articulation_precision replay <matrix>`独立重放。JNI更换求解器必须使用
`setMultiBodyConstraintSolver`，同时更新多体岛回调；计数必须非零。v247 JNI6/6通过。
规模夹具静载通过，但1500Ns独立脉冲增能29.35/18.35J失败；预测接触实验仍10.74J失败。
超低总力限弹簧的原线性势能也仍失败。原生ctest保留这些失败，未标为全矩阵通过；
实验头文件和JNI世界不进入main资源，不作为完整变形履带、性能或驾驶通过依据。

共同粘着候选默认关闭，用`SPARK_ARTICULATION_STICKING=1`显式选择。候选冲量使用
完整重正交的秩揭示基底、所有方程的Householder最小二乘和最小范数初值，并逐行验证
原1e-8速度残差及真实二维圆盘后安装。实际拒绝矩阵可用`replay-distribution`重放。
两份矩阵及相关/略不相容双支撑回归通过；十六步窗口320/320接受仍不等于完整通过。
v293较长60Hz诊断完成2700/2700接受、穿入5.295e-9m、独立悬挂响应18.368mm、固定轮
平移0、静载与1500Ns脉冲增能0；但2.25秒模拟耗239.433秒，不能取代默认ctest60s门。
此成绩仅该候选及通用夹具；真实变形履带、滑动和生产世界集成仍待验证。

v310连续矩阵/逐行分解及显式Dantzig首候选后，60Hz完整2700/2700、原能量门和安装后
速度残差9.977e-9m/s通过，耗87.549秒仍超默认60秒门。v303240Hz完整运行480秒超时且
有物理拒绝，不能合并成双频率通过。混合轮面摩擦短脉冲两频率原能量门、轮面反作用
及安装后残差通过；v306仅板端脉冲未带动60Hz轮面摩擦的负例保留。新小矩阵8/11，
原stock接触及两低力限能量失败未跳过。Dantzig只是显式候选入口，仍需全部原方程与
最终圆盘/真实安装响应验收；生产资源与频率保持。

实际Java MultiBodySpace JNI现8/8，包括轮面切向短脉冲、原1J能量、安装后速度残差、
重复挂接拒绝、退出后操作拒绝、重新挂接不复活退休句柄及恢复世界。会话句柄为单调ID，
测试辅助不会把已退休Session地址再次当成活句柄。v311完整240Hz静载至第470步9420/9420
接受，但悬挂脉冲仍分配拒绝并420秒超时；冻结569行/144圆盘可离线重放，未宣称完整通过。
分离/承载切换现在重新启用或关闭切向行；该修正并未解决全部滑动和脉冲失败。

双向切向重激活因完整60Hz回归失败，现仅`SPARK_ARTICULATION_REACTIVATE`显式诊断。
准确恢复原顺序后v340/v341完整60Hz2700/2700通过，仍约98–99秒。共同求解显式使用
双摩擦方向并逐接触检查两个切向行的法向归属及完整覆盖；调用方单方向配置的实际轮面
摩擦回归两频率通过，调用方配置不改变。Bullet多体世界原本已启用双方向，因此此前
怀疑旧矩阵因单方向错配失效已撤销。小原生8/11、JNI8/8，原三项失败保持。
独立增量锥诊断可使原569行/144圆盘脉冲矩阵达到7.60e-10m/s；给定离线候选的原生
分配重放6.398e-9、圆盘0仅验证接受器，不属于原生自动求解或真实世界通过。

v363隔离原生屏障候选从原失败冲量自行求解569行/144圆盘，最终原固定点8.703e-9m/s，
原法向互补、精确边界和真实圆盘复核通过。仅`SPARK_ARTICULATION_CONE_FALLBACK`显式
世界后备入口；`SPARK_ARTICULATION_FORCE_CONE`用于小夹具证明实际安装与同子步复核复用。
v368小原生11/14，原stock与两低力限失败保留；强制锥世界两频率2381/2381、9581/9581
接受，锥119/119、479/479，安装残差9.941e-9/9.996e-9、原能量门通过，JNI8/8。
v368冻结版本60/240Hz原验收器全接受2700/2700、10800/10800，能量/结构通过，耗
135.895/408.887s；锥入口0次。该验收器不能排除重承载切向锁零缺陷，v372起全部候选
统一检查最终法向下的完整Coulomb固定点，旧计数不代表新增门通过。v371修正夹具步长
为双精度1/hz，60Hz第76步1519/1520失败；v373显式锥后备覆盖早期代数拒绝，验证中。
真实变形履带/性能仍未通过，不进入生产资源。数值屏障与主元下限只
作用于候选Newton方向，最终物理矩阵、边界和1e-8验收值保持。

v378新569行/144圆盘冻结系统原生仍超时；独立最小范数复核可得到最大628.5Ns而非
约2.64e7Ns的抵消冲量。v394将全原方程5e-9速度slab与精确边界/真实圆盘的候选精修
加入`SPARK_ARTICULATION_CONE_REFINE`，配合显式`CONE_DIRECT`及`CONE_LOAD_BIAS`
（完整变量前缀均`SPARK_ARTICULATION_`）从原输入自动求解新系统8.012e-9m/s通过。
旧脉冲矩阵同路径5.000e-9通过。活动判断和slab只作用候选，最后验证原互补方程和
完整Coulomb固定点，不移除任何原验收行。v395小原生11/14、JNI8/8，完整60Hz第90步
1820/1820但180s超时，不能记完整通过；原stock接触和两限力储能失败保持。


2026-11-15工作树v193：原生55/55、普通185/185、build/publishToMavenLocal通过。
新增已安装凸体点球分离查询：旋转compound、真实斜切面/顶点圆角、.4mm薄段的内部
最近端面、3/9/15mm分离、margin、空形状、owner退出与实时形状替换。v185薄段符号
负例及v186编译失败保留在下游记录。v190最小负例证实stock split穿透恢复可在零
物理速度下单独移动被捕获刚体3mm；v191修正恢复目标到完整法向冲量求解，v192新增
第三端面来源体反作用和未准入接触保持stock范围检查。v191打包仍为旧扩展，v193修正
暂存资源与原生重建任务的顺序，产物/本地Maven/Forge映射内容与新建扩展一致。
下游按距离直接退休支撑仍失败并已撤回；带载几何、自由落体积分和性能仍开放，详见
`SuperbWarfare:docs/physics/records/installed-support-recovery-2026-11-15.md`。

v194补充保留顶点chart检查及非均匀缩放，55/55和185/185通过；SBW v385真实Level
6/7，静载在2.954秒因裁切无有限体积隔离，未完成承载观察。穿透恢复候选因此撤回
生产，只在实验MultiBodyRows保留显式开关，默认为关闭且无生产启用接口；v195恢复
默认路径后原生55/55、普通185/185和本地构建发布通过，SBW v386同版真实Level7/7及
原客户端编译准备通过，十二轮承载、连接6.22mm；v387同版基本191/195、原四失败、
0跳过，完整子步9.73–15.91ms仍超预算。原生55项中的3项仅为显式实验恢复，生产恢复
缺陷未关闭。v385失败保留。

2026-11-15继续实现耦合二维摩擦：v178/v180/v181/v182原生51/51、普通183/183通过；
共享服务显式启用圆盘，新增旋转切向基底/原生顺序变体、移动端面/对端裁切、柔性行
饱和和真实冲量/做功检查。v183带区间保护Newton求根原生通过，但下游没有可靠性能
收益，已撤回该替换；v184零逆质量保留完整约束响应补充回归通过，原生52/52、普通183/183。
下游此前基本190/194、4失败、0跳过；v184同依赖SBW v372为189/194、5失败、0跳过，
新增反向零摩擦交接8.963651mm超5mm，v373单独复现相同。v371真实Level7/7及客户端
编译准备通过；下游仅张力路径修正后v375基本190/194、4失败、0跳过，v376同版真实
Level7/7及原客户端编译准备通过。带载几何、真实积分精度与实时性能仍未退出，见
`SuperbWarfare:docs/physics/records/surface-velocity-friction-2026-11-15.md`。

2026-11-15工作树v174：原生47/47、发行入口/共享服务6/6、普通测试183/183通过。
新增已提交变形表面速度查询，独立几何差分覆盖移动端面、共享转动来源、对端裁切、
正负长度和零长再展开；多owner查询覆盖pending隔离及另一owner退出后的体序重排。
速度与接触反作用共用映射；同一表面查询不扫描全世界。下游SBW新依赖复核进行中，
历史自由落体、无接触积分及材料摩擦交接失败不能由这些通过替代。

2026-11-15工作树v169：原生44/44，发行Java/JNI入口与WorldConstraintRows共享服务5/5。
覆盖有限冲量/单向行程、饱和弹簧的真实地面支撑、跨机构接触/动量/做功、候选拒绝恢复和
任一关闭顺序。限位反作用RHS批量计算保留每列原顺序。底层单会话保护保留；世界服务合并
独立机构映射。SBW安装中断补充检查通过，v348静态载荷2轮无支撑失败，v349结构6/6及
原客户端准备通过，原因未明。v350已恢复自由落体做功检查默认执行，明确失败。
最终同依赖SBW v353基本187/188、无跳过，机制/悬挂21/22；真实Level6/6及原客户端
编译准备通过。唯一默认失败为该自由落体做功，未构成完整候选通过。
双车自由落体另一个机构移除后独立做功.00559J超.001J，仍开放；不能用零重力内部约束
审计代替该失败。完整子步超240Hz预算，驾驶未通过。见
`SuperbWarfare:docs/physics/records/suspension-world-service-2026-11-15.md`。

2026-11-15实体准入/地形合并工作树：地形22/22、真实Level基础19/19通过并本地发布；
SBW同依赖地形18/18、实际99A结构承载6/6和原客户端编译准备通过。普通实体无代理/调度，
owner与attach准入拒绝得到验证；完整/局部方块跨区段精确并集、同几何body复用、孔洞、
失败回滚、编辑/缓存淘汰及1000kg接缝承载通过。未改v162原生库，未重复原生求解器回归。
补充严格原生对比曾遇默认SubSimplex射线1.261mm尺寸相关近似误差，保留失败记录；改用
GJK对比后原命中位置/法线/扫掠断言通过，生产查询标志保持不变。原始几何并集严格相同，
不承诺单精度近似查询逐位相同。用户实际驾驶与完整吞吐未通过。详见
`SuperbWarfare:docs/physics/records/entity-terrain-merge-2026-11-15.md`。

2026-11-15工作树v162：原生41/41、发行入口/大块回退3/3、backlog3/3通过并本地发布。
新增静态世界点共同切面的真实接触反作用检查；numeric LDL每步重算、完整fill、原回退和
逐项投影反作用保留。上三角数值更新、临时存储复用不改变主元/运算顺序。下游纵向截面
放宽候选在强斜交插入顺序变体发生失控，已撤销，原三维.2门保持。新共同材料切面候选
8种插入顺序带载与原交接/退出定向检查通过；完整基本检查与用户驾驶仍以SBW记录为准。
完整物理子步仍超240Hz预算，性能未通过。见
`SuperbWarfare:docs/physics/records/ztz-99a-latency-chart-2026-11-14.md`。

更新时间：2026-10-22

2026-11-10 runtime candidate: `NativeConstraintRowsTest`2/2 passes the shipped Java/JNI
names and packaged extraction, exact short hull boundary, duplicate-world admission rollback,
and restoration/reinstallation of the original solver. The first publication attempt v129
failed a sourcesJar task dependency; v130 corrects it and publishes locally. No user package
or Windows runtime has been validated. SBW v235 production mechanism2/3 is retained as a
failed candidate. v236 corrects the capture reaction using actual material directions and
passes3/3; v238 adds the original energy/work/impulse gates and still passes3/3 plus5/5 geometry.
v237 actual entity static load/lifecycle passes6/6, including twelve wheel contacts,3.126mm
closure and zero direct wheel/terrain support. No driving or aiming is exercised.
See `SuperbWarfare:docs/physics/records/contact-rework-2026-11-09.md`.
v131 contiguous per-body coefficients preserves the exact multiply/add order:39/39 native
(old38 plus the experimental shared-world lifecycle), SBW v233 dual-side1/1 with identical
frozen metrics. Setup+iteration still averages about42.8ms/substep; real-time performance
is not accepted. Multi-owner development is paused at the user's single-vehicle priority.
v132 contiguous double lanes passes39/39+2/2 with a37.36ms dual fixture; v133 sparse row terms
and exact cached inverse-inertia products passes39/39+2/2 and v241 dual1/1 with identical
frozen dual metrics,24.65ms/substep. Moving-terrain trajectories need not be bit-identical.
Reducing the production mechanism fixture to10iterations passes3/3 but approaches+1J on
flat ground; no production iteration setting has been changed from60.

2026-11-10 verification review: repeated full native regressions on every small optimization
are reduced to affected cases during development and one complete run on the frozen candidate.
Do not run Gradle concurrently into one checkout's build directory; profile serially. Fixed
absolute energy and impulse/work audit bounds from small fixtures need a documented scaling
and measurement review before being used as full-vehicle release gates. No bound or assertion
was changed, and historical failures remain failures. SBW v245 loaded corner activation adds
10.245818J of modeled storage; that alone does not establish visible bounce causality.
v246 component diagnostics failed during Gradle cache packing before tests; no component
results exist. v135 native39/39 and API2/2, SBW v247 static production loads2/2; actual loaded
switching and real-time acceptance remain open.

2026-11-14 focused continuation: v136 adds runtime AVX2/default dispatch with separate
multiply/add rounding, v137 uses consecutive nonzero elimination ranges, v138 skips exact-zero
projected contact increments, v139 explicitly packs six independent wrench components. Native
affected checks pass7/7 (MultiBodyRowsNativeTest plus origin-chord and strict-zero mesh cycles).
SBW flat runtime metrics remain identical to its serial baseline, setup+iteration observed
10.57ms ->8.10ms/substep at20test iterations; production remains60 and is not real-time yet.
No new local Maven publication or complete native regression is claimed. Full production
corner handoff remains failed: SBW v264 retains original bounds, zero positive energy gain
and.924mm sampled native boundary change, but7.608mm target error. Its material-local pivots
use the existing outer/moving-station/cap API with their actual torque arms; no Core API
semantics or acceptance threshold changed. Historical failures remain in the downstream ledger.

Later focused results are separate candidates: SBW v278 forward/reverse corner exits pass2/2
after bounded material path accounting and same-substep final tangent/edge reconciliation.
v279 current production mechanism/geometry12/13, with one legacy float work report failure
(.001037307J); independent material-state/row-impulse work is below.001J in every measured
case. v143 exposes solved contact impulses; v144 adds a read-only double work report while
preserving the legacy float output, and packaged bridge/lifecycle checks pass2/2 for each.
SBW v280 reverse handoff passes with precise work.000554736J and independent.000534678J.
v144 was published locally. Full basic downstream regression is pending;60iterations remains
over the240Hz budget. Candidate v145 composed contact-wrench cache fails1of7affected native
checks (origin-chord zero cycle phase gain7.82598J) and is reverted to v144 source; it was
not locally published. Do not combine the cached candidate with production acceptance.

SBW v281 completes its frozen basic script on packaged v144:166unit/native checks across24
suites and6structure/static GameTests pass, including runtime reset follow-up and failed-create
rollback. Actual99A twelve road wheels carry positive wheel/belt contact load;3.10261mm
closure, zero geometric penetration/direct wheel-terrain impulse,960resolved feedback samples.
No entity driving/operation or long soak was run. This freezes basic structure only;single-car
60iteration timing remains over budget, and lower-iteration checks are test-only pending evidence.

Later single-car candidate v154 retains the single projected normal pass and full-rank sparse
LDL with rank-revealing fallback. Numeric factors are rebuilt each solve; only elimination
order is reused. Finite bounds are checked on the actually bounded rows. Equality-block
impulses are applied as a simultaneous wrench on the sparse branch; projected-contact
reactions retain the original per-term arithmetic. Composed-contact caches v145 and v152
were both rejected and removed (v152 reverse exit1.039435J at20iterations).
v153/v154 complete experimental native regression39/39;v154 packaged bridge3/3, including
a72-row coupled ring through row reordering and transition from compliant SPD to dependent
rigid rows, with equation residual/momentum/work checks. Corrected the test's blockStats
fallback index from2(projected contacts)to1 and reran3/3. Local154published.
SBW v290 production mechanism20iterations9/9 retains all original assertions and the v286
reported physics outputs. Isolated setup+iteration4.90–5.61ms/substep,finish additional.18–.23ms,
still over4.166667ms before downstream/collision overhead. SBW now configures20iterations
at240Hz;actual-entity follow-up pending. Windows adapter is not built: stock Libbulletjme
Windows uses MSVC C++ ABI, not the downloaded LLVM-MinGW toolchain's object ABI.

SBW v292 actual structure/static follow-up6/6 and data audit17/17 pass on packaged154at20
production iterations. Duplicate runtime admission leaves no body/joint residue and preserves
the live owner;close releases admission for a replacement. Actual12road-wheel contacts carry
the load,3.182962mmclosure,zero geometric penetration/direct wheel-ground impulse,960feedback
samples. Complete mass55000.000977kg;authored turret655.704kg with finite inertia,active holding
servo and.007682mmcapture. No separate authored barrel collider exists on this99A. Driving,
operational turret aiming and Windows execution remain user/platform follow-ups.

## 2026-11-09 substep stamp

`PhysicsSubstepClockTest` (3), `PhysicsStepBacklogTest` (2), and `ContactSolverNativeTest` (2)
passed against `1.20.1-1.4.8-substep-stamp`, zero failures/errors/skips. The command was
`./gradlew test --tests '*PhysicsSubstepClockTest' --tests '*PhysicsStepBacklogTest' --tests '*ContactSolverNativeTest' publishToMavenLocal --offline --no-daemon --max-workers=4 --console=plain -Dnet.minecraftforge.gradle.check.certs=false`.
The first attempt put test options after the publication task and failed argument parsing; no tests ran there.
Substep ids are distinct within the same 60 Hz tick, simulation time survives subdivision/epoch changes,
and backlog remains conserved. This is a focused run, not a rerun of the historical full suite below.
Downstream SBW basic structure and user driving acceptance remain separate.

`runGameTestServer` subsequently passed all 18 required tests. Solver-contract GameTests
now assert native solve identities across Pre/Post, conceived/resolved/opposite reaction
snapshots, subdivision order, and continuous accumulated simulation time.

The opt-in `nativeExtensionTest` v4 passed four tests on the unchanged bundled Linux
SpMtRelease native world. Test-only JNI bridges the candidate continuous moving-endpoint
row into that world; it is not distributed. v1-v3 energy assertion failures and the refined
floating-point oracle remain documented in `src/test/native/moving-endpoint/README.md`.
Kinetic energy is checked against measured reaction work, and coordinate-dependent ULP/dt
error bounds do not alter downstream vehicle acceptance. Loaded span/zero-skin experiments
are separate from these four primitive tests. v5 passed a collinear loaded zero-length
transition fixture. v6 passed six tests across two suites including a negative control that
**rejects** a bent pivot-only jump: 146.532 mm installed gap, 53.054 mm after one solve,
and about 1218 J mechanical energy gain. This is a detected failure, not handoff acceptance.
See the experiment README for all measured gaps and limits.

JNI v7/v8 extended the opt-in experiment with generic multi-body velocity rows in an actual
`PhysicsSoftSpace`, restoring its original solver on close. v8 passed **9 tests / 3 suites**,
including a frame-torque and plate-lever-arm check (1.070 μJ work error, 2.306e-6 kg·m²/s
angular momentum error), a four-body tangent-reaction check (0.0894 μJ work error), and
1000 kg real ground contact support (20208.6 N·s over two seconds, row error 0.0000857 mm).
This replaces the solver only in the test world; it is not a shipped solver/API or full
production PhysicsLevel validation. Multiple simultaneous sessions, non-unit factors,
soft-body coupling, downstream changing geometry and Windows remain unvalidated.

2026-11-10: opt-in JNI v9-v20 zero-half reactivation results are recorded in the experiment
README, including compilation failures and rejected energy candidates. v19 passed 14 checks
across three suites for one installed-boundary-preserving loaded split, but latest v20's repeated
strict-zero transitions passed **13/14**: a later expansion gained **10.081 J**, over the unchanged
+1 J span gate. The failing acceptance test remains in `nativeExtensionTest`; ordinary production
tests and published native binaries do not include this experimental solver. Historical v16's
12 passes covered final energy only; added transient gates exposed the failure and prevent
that result from being interpreted as stable handoff acceptance. No production API changed.

v21-v24 added the missing unsupported straight-surface row and tracked a box-floor contact
loss without shape changes. Latest v24 passed **14/15**: the downstream-style triangle-floor
strict-zero roundtrip passed (+0.113370 J maximum phase gain, 67.31 N·s peak normal impulse)
while box-floor contact loss still failed its unchanged 83.39 N·s gate. Keep this distinction
when running the opt-in suite; the overall experiment is not green and bent corner handoff
and full production-world validation remain open.

Latest JNI v25 passed **15/15 across three suites** after fixing the exact installed-surface
direction derivatives. Box/mesh repeated zero phases both retain the original 80-iteration,
+1 J and twice-static-step impulse gates: maximum phase gain 0.003912/0.023308 J and normal
impulse 55.675/44.149 N·s. SBW opt-in v105 additionally passed one loaded coplanar plateau
exit with solved endpoint checks. Earlier v20-v24 failures remain historical; changing-slope
bent handoffs, full moving-length/contact Jacobians and production integration remain open.

JNI v29-v31 expanded the opt-in experiment to **17 passing checks across four suites**:
native extending/clipped contact-point derivatives are independently finite-differenced
(worst error 0.000524), and real mapped normal/two-direction-friction impulses account for
body momentum and midpoint work (1.584e-7 kg·m/s and 1.032e-7 J). A per-solve work ledger
now exposes external, normal, friction and custom-row contributions before integration.
SBW's different-slope corner-exit fixture still fails physical geometry/energy/impulse gates;
coplanar plateau and repeated zero-half passes do not cover that failure. See the native
experiment README for the suspended 1020 kg fixture and preserved failed-run attribution.

Latest opt-in JNI v38 passes **20/20 across four suites**, including the passive implicit
spring, signed bend gradients, complete width/thickness station shear and exact copied
native hull vertices. Historical v36 Java compilation failure and v37's 19/20 quantized-hull
failure remain recorded. Downstream v132 first passed its single changing-slope suspended
corner-exit fixture (plus coplanar control): target 4.238 mm, step gain 0.24131 J, normal impulse
45.1472 N·s, no block fallback. SBW v133's full audit also passed: penetration 0.442 mm,
installed end-face gap 0.098 mm, 68 actually bent two-half samples and per-step work/reaction
reconciliation. JNI v39-v41 retain 20/20 after adding downstream participant/row hooks,
common-midpoint work and exact hull-face topology. Downstream v136's four-centre dynamic
common-tangent support passed after moving the same spring/damping parameters from explicit
forces to implicit rows. Combined tangent-plus-slope v138-v140 still fails the unchanged
global +1 J gate (1.09991 J); separate basic mechanisms passing does not imply their
combination or vehicle acceptance. The SAT face/triangle candidate v141 failed the mesh-margin
support and install-energy gates. v142 returned to multipoint contact and changed only the
combined test world's contact ERP .2 -> .1: 4/4 mechanisms passed, target 4.267 mm,
penetration 0.871 mm, global/step gain 0.01493/0.44655 J, support impulse 44.7824 N·s.
All 39 block fallbacks occurred during initial settling. Production defaults, complete
dynamic frames, bent-to-unsupported collapse and vehicle acceptance remain open.

Latest opt-in JNI v55 actually executed **25/25 across four suites**. It adds
moving endpoint-source reactions, arbitrary fixed station planes, before-solve
surface/candidate audits, margin-preserving face contacts and deepest accepted
face retention. Regressions cover tilted/yawed local geometry and coplanar mesh
diagonal slivers without false underside contacts. SBW v143 directional zero and
v150 bidirectional release passes remain local evidence: later unified contact
candidates v151-v158 failed, and v159-v160 pass both unyawed/yawed changing-slope
mechanisms while both release cases still fail false backside penetration.
See `src/test/native/moving-endpoint/README.md` and the downstream record for
preserved failures. v47 rebuilt but did not execute tests (UP-TO-DATE); both
opt-in tasks now track the shared library as an input. No production API,
solver default or user driving acceptance is changed by these experiments.

JNI v56 retains **25/25** using actual-gravity potential. Downstream SBW v161
passes the unified local mechanisms (8/8), v162-v163 pass full rigid-frame
covariance and both rotated zero-half releases (9/9 then10/10), and v164 passes
the oblique static-ridge mechanism (11/11). These rotating-gravity controls
establish coordinate covariance only. Production topology/parameters, moving
terrain, native packaging and the user's entity operation tests remain open.

Latest JNI v63 executes27/27: independent fixed outer/fold cuts, material/source
derivatives and native impulse/work checks, plus outer-cut orientation sources.
SBW v16712/12 is the first nonparallel chart-handoff pass; v168-v170 fail the
new rotated impulse case, v17113/13 corrects uninstalled perturbation normals,
and v17214/14 adds chassis-attached outer-cut contact torques. Failed candidates
and test controls that did not reproduce their intended negative case remain
explicit in the detailed README. All original physical limits remain unchanged;
full neighbour joins, zero collapse, terrain motion and production integration
remain separate gates.

JNI v65 passes28/28 after an explicit failed v64 coverage fixture (27/28).
The isolated rotating outer-cut source now touches at the outer endpoint and
measures0.215077N·m·s source angular impulse, zero translational reaction and
4.565e-8J work error. Full-belt zero-length/cut-merging proof remains separate.

JNI v70 passes33/33: finite single convex plates under intersecting cuts,
rotating fold normals, both outer interval half-spaces, actual cap-source
normal/friction/warm-start reactions and work. SBW v173-v176 failures retain
the original5mm gate; v177 passes15/15 including both oblique zero releases,
with boundary below0.71mm and unchanged material state/captures. See the native
experiment README for API sizes, measured errors and unproved integration gates.

JNI v72 passes34/34 with real shared-cut direction reactions on both material
sources (v71 failed33/34 due to a collidable direction-source fixture). SBW
v1793/3 and v18011/11 geometry units cover shared cuts and all guide/road pin
derivatives. The new connected mechanism has not passed: v180 aborts after
construction failure and v1810/1 locates the float-axis validation issue with
clean rollback. Do not attribute leftover v178 XML to the aborted v180 run.

Subsequent connected controls v1851/1 and v1862/2 pass reference-mass three/six
road topology. Full v18719/20 and focused v1880/1 fail rotated reverse impulse
attribution (>0.001N·s). JNI v7334/34 double audit does not resolve that failure;
v74-v76 each33/34 regress the existing box-floor strict-zero support impulse
gate. See the experiment README and SBW evidence ledger for measured limits.

JNI v77/v78 each34/34 restore old zero-half controls; v78 sums simultaneous
block wrenches during the iteration. SBW v19018/20 resolves both rotated
six-road audits (<0.000120N·s), but old plateau/nonparallel handoffs fail
energy/support gates. JNI v7933/34 also fails the original2e-6J basic tangent
work test. The current numerical candidate is not accepted for integration.

JNI v80 also fails33/34 on old box strict-zero support91.7223N·s. v81 restores
34/34 by retaining equality-block-only aggregation and original projected
contact application, mass products and speed sums. The targeted downstream
old handoff/solved-edge checks remain separate from this native result.

SBW v1915/6 restores old handoffs but fails rotated six-road attribution
0.00131024N·s; v192 geometry11/11 passes. JNI v8233/34 projected-contact-only
aggregation regresses box strict-zero support91.7177N·s. No single candidate
currently passes all local and connected controls; integration remains open.

User-requested audit: JNI v83 focused0/1 confirms the box peak91.7177N·s from
eight actual contact rows after one no-contact step. Momentum recovery predicts
91.7179N·s; that same step loses0.477665J, so the peak alone is not evidence of
energy injection. Contact interruption still needs diagnosis and the original
support gate stays failed. solveWork[4] historically mixed linear/angular impulse
norms and must not be reported as a single N·s quantity. Read-only momentumAudit
now separates these dimensions and independently reconstructs material inertia.
JNI v84 focused2/2 verifies these diagnostics against before/after velocities
and cross-checks the original tangent work measurement in double. Current-source
old/new work errors1.06543/1.26391microjoules differ by at most0.198479microjoules;
this does not reclassify v79's different-source3.11434microjoule failure. No solver
application path, production API or acceptance threshold changed in this review.

SBW v193 joined-only4/4 on the same diagnostic library separates rotated forward/
reverse linear0.0000915034/0.000108177N·s and angular0.00000475789/0.00000280752N·m·s
residuals. This v82-path result cannot explain v191's different-path failure or
override the existing box-floor support failure.

SBW v194 isolated v81-application-order reconstruction0/1 reproduces v191's
0.00131024N·s as a linear attribution residual on the590kg chassis, equivalent
to2.22075e-6m/s. Its angular error is only8.38438e-6N·m·s, so correcting mixed
unit labels does not remove this exceedance. Visible-bounce causality remains
unproved. No historical binary/source identity or complete regression is claimed.

JNI v85 isolated v79 precision-path work crosscheck0/1 reproduces the exact
historical3.11434microjoule error; independent double snapshots/dots give
3.25155microjoules, still above2microjoules. The measurement error hypothesis
does not remove this failure. The live solver/library and all thresholds remain
unchanged; experimental microjoule errors alone do not establish bounce causality.

2026-11-10 contact review follow-up: JNI v86 focused0/1 locates the box support
loss at actual14.9-26.1nm positive separation. Strict compound child-AABB culling
destroys the narrow-phase cache, losing a gravity substep. JNI v87 targeted3/3
keeps that child's native contact range and uses an unperturbed GJK witness only
when SAT/manifold have none; signed separation and original solver/material state
remain intact. Box peak52.6998N·s replaces91.7177N·s under the unchanged83.385N·s
gate. Mesh control and2microjoule basic work gate pass. Full v88 and downstream
v195 still pending; no production solver/API/native artifact has been replaced.

Follow-up: v88 full34/35 catches a single off-centre GJK witness on a free
plate. Real finite box-face clipping plus exact native-state independent
restoration controls pass v92 focused1/1 (24 combinations); false support is
zero for separated/separating cases and restored stock worlds agree exactly.
SBW v1955/6 and frozen v1960/1 detect plateau3.01209J. v1971/1 fixes its missing
extensible contact/station map: target1.46298mm, step0.593236J/support64.5128N·s.
v93 full34/35 fails only an obsolete negative control that demands>1J gain
from a now-stable contact scenario. Physical limits remain unchanged; v94 adds
an independent known-impulse transient-energy calibration and retains original
positive gates on that scenario. Completed v94 full36/36 and SBW v198 full20/20
pass on the same frozen libraryad6496542cf9bbb57a6b08b77b89634b4bccd94a2d743249580ce66234f68f1b.
This exits only the existing experimental matrix; simultaneous connected bends,
production parameters/dual sides, moving terrain and runtime integration remain.

SBW v2052/2 and v2061/1 extend to five simultaneously loaded real unequal folds,
including fully rotated terrain/gravity (covariance,not slope driving). JNI v95
focused3/3 and v96 full37/37 add explicit material sections for intersecting-cut
reactions plus matching actual-section hull builders. Independent99A and tall
narrow finite differences retain the original0.002gate. All existing native
checks pass on librarya5410d549044516ad5af112478e662233499f8a71261f145ec84db79dbd9b06a.
SBW v207 connected7/7 passes on that library,including old zero/rotated controls
and simultaneous five folds. Authored-section and mass checks remain pending;
production mass and dual-side dynamics are not established by these1020kg
reference fixtures.

JNI v97 full37/37 passes with per-impulse sub-float remainders in the original
row order. SBW v21011/11 passes on that same frozen library,including authored
section,27500kg equivalent half-vehicle material/geometry/suspension and old
plateau/rotated nonparallel handoffs. Linear0.0000285062N·s,angular0.0000103579
N·m·s,work0.0000152588Jmeet original0.001gates;target0.552297mm,step0.0296674J,
support1180.04N·s<2mgdt2248.125N·s. The old high-mass0.00650693N·s failure is
preserved as v209. Full downstream v211 fails23/25:ordinary bent-exit1.23558J
global and rotated-zero-release4.53966Jstep exceed the original+1Jgate. Dual-side
v212passes1/1 on v97 with55000kg,ten real supported folds96/96steps,actual side
planes,step0.108932J and linear0.0000577787N·s;it does not override those failures.
Equivalent sprung mass does not establish turret/barrel articulation or runtime
and user driving acceptance. Production artifacts remain unchanged.

JNI v101float-product control fails36/38(also regresses one original control).
v103row equilibration passes all original37but fails the new moving-terrain test,
9.85983Jglobal/6.14357Jstep. Same-library SBW v2132/3 recovers ordinary bent exit
and authored half-vehicle but retains rotated release3.60382Jstep;v214read-only
attribution0/1 reproduces it. v104spring residual output used the wrong impulse
array interval;v105corrects it and withdraws the large-residual interpretation.
Most gaining steps satisfy the free spring equation;energy failures remain open.
Full evidence and frozen hashes are in the experimental native README. No current
candidate passes native,complete downstream,authored load and moving terrain together.

JNI v112focused1/1 and SBW v2152/2 isolate unauthored internal100N·s reaction
limits. With consistent unrestricted passive rows and exact ridge vertices,
v114full38/38 passes on frozen v103. v115caches identical Gram elimination and
also passes38/38 with identical numeric suite stdout. SBW v216full remains in
progress and has already found oblique/frame and dual-side audit failures.
JNI v116double-response37/38 and SBW v2170/4 are rejected;live solve restores
v115. v117/SBW v218failed compilation before any tests;no old XML score applies.
v118full38/38 uses the two independent closure directions in the common station
plane,asserting the dependent normal coordinate below1um. Moving-ridge step
0.054508J and target1.16945mm retain original gates;SBW v219corner regression
is pending. Experimental audit-sum precision is a separate untested change.
No production API/native artifact,entity driving acceptance or gate has changed.

Subsequent v216 completed17/26 and v21912/14;failures remain historical.
With planar independent directions,double mass products and double audit sums,
v12038/38;SBW v22012/15 passes55000kg but retains three corner energy failures.
Source-owned exact-zero planar closure and joined independent directions recover
v22112/12 on that same library. JNI v121double row-speed inner products38/38,
SBW v22215/16 retains only ordinary mounted bent exit. v223implicit passive
suspension with identical parameters passes1/1;v122native38/38 on frozen full
candidate. Complete SBW v22426-case run and independent-turret/work v225remain
pending. Original geometry,impulse,+1J and0.001audit gates remain unchanged.

Completed:v12238/38 plus v22426/26 on one frozen candidate. Independent authored
turret v2251/1 keeps55000kg with42bodies,tenfold support96/96,step0.0641313J,
target0.571182mm and independent Java material-work mismatch5.85351e-6J below
original0.001J. Uses passive same-island revolute rows;gameplay New6Dof/aiming
servo and multiple assemblies in a shared world remain unvalidated. The current
99Ahas no Barrel collision part. No production native/API/runtime acceptance yet.

## 2026-11-01 solver contract recovery

Version `1.20.1-1.4.4-solver-contract`, Linux x86_64 / Libbulletjme 23.2.0 SpMtRelease:

- `./gradlew test --offline --no-daemon --console=plain -Dnet.minecraftforge.gradle.check.certs=false`:
  164 tests, 0 failures/errors/skipped.
- `./gradlew runGameTestServer --offline --no-daemon --console=plain -Dnet.minecraftforge.gradle.check.certs=false`:
  all 18 required tests passed (16 existing plus 2 solver-contract tests).
- `./gradlew build publishToMavenLocal --offline --no-daemon --console=plain -Dnet.minecraftforge.gradle.check.certs=false`:
  passed; local Maven jar matches `build/libs/spark_core-1.20.1-1.4.4-solver-contract.jar`.
  Final SHA-256: `6851521b78fa9cf540be44beb020abdc4955abd9db0494a40c43b78dabf2444f`.
  Audited the public request/stepSeconds methods, mod metadata, embedded wrapper and both native platforms;
  no NeoForge, Electrostatic4j or JSnapLoader classes. Windows native execution was not tested.
- `SolverRequestsTest`: identity ownership, replacement, max aggregation, concurrent requests/releases,
  invalid ranges, and non-revivable teardown.
- `ContactSolverNativeTest`: shared production solver defaults, both tangent targets with both signs and
  body insertion orders, clear-target readback, and a disabled-second-row negative control. No extra
  `NoVelocityDependent` flag is needed for these tests.
- `SolverContractGameTests.subdivisionsKeepTimeAndReapplyForces`: manually advances an isolated production
  PhysicsLevel through N=2, N=4, and released/default N=1; checks callback dt/count, 60 Hz ticks, metrics,
  constant-force velocity, world iterations, body cleanup and request cleanup.
- `SolverContractGameTests.firstContactUsesProductionSecondTangentAndResolvedImpulse`: actual production
  world mode and Forge conceived/processed callbacks, first-solve motion, resolved impulses and opposite
  A/B identities/reactions, including static-body contact snapshots.

The first compilation attempt caught a test referencing a nonexistent BodyFrame mass field; the fixture
now selects its single published body. Existing assertions were not relaxed. These results prove generic
Core behavior only; downstream vehicle regression and manual approval remain separate.

The final combined `test runGameTestServer build publishToMavenLocal` run also passed (164 JVM/native
tests and 18 GameTests). An earlier combined attempt failed at `reobfJar` because incremental Java
compilation omitted `build/tmp/compileJava/compileJava-mappings.tsrg`; forcing `compileJava --rerun-tasks`
regenerated the Mixin mappings before the successful run. No build limit or physics assertion changed.
The initial local artifact had SHA-256 `b5c236573c7ac4d6171065373b4f65ecfc7f4a43abbde558175a637fbfc3fe1d`;
the final artifact above includes the fixture correction that performs native body cleanup checks on
the physics thread. The request managers, solver mode and stepping code are identical between them.

地形缓存工作树 API：`TerrainRegionSnapshotTest` 覆盖 token insertion-order 稳定性、revision
敏感性、section/block 深复制与只读集合；manager 的 live cache readiness 仍由真实 Level
GameTest 覆盖。2026-10-28 Core 全量 159 项通过（新增每帧诊断值复制/插值回归，含合并请求和丢帧计数）。

## JUnit

```bash
./gradlew test
```

`NativePhysicsLoaderTest` 覆盖：

- Linux/Windows x86_64 平台选择；
- ARM64/macOS 快速拒绝；
- 内嵌 native 加载、版本与线程安全校验；
- 动态刚体在静态地面上稳定的原生求解冒烟测试。

通用 TrackRun 测试（K1 阶段已实现）：

`cn.solarmoon.spark_core.physics.track.*`：

- `TrackRunSpecTest`：合法闭链、非法几何、重复铰链、API 无车型/渲染概念、
  四元数规范化。
- `TrackRunHingeSemanticsTest`：直接测试 `TrackRunAssembly`（runtime 的生产路径）；
  铰链锁平移、8 节闭链承重、无弹簧行、默认继承世界重力、圆柱三轴。
- `TrackRunSnapshotTest`：列表复制、旋转副本、相等性、非有限检测、runId、linkBodyIds 防御性复制。
- `TrackRunHingeAngleErrorTest`：限位内为 0、超限报差值、锁轴旋转计为误差。
- `TrackRunHingeFrameTest`：identity/镜像 constraint frame、frame 内限位、
  零四元数与 NaN 拒绝、归一化。
- `TrackRunJointStateTest`：native 关节坐标与符号、未采样时不伪造误差。
- `TrackRunAssemblyFailureTest`：回滚顺序（joint 先于 body、逆序）、单个清理失败不中断、
  清理异常作为 suppressed。
- `CollisionRulesTest`：同 owner 允许列表矩阵。
- `PhysicsLifecycleGateTest`：任务接纳、启动/关闭竞态、去重接纳、关闭后不执行已排队任务、
  并发提交、关闭后拒绝、STARTING 排队、listener 恰好一次、重复关闭同一 Future、
  剩余任务失败、错误抑制、排空顺序。

`cn.solarmoon.spark_core.physics.level.*`：

- `PhysicsLifecycleGateTest`：见上。

`TrackRunGameTests`（T2，真实服务端 Level，**已执行通过，16 项总计**）：
创建、runId、逐子步快照递增、joint 帧有限、有界力、可等待关闭与清理断言；
create 完成时首帧已存在；create 在 close 之后必须失败且不复活；reset 用整体平移保持闭链几何；
`withLinkBodies` 的 link id 与快照一致；公共 Java 任务入口正常完成。

## 测试证据边界

- 单元/原生测试通过不等于 GameTest 通过，也不等于实机通过。
- T2 只在 `runGameTestServer` 真正跑过后才能标记通过，并需记录命令与结果。
  本轮已执行：16 项通过（含 TrackRun 首帧、关闭竞态、外部 link 访问与公共任务入口）。
- 编译通过不构成任何测试证据。

`cn.solarmoon.spark_core.physics.interpolation.*`：

- `PhysicsStateInterpolatorTest`：线性插值、渲染比例、最短弧、相位环绕、
  相位距离、拓扑变化、输入不可变、退化四元数。

只跑 K1 测试：

```bash
./gradlew test --offline -Dnet.minecraftforge.gradle.check.certs=false \
  --tests 'cn.solarmoon.spark_core.physics.track.*' \
  --tests 'cn.solarmoon.spark_core.physics.interpolation.*' \
  --tests 'cn.solarmoon.spark_core.physics.body.CollisionRulesTest'
```

## Forge GameTest

```bash
./gradlew runGameTestServer
```

`PhysicsGameTests` 覆盖：

- `ordinaryEntityHasNoPhysicsProxyOrScheduling`：普通实体加入后物理继续推进，但无代理或调度；
- `ordinaryEntityCannotOptIntoTrackingOrBodyAttachment`：显式跟踪与附着不能绕过载具准入；
- `springJointHoldsMassAboveTerrain`：`New6Dof` 弹簧关节能把质量悬挂在锚点下方；
- `asyncTerrainCollision`：真实服务端创建 `PhysicsLevel`，异步创建动态刚体，地形激活后
  刚体受重力下落并在真实方块上静止。

成功标志（本轮实际输出）：

```text
16 tests are now running!
All 16 required tests passed :)
BUILD SUCCESSFUL
```

当前批次包含 `PhysicsGameTests` 10 项与 `TrackRunGameTests` 6 项。

2026-11-15 当前工作树新增 `TerrainCacheGameTests`，含真实跨区段半砖快照、异步安装、
破坏后的高度/法线/孔洞和消费者释放淘汰。加上 SolverContract 的两项，当前共19项。
上述16项输出保留为历史。实体策略变化使原来要求普通实体生成 pawn 的两项被对应替换。

`TerrainBoxUnionTest` 检查完整公共面、非等分 T 形分区、半砖、楼梯、栅栏、墙、孔洞、
越界几何、1e-10间隙、边点接触及随机重叠盒的严格非重叠并集；同输入重排和重复合并稳定。
真实 Bullet 检查跨区段原生盒数量、同几何刚体身份复用、移除中间区段、块孔与失败回滚；
射线、球扫掠和1000kg接缝基本承载同时验证实际碰撞边界。

测试结构由 `generateGameTestStructure` 在构建目录生成，不需要手工维护 NBT 二进制。

## 核心测试边界

核心测试只验证通用物理、线程、地形和 TrackRun。以下不属于核心测试：

- 车型驱动、差速和批准。
- 车辆台阶辅助。
- 履带渲染路径和可见链节。
- 高度场、`SUPPORT_PAIR` 或楔面。

这些测试属于 SuperbWarfare，见 `SuperbWarfare:docs/physics/TEST_MATRIX.md`。

## 客户端

```bash
./gradlew runClient
```

确认日志含：

```text
Loaded Libbulletjme 23.2.0 from natives/linux/x86_64/libbulletjme.so
Kotlin For Forge Enabled!
```

Linux 没有系统 `flite` 时会记录 narrator 初始化异常，但客户端仍继续加载声音、纹理和主菜单。
这不是 Spark Core 失败。真正的物理加载失败会在模组构造阶段中止并明确报告资源路径、
平台或哈希。

## 2026-11-22 多体首次承载和卸载再碰分段

双精度诊断库 `ab336cc2` 在 Linux 电池供电、实际 60 Hz、单子步、20 次迭代下运行原
十六对共享承载 Forge Level。JFR 轮和 Java 分段轮各通过 24/24。完整批次均值
33.20、28.37 ms/步，比 16.67 ms 预算多 16.53、11.70 ms，承载各 31/31 步超预算，
末批各待领 18 步。JFR 轮首次承载为 62.52 ms，其中线程 CPU 59.56 ms。Java 分段轮的
卸载再碰为 74.48 ms，其中压力积分、接触发布及步后监听器分别耗 20.36、26.25、13.56 ms
线程 CPU。接触样本和原断言完整保留。跨仓证据见
`SuperbWarfare:docs/physics/records/multibody-core-api-2026-11-18.md`。

## 发布审计

Linux 上执行完整 `build` 时，约束行和已安装形状查询测试需要
`libspark_constraint_rows.so`。用 Libbulletjme 23.2.0 的 Bullet 源码构建适配器，再通过
`runtimeRowsLibrary` 提供给测试 JVM。发布包需要包含双精度库时，再传入
`articulationNativeRoot`。目录布局见 [可选双精度 JAR 与实际 Level 加载](#可选双精度-jar-与实际-level-加载)。

```bash
./gradlew buildEndpointProof -PbulletSourceRoot=/path/to/Libbulletjme/src/main/native/bullet3
./gradlew build -PruntimeRowsLibrary="$PWD/build/endpoint-jni/libspark_constraint_rows.so"
```

2026-11-23，未提供适配器的构建完成编译和打包，10 项 JNI 测试在加载时失败。补上
`runtimeRowsLibrary` 并沿用已验证的双精度库目录后，完整 `build` 成功，192/192 项测试通过。

```bash
jar tf build/libs/spark_core-1.20.1-1.0.0.jar
sha256sum build/libs/spark_core-1.20.1-1.0.0.jar
```

JAR 必须包含：

- `META-INF/mods.toml`
- `spark_core.mixins.json` 和 refmap
- `cn/solarmoon/spark_core/**`
- `com/jme3/**`
- `natives/linux/x86_64/libbulletjme.so`
- `natives/windows/x86_64/bulletjme.dll`
- `data/spark_core/structures/empty.nbt`

并应确认不存在 `net/neoforged/**`、`electrostatic4j/**` 或 JSnapLoader 类。

数值承载前段已在两个偏心镜像中以含预测 2 次更新定位首次零反力事件，并同时包住伸长量与速度。定向 13/13。单角后段仍需消费同一事件。 对称同时卸载验证单角输出清空。

偏心两体的数值承载段和单角段已共享首次零反力事件。两镜像含预测累计 4 次更新，已证明所存后段轨迹的离地间隙连续非负至第二次失压。以第二个数值事件启动的独立刚体自由段验证通过至步末。实际约束轨迹的非线性残差、完整冲量审计及 Bullet 安装继续开放。 两镜像 1 ulp 负例拒绝，定向回归 13/13。

两个偏心镜像的原生三段试算已在单个 60 Hz 步内完成两次卸载和自由传播，含预测 10 次更新。自由段步末原承载角间隙至少 87.135 µm，分离速度至少 0.030458 m/s。单角阶段已验证连续逐体残余冲量及做功。自由段动力学与整步实际安装继续验证。

原偏心两体的自由段已通过连续逐体冲量及做功审计，同一三段试算的步初/步末收支已独立核对。两镜像共用原门，单步含预测各 10 次更新。实际 Bullet 离地安装、拒绝回滚与同一步重碰仍待验证。

2026-11-19。原偏心两体左右镜像已通过隔离双精度 Bullet 离地安装。每个镜像在一个 60 Hz 物理步内使用含预测 10 次更新，一次安装；捕获限力拒绝前后 76 项快照一致，恢复限值后原状态重试成功。同一步重碰仍待验证。 定向 CTest 14/14。

2026-11-19 重碰接续。`articulation_free_recontact_60` 验证下降过零、先后次序、分离及无法证明的前缀。`articulation_bullet_recontact_60` 通过有限球体和平面的竖直单步试算，覆盖非弹性支撑、反弹、再次冲击以及总法向冲量限值拒绝和重试。`articulation_support_release_oracle_60` 从原镜像首步末状态独立包围自由运动，`articulation_release_bullet_60` 经注册的偏心捕获和碰撞盒实际走到第 8 个物理步。两镜像重碰步各用 13 次更新，冲量 0.99963508567841963 N·s，做功 −0.50737936785559157 J，步末单角承载。定向测试只覆盖隔离原生入口。多体测试使用恢复系数零，跨步延续单角支撑及卸载后在原步内重碰仍开放。

2026-11-19。原偏心两体第 8 步完整重碰根窗口已通过冲量与支撑坐标传播至步末，两镜像实际读回的 12 项位姿和速度均在区间内。第 9 步由已安装状态连续单角承载，4 次更新，支撑冲量 0.23197936970781674 N·s，限力拒绝后原状态重试通过。 定向串行 16/16。物理参数时间相似对照的单步卸载再重碰继续开放。

`articulation_release_return_same_step_60` 通过 Bullet 实际单步回放时间相似的带载两体，逐体比较第八步原参考与缩放后的位姿和速度。当前新测试在自由段拟合拒绝，0/1；此前 16 项定向合同通过。

2026-11-19 同一步完整重碰。原偏心两体的完整重碰根窗口已传播到步末，左右镜像从已写回的单角状态继续第 9 步通过。时间相似对照的两镜像在一个双精度 60 Hz 步内经历双角卸载、单角卸载、自由飞行、非弹性重碰及余时承载，含预测共 18 次更新、一次安装。重碰窗口 [0.01661348588078496, 0.016613485880800954] s，冲量 7.9970806854249297 N·s，做功 −32.472279542738164 J。实际捕获限值拒绝前后 76 项状态一致，恢复限值后原状态重试通过。位姿、速度、冲量及做功与原 8 步时间相似解对照通过。 定向 CTest 17/17。

2026-11-19。Core 材料点接口新增三维速度响应矩阵。三个单位世界冲量在同一私有惯量快照上求解，两端和方向轴反作用按同树聚合。独立双滑块质量矩阵验证全部 9 项及非零交叉项。 实际双精度 JNI 12/12。原生材料含平面方向轴祖先有限差分和刚体连接安装，5/5。
