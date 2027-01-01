package cn.solarmoon.spark_core.physics.api

/**
 * 引擎无关的 SparkCore 物理世界统一抽象（支持 Rapier 主后端与过渡期 Legacy Bullet 后端 1:1 对照）。
 *
 * 严格遵循三级时钟契约：
 * - 默认物理步长固定为 60 Hz (dt = 1/60 s)；
 * - 每个 MC 20 TPS 游戏 tick 调用一次 [stepBatch]，内部连续推进 3 个 60 Hz 固定子步。
 */
interface SparkPhysicsBackendWorld : AutoCloseable {
    val backendId: String

    fun setGravity(gravity: Vec3d)

    /** 创建静态地形/动态静态坡面三角网格体，返回稳定句柄 ID。 */
    fun createStaticMesh(mesh: SparkShape.TriMesh, transform: Transformd = Transformd.IDENTITY, friction: Double = 0.85): Long

    /** 替换或更新已有的静态网格（用于三档速度梯度静态建坡或区块地形刷新）。 */
    fun updateStaticMesh(handle: Long, mesh: SparkShape.TriMesh, transform: Transformd = Transformd.IDENTITY, friction: Double = 0.85)

    /** 创建静态方块碰撞盒（轻量地形块）。 */
    fun createStaticBox(center: Vec3d, halfExtents: Vec3d, friction: Double = 0.85): Long

    /** 移除任意静态碰撞体。 */
    fun removeStaticCollider(handle: Long)

    /** 注册一颗完整约化坐标多体树（例如主战坦克底盘+负重轮悬挂+炮塔/炮管），返回树句柄。 */
    fun createMultiBody(spec: MultiBodySpec): Long

    /** 销毁多体树并回收全部关节/约束/摩擦组资源。 */
    fun removeMultiBody(treeHandle: Long)

    /** 动态覆写单个悬挂链接的弹簧刚度/阻尼/行程/预载（支持 JSON 热重载；硬悬挂由上层校验拦截）。 */
    fun configureLinkSuspension(
        treeHandle: Long,
        linkIndex: Int,
        stiffness: Double,
        damping: Double,
        restPosition: Double,
        lowerLimit: Double,
        upperLimit: Double,
        maxForce: Double
    )

    /** 设置转动关节伺服目标位置/目标速度与最大力矩（炮塔方向机、高低机与双轴稳像仪核心）。 */
    fun setRevoluteServo(
        treeHandle: Long,
        linkIndex: Int,
        targetAngleRad: Double,
        targetVelocityRadPerSec: Double,
        stiffness: Double,
        damping: Double,
        maxTorqueNm: Double
    )

    /** 原地更新多体根或指定链接的碰撞体几何形状（如断履瞬间将断履侧全部轮子物理碰撞箱缩小至严格贴合裸轮，修复时还原）。 */
    fun setLinkShape(treeHandle: Long, linkIndex: Int, shape: SparkShape) {}

    /** 安装或更新履带总长闭环/防倾杆的多自由度加权约束行。 */
    fun upsertWeightedRow(treeHandle: Long, row: WeightedRowSpec)

    /** 安装或更新世界点 / 非对称油气悬挂加权约束行（支持 4 槽凸棱支撑与油气回弹/末端缓冲行直入求解器）。 */
    fun upsertPointWeightedRow(treeHandle: Long, row: PointWeightedRowSpec) {}

    /** 更新同侧履带共享摩擦预算与驱动目标表面线速度（m/s）。 */
    fun configureFrictionGroup(treeHandle: Long, config: FrictionGroupConfig)

    /** 零分配回读本子步指定多体全部驱动轮与静态地形的真实解出法向/纵向/侧向冲量。 */
    fun readWheelContacts(treeHandle: Long, out: MutableList<WheelContactData>): Int = 0

    /** 对底盘或指定链接施加持续世界外力与外力矩（N / N·m），在下一个步进生效。 */
    fun addExternalForceAndTorque(treeHandle: Long, linkIndex: Int, forceWorld: Vec3d, torqueWorld: Vec3d)

    /**
     * 基于精确 M^-1 逆质量矩阵，对指定链接的世界点施加瞬时线冲量（N·s）。
     * 用于主炮开火后坐力、爆炸冲击与硬撞击，严格保证整车线性与角动量守恒。
     */
    fun applyPointImpulse(treeHandle: Long, linkIndex: Int, impulseWorld: Vec3d, pointWorld: Vec3d)

    /** 基于精确 M^-1 逆质量矩阵，对指定 1-DoF 关节施加广义冲量（N·s 或 N·m·s）。 */
    fun applyJointImpulse(treeHandle: Long, linkIndex: Int, impulse: Double)

    /** 直接传送/重置多体根位姿并清零速度（用于重生或 NaN 隔离恢复）。 */
    fun teleportMultiBody(treeHandle: Long, transform: Transformd, clearVelocities: Boolean = true)

    /**
     * 批量步进：单次跨界在原生侧连续推进 [substeps] 个固定时长 [fixedDtSeconds] 的物理子步
     * （默认 dt = 1/60 s, substeps = 3 对应 1 个 MC 20 TPS tick），并刷新全部多体位姿缓存。
     */
    fun stepBatch(fixedDtSeconds: Double = 1.0 / 60.0, substeps: Int = 3): StepBatchStats

    /** 零分配读取多体根或指定子链接最新物理状态（linkIndex = -1 表示底盘根）。 */
    fun readLinkState(treeHandle: Long, linkIndex: Int, out: LinkPoseState): Boolean

    /** 射线检测（供轮间地形探针、炮口测距与辅助查询使用）。 */
    fun raycast(origin: Vec3d, direction: Vec3d, maxDistance: Double, collisionMask: Int = 0xFFFF): RaycastHit?

    /** 拉取最近一次步进产生的高价值物理事件（硬撞击、NaN 隔离等）。 */
    fun drainEvents(out: MutableList<PhysicsStepEvent>)
}

data class StepBatchStats(
    val substepsExecuted: Int,
    val nativeStepNanos: Long,
    val activeMultiBodies: Int,
    val quarantinedCount: Int,
)

data class RaycastHit(
    val hitHandle: Long,
    val distance: Double,
    val point: Vec3d,
    val normal: Vec3d,
)
