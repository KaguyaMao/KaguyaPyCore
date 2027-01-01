package cn.solarmoon.spark_core.physics.api

/**
 * 多体关节类型（约化坐标 Multibody）。
 */
enum class MultiBodyJointKind(val code: Int) {
    FIXED(0),
    /** 1-DoF 平移副（独立扭杆/螺旋弹簧悬挂）。 */
    PRISMATIC(1),
    /** 1-DoF 转动副（炮塔方向机、高低机、主动轮/负重轮）。 */
    REVOLUTE(2);
}

/**
 * 多体子节点规格。
 * [parentIndex] = -1 表示直接挂载于根节点（车体底盘）。
 */
data class MultiBodyLinkSpec(
    val name: String,
    val parentIndex: Int,
    val jointKind: MultiBodyJointKind,
    val localAnchorOnParent: Vec3d,
    val localAnchorOnChild: Vec3d = Vec3d.ZERO,
    val jointAxis: Vec3d = Vec3d.UNIT_Y,
    val massKg: Double,
    val localInertiaDiag: Vec3d? = null,
    val shape: SparkShape,
    val friction: Double = 0.85,
    val restitution: Double = 0.0,
    val lowerLimit: Double = Double.NEGATIVE_INFINITY,
    val upperLimit: Double = Double.POSITIVE_INFINITY,
    val springStiffness: Double = 0.0,
    val springDamping: Double = 0.0,
    val restPosition: Double = 0.0,
    val maxMotorForce: Double = 0.0,
    val armature: Double = 0.0,
    val collisionGroup: Int = 0x0002,
    val collisionMask: Int = 0xFFFF,
    /** > 0 表示绑定到某条同侧履带共享摩擦预算组。 */
    val frictionGroupId: Int = 0,
    /** 是否启用履带/轮胎表面切向驱动（使用车体前向或指定方向）。 */
    val driveEnabled: Boolean = false,
)

/**
 * 单多体树规格（例如一辆完整主战坦克：底盘根 + 12~14 负重轮棱柱悬挂 + 炮塔方向机 + 炮管高低机）。
 */
data class MultiBodySpec(
    val debugName: String,
    val initialTransform: Transformd,
    val baseMassKg: Double,
    val baseInertiaDiag: Vec3d? = null,
    val baseShape: SparkShape,
    val baseFriction: Double = 0.5,
    val baseRestitution: Double = 0.0,
    val linearDamping: Double = 0.02,
    val angularDamping: Double = 0.05,
    val selfContactsEnabled: Boolean = false,
    val links: List<MultiBodyLinkSpec> = emptyList(),
)

/**
 * 履带闭环总长 / 防倾杆的多自由度线性加权约束行：
 *   sum(weights[i] * q[linkIndices[i]]) - targetOffset  (冲量受 [minImpulse, maxImpulse] 钳位)
 */
data class WeightedRowSpec(
    val rowKey: Int,
    val linkIndices: IntArray,
    val weights: DoubleArray,
    val targetOffset: Double,
    val minImpulse: Double,
    val maxImpulse: Double,
    val erp: Double = 0.35,
    val cfm: Double = 1e-6,
)

/**
 * 世界点 / 非对称油气悬挂加权约束行（1:1 复刻 SBW `WeightedRow`）：
 * 可同时作用在底盘世界点 `(worldPoint, linDir)` 与若干关节自由度 `(linkIndices, weights)` 上，
 * 直接在求解器内按当前内部子步长 `dt` 折算隐式弹簧/阻尼柔度与力限幅 `[minForceN * dt, maxForceN * dt]`。
 * 当 `minForceN == 0.0 && maxForceN == 0.0` 时自动注销该 `rowKey`。
 */
data class PointWeightedRowSpec @JvmOverloads constructor(
    val rowKey: Int,
    val worldPoint: Vec3d = Vec3d.ZERO,
    val linDir: Vec3d = Vec3d.ZERO,
    val linkIndices: IntArray = IntArray(0),
    val weights: DoubleArray = DoubleArray(0),
    val posError: Double = 0.0,
    val targetVel: Double = 0.0,
    val springStiffness: Double = 0.0,
    val springDamping: Double = 0.0,
    val minForceN: Double = 0.0,
    val maxForceN: Double = 0.0,
    val erp: Double = 0.25,
    val cfm: Double = 1.0e-6,
)

/**
 * 单个轮地静态地形接触的真实解出冲量记录（用于 Post-Solve BeltPathTraction 与 SupportMotion）。
 */
data class WheelContactData(
    var linkIndex: Int = 0,
    var pointX: Double = 0.0,
    var pointY: Double = 0.0,
    var pointZ: Double = 0.0,
    var normalX: Double = 0.0,
    var normalY: Double = 1.0,
    var normalZ: Double = 0.0,
    var normalImpulseNs: Double = 0.0,
    var longImpulseNs: Double = 0.0,
    var latImpulseNs: Double = 0.0,
    var supported: Boolean = false,
) {
    fun point(): Vec3d = Vec3d(pointX, pointY, pointZ)
    fun normal(): Vec3d = Vec3d(normalX, normalY, normalZ)
}

/**
 * 同侧履带共享摩擦预算与各向异性驱动参数（1:1 对齐 SBW `contact_friction.h`）。
 */
data class FrictionGroupConfig @JvmOverloads constructor(
    val groupId: Int,
    val targetSurfaceSpeed: Double,
    val maxTotalDriveForceN: Double,
    val longitudinalFriction: Double = 2.5,
    val lateralFriction: Double = 1.15,
    val oneWayDrive: Boolean = false,
    /** Optional signed steady belt speed for active uphill suspension motion (m/s). */
    val steadySurfaceSpeed: Double = 0.0,
    /** 单向主动驱动符号（+1 前进 / -1 倒车 / 0 双边完整摩擦锥），彻底消除坡脚与隔行台阶互锁。 */
    val driveSign: Int = 0,
    /** 单向驱动时的反向滚动阻力系数（SBW 默认 0.03）。 */
    val rollingRatio: Double = 0.03,
    /** 松油被动自由滚动（零传送带目标速度，保留椭圆切向标架）。 */
    val passive: Boolean = false,
)

/**
 * 单个刚体/多体链接的位姿与运动学状态（由 DirectByteBuffer stride=14 零分配回读填充）。
 */
class LinkPoseState {
    var posX: Double = 0.0
    var posY: Double = 0.0
    var posZ: Double = 0.0
    var quatX: Double = 0.0
    var quatY: Double = 0.0
    var quatZ: Double = 0.0
    var quatW: Double = 1.0
    var linVelX: Double = 0.0
    var linVelY: Double = 0.0
    var linVelZ: Double = 0.0
    var angVelX: Double = 0.0
    var angVelY: Double = 0.0
    var angVelZ: Double = 0.0
    /** 棱柱关节位移(m) 或 转动关节角度(rad)。 */
    var jointCoord: Double = 0.0
    /** 位标记：bit0=grounded, bit1=sleeping, bit2=quarantined(NaN隔离)。 */
    var flags: Int = 0

    val isGrounded: Boolean get() = (flags and 1) != 0
    val isSleeping: Boolean get() = (flags and 2) != 0
    val isQuarantined: Boolean get() = (flags and 4) != 0

    fun position(): Vec3d = Vec3d(posX, posY, posZ)
    fun rotation(): Quatd = Quatd(quatX, quatY, quatZ, quatW)
    fun linearVelocity(): Vec3d = Vec3d(linVelX, linVelY, linVelZ)
    fun angularVelocity(): Vec3d = Vec3d(angVelX, angVelY, angVelZ)
}

/**
 * 高价值物理接触/撞击/异常事件摘要（在 Rust 侧按阈值预过滤，避免全量接触跨 JNI）。
 */
data class PhysicsStepEvent(
    val kind: Int,
    val bodyIdA: Long,
    val bodyIdB: Long,
    val linkIndexA: Int,
    val worldX: Double,
    val worldY: Double,
    val worldZ: Double,
    val normalX: Double,
    val normalY: Double,
    val normalZ: Double,
    val normalImpulse: Double,
) {
    companion object {
        const val KIND_HARD_IMPACT = 1
        const val KIND_QUARANTINED = 2
    }
}
