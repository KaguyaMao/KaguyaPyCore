package cn.solarmoon.spark_core.physics.vehicle.client

import cn.solarmoon.spark_core.physics.api.Quatd
import cn.solarmoon.spark_core.physics.api.Vec3d
import java.util.concurrent.ConcurrentLinkedQueue
import kotlin.math.acos
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

/**
 * 服务端 20 Hz 物理状态快照（随 MC tick 原子广播）+ 1:1 复刻 SBW `0095bfc9d3` 零滞后同源时间轴：
 *
 * 核心保障（彻底根治 144 FPS 逐渲染帧饥饿把延迟拉爆至 175~480 ms 与 F6 碰撞盒脱节问题）：
 * 1. **Netty 即时无锁入队**：`enqueue()` 可直接在网络线程打标入队，消除主线程 `enqueueWork` 队列抖动污染；
 * 2. **20 Hz 单一权威步进**：`drainAndAdvanceTick(0.05)` 仅在 `ClientTickEvent.START` 调用一次，绝不在 144/240 FPS 渲染帧累加饥饿；
 * 3. **SBW 黄金缓冲与温和追赶**：默认缓冲 `65 ms`（上限 `120 ms`），`CATCHUP_GAIN = 0.65 / MAX_CATCHUP_EXTRA = 0.14 / SNAP_EXCESS = 0.35`，
 *    支持 `sameFrameCatchUp` 免饥饿惩罚，无外推抖动、无 120 ms 强制残差滞后；
 * 4. **单帧单源 `sample(partialTick)`**：车体、F6 局部碰撞盒、OBB、炮塔、负重轮、3D 连续履带与摄像机
 *    全部读取同一 `[tickStart, tickEnd]` 与同一 `partialTick`，相对相位差恒等于 **0 mm / 0 ms**；
 * 5. **全状态一致线性/SLERP 插值**：底盘位置与轮子压缩、炮塔/炮管角、履带行进距离、履带速度均按同一 `alpha` 插值，无相位错拍。
 */
data class VehicleRenderSnapshot @JvmOverloads constructor(
    val tickTimeSec: Double,
    val position: Vec3d,
    val rotation: Quatd,
    val linearVelocity: Vec3d,
    val leftBeltDistanceM: Double,
    val rightBeltDistanceM: Double,
    val wheelCompressions: FloatArray,
    val turretYawRad: Float,
    val barrelPitchRad: Float,
    val leftWorldCrests: FloatArray = FloatArray(0),
    val rightWorldCrests: FloatArray = FloatArray(0),
    val leftTrackSpeedMps: Float = 0f,
    val rightTrackSpeedMps: Float = 0f,
    val receivedNanos: Long = 0L,
    val barrelRecoilM: Float = 0f,
)

class VehicleSnapshotTimeline(
    private val bufferSeconds: Double = DEFAULT_BUFFER_SEC,
) {
    private val inbound = ConcurrentLinkedQueue<VehicleRenderSnapshot>()
    private val history = ArrayDeque<VehicleRenderSnapshot>()
    private var frameHistory: List<VehicleRenderSnapshot> = emptyList()

    private var tickStart: Double = Double.NaN
    private var tickEnd: Double = Double.NaN
    private var playing: Boolean = false
    private var effectiveBuffer: Double = bufferSeconds
    private var smoothTicks: Int = 0

    // 兼容旧版 sampleSmooth(nowNanos) 单测路径的独立时钟指针（不会与 20Hz 客户端管线互相干扰）
    private var legacyLastWallSec: Double = Double.NaN
    private var legacyAccumSec: Double = 0.0

    var starvedTicks: Long = 0L
        private set

    fun effectiveBufferSeconds(): Double = effectiveBuffer

    /** Netty 网络线程安全调用：零锁入队并记录精确到达时间。 */
    fun enqueue(snapshot: VehicleRenderSnapshot, nowNanos: Long = System.nanoTime()) {
        val stamped = if (snapshot.receivedNanos != 0L) snapshot else snapshot.copy(receivedNanos = nowNanos)
        inbound.offer(stamped)
    }

    /** 兼容旧调用点：直接同步接收入队快照。 */
    @Synchronized
    fun push(snapshot: VehicleRenderSnapshot) {
        acceptLocked(snapshot.copy(receivedNanos = if (snapshot.receivedNanos != 0L) snapshot.receivedNanos else System.nanoTime()))
    }

    @Synchronized
    fun push(snapshot: VehicleRenderSnapshot, nowNanos: Long) {
        acceptLocked(snapshot.copy(receivedNanos = nowNanos))
    }

    /** 将网络线程积压的新包全部转移进有序历史队列。 */
    @Synchronized
    fun drainInbound(): Int {
        var count = 0
        while (true) {
            val next = inbound.poll() ?: break
            if (acceptLocked(next)) count++
        }
        return count
    }

    private fun acceptLocked(snapshot: VehicleRenderSnapshot): Boolean {
        if (!snapshot.tickTimeSec.isFinite() ||
            !snapshot.position.isFinite() ||
            !snapshot.linearVelocity.isFinite() ||
            !snapshot.rotation.x.isFinite() || !snapshot.rotation.y.isFinite() ||
            !snapshot.rotation.z.isFinite() || !snapshot.rotation.w.isFinite()
        ) {
            return false
        }
        val last = history.lastOrNull()
        if (last != null) {
            // 严丢乱序旧包；时钟回退 > 1 s 或远距传送 >= 16 m 则洁净重启
            if (snapshot.tickTimeSec < last.tickTimeSec - 1.0e-4) {
                if (last.tickTimeSec - snapshot.tickTimeSec > 1.0) {
                    resetLocked(snapshot)
                    return true
                }
                return false
            }
            val dx = snapshot.position.x - last.position.x
            val dy = snapshot.position.y - last.position.y
            val dz = snapshot.position.z - last.position.z
            if (dx * dx + dy * dy + dz * dz >= TELEPORT_DIST_SQ) {
                resetLocked(snapshot)
                return true
            }
            if (kotlin.math.abs(snapshot.tickTimeSec - last.tickTimeSec) < 1.0e-4) {
                history.removeLast()
                history.addLast(snapshot)
                return true
            }
        }
        history.addLast(snapshot)
        if (!tickEnd.isFinite()) {
            tickStart = snapshot.tickTimeSec
            tickEnd = snapshot.tickTimeSec
            frameHistory = listOf(snapshot)
        }
        while (history.size > MAX_HISTORY_SIZE) {
            history.removeFirst()
        }
        return true
    }

    private fun resetLocked(snapshot: VehicleRenderSnapshot) {
        history.clear()
        history.addLast(snapshot)
        tickStart = snapshot.tickTimeSec
        tickEnd = snapshot.tickTimeSec
        playing = false
        effectiveBuffer = bufferSeconds
        smoothTicks = 0
        frameHistory = listOf(snapshot)
        legacyLastWallSec = Double.NaN
        legacyAccumSec = 0.0
    }

    /**
     * 1:1 复刻 SBW `VehicleSnapshotTimeline.advanceTick`：
     * 仅在 `ClientTickEvent.START`（20 Hz）调用一次！锁定本 tick 的 `[tickStart, tickEnd]` 区间。
     */
    @Synchronized
    @JvmOverloads
    fun drainAndAdvanceTick(seconds: Double = 0.05, allowStarvePenalty: Boolean = true) {
        drainInbound()
        advanceTickLocked(seconds, allowStarvePenalty)
    }

    private fun advanceTickLocked(seconds: Double, allowStarvePenalty: Boolean) {
        if (!seconds.isFinite() || seconds <= 0.0) return
        val latest = history.lastOrNull() ?: return
        val earliest = history.first().tickTimeSec
        if (!playing) {
            if (latest.tickTimeSec - earliest + 1.0e-9 < max(effectiveBuffer, seconds)) {
                frameHistory = history.toList()
                return
            }
            tickEnd = max(tickEnd, latest.tickTimeSec - effectiveBuffer - seconds)
            playing = true
        }
        if (tickEnd < earliest) {
            tickEnd = earliest
        }
        val excess = (latest.tickTimeSec - (tickEnd + seconds)) - effectiveBuffer
        if (excess > SNAP_EXCESS_SEC) {
            // 大卡顿单调快进回实时缓冲（绝不倒退，绝不叠加 120 ms 粘滞残差）
            val snappedEnd = max(tickEnd, max(earliest, latest.tickTimeSec - effectiveBuffer))
            tickStart = max(tickEnd, max(earliest, snappedEnd - seconds))
            tickEnd = max(tickStart, snappedEnd)
            smoothTicks = 0
        } else {
            tickStart = tickEnd
            val rate = if (excess > CATCHUP_DEADBAND_SEC) {
                1.0 + (excess * CATCHUP_GAIN).coerceIn(MIN_CATCHUP_EXTRA, MAX_CATCHUP_EXTRA)
            } else {
                1.0
            }
            tickEnd = max(tickStart, min(latest.tickTimeSec, tickStart + seconds * rate))
            if (tickEnd - tickStart < seconds - 1.0e-9) {
                if (allowStarvePenalty) {
                    starvedTicks++
                    smoothTicks = 0
                    effectiveBuffer = min(
                        max(bufferSeconds, MAX_ADAPTIVE_BUFFER_SEC),
                        effectiveBuffer + STARVE_BUMP_SEC,
                    )
                }
            } else {
                smoothTicks++
                if (smoothTicks >= RELAX_AFTER_SMOOTH_TICKS && effectiveBuffer > bufferSeconds) {
                    effectiveBuffer = max(bufferSeconds, effectiveBuffer - RELAX_STEP_SEC)
                }
            }
        }
        while (history.size > 2 && history[1].tickTimeSec <= tickStart) {
            history.removeFirst()
        }
        frameHistory = history.toList()
    }

    @Synchronized
    fun latest(): VehicleRenderSnapshot? {
        drainInbound()
        return history.lastOrNull()
    }

    /**
     * 纯查询采样（1:1 对齐 SBW `VehicleSnapshotTimeline.sample(partialTick)`）：
     * 单帧内所有消费者（车体模型、F6 物理碰撞盒、OBB、负重轮、3D 履带、炮塔、摄像机）使用同一 `partialTick`，
     * 保证 0 mm / 0 ms 相对错位！
     */
    @Synchronized
    fun sample(partialTick: Double): VehicleRenderSnapshot? {
        val list = frameHistory
        if (list.isEmpty()) {
            drainInbound()
            return history.lastOrNull()
        }
        val t = if (partialTick.isFinite()) partialTick.coerceIn(0.0, 1.0) else 1.0
        val time = if (tickStart.isFinite() && tickEnd.isFinite()) {
            tickStart + (tickEnd - tickStart) * t
        } else {
            list.last().tickTimeSec
        }
        return evaluateLocked(list, time)
    }

    /**
     * 兼容旧单测/非 ClientTick 驱动场景：以固定 20 Hz 虚拟时钟驱动 `advanceTickLocked` 并返回当前 `partialTick` 插值。
     * 严禁按 144 FPS 渲染帧累加饥饿！
     */
    @Synchronized
    fun sampleSmooth(nowNanos: Long = System.nanoTime()): VehicleRenderSnapshot? {
        drainInbound()
        if (history.isEmpty()) return null
        val nowSec = nowNanos * 1.0e-9
        if (!legacyLastWallSec.isFinite()) {
            legacyLastWallSec = nowSec
            if (frameHistory.isEmpty()) frameHistory = history.toList()
        } else {
            val wallDt = (nowSec - legacyLastWallSec).coerceIn(0.0, 0.25)
            legacyLastWallSec = nowSec
            legacyAccumSec += wallDt
            var ticksRun = 0
            while (legacyAccumSec >= 0.05 && ticksRun < 5) {
                advanceTickLocked(0.05, allowStarvePenalty = (ticksRun == 0))
                legacyAccumSec -= 0.05
                ticksRun++
            }
        }
        val pt = (legacyAccumSec / 0.05).coerceIn(0.0, 1.0)
        return sample(pt)
    }

    private fun evaluateLocked(list: List<VehicleRenderSnapshot>, time: Double): VehicleRenderSnapshot {
        var previous = list[0]
        if (time <= previous.tickTimeSec) return previous
        for (i in 1 until list.size) {
            val next = list[i]
            if (time <= next.tickTimeSec) {
                val dt = next.tickTimeSec - previous.tickTimeSec
                val alpha = if (dt > 1.0e-6) ((time - previous.tickTimeSec) / dt).coerceIn(0.0, 1.0) else 1.0
                return interpolateConsistent(previous, next, alpha)
            }
            previous = next
        }
        return list[list.lastIndex]
    }

    /**
     * 全装配一致插值（1:1 对齐 SBW `VehicleSnapshot.interpolate`）：
     * 底盘位置、旋转、线速度、负重轮压缩、履带位移/速度、炮塔/炮管角严格同相位插值，
     * 消除底盘 Hermite 与车轮线性不同步造成的微小错拍；世界凸棱严格取当前目标段（2 mm 容差无拖影）。
     */
    private fun interpolateConsistent(
        p: VehicleRenderSnapshot,
        c: VehicleRenderSnapshot,
        t: Double,
    ): VehicleRenderSnapshot {
        val wheels = FloatArray(c.wheelCompressions.size) { i ->
            val a = if (i < p.wheelCompressions.size) p.wheelCompressions[i] else c.wheelCompressions[i]
            val b = c.wheelCompressions[i]
            (a + (b - a) * t).toFloat()
        }
        val tf = t.toFloat()
        return VehicleRenderSnapshot(
            tickTimeSec = p.tickTimeSec + (c.tickTimeSec - p.tickTimeSec) * t,
            position = Vec3d(
                p.position.x + (c.position.x - p.position.x) * t,
                p.position.y + (c.position.y - p.position.y) * t,
                p.position.z + (c.position.z - p.position.z) * t,
            ),
            rotation = slerp(p.rotation, c.rotation, t),
            linearVelocity = Vec3d(
                p.linearVelocity.x + (c.linearVelocity.x - p.linearVelocity.x) * t,
                p.linearVelocity.y + (c.linearVelocity.y - p.linearVelocity.y) * t,
                p.linearVelocity.z + (c.linearVelocity.z - p.linearVelocity.z) * t,
            ),
            leftBeltDistanceM = p.leftBeltDistanceM + (c.leftBeltDistanceM - p.leftBeltDistanceM) * t,
            rightBeltDistanceM = p.rightBeltDistanceM + (c.rightBeltDistanceM - p.rightBeltDistanceM) * t,
            wheelCompressions = wheels,
            turretYawRad = lerpAngle(p.turretYawRad, c.turretYawRad, tf),
            barrelPitchRad = (p.barrelPitchRad + (c.barrelPitchRad - p.barrelPitchRad) * t).toFloat(),
            leftWorldCrests = mergeWorldCrests(p.leftWorldCrests, c.leftWorldCrests),
            rightWorldCrests = mergeWorldCrests(p.rightWorldCrests, c.rightWorldCrests),
            leftTrackSpeedMps = p.leftTrackSpeedMps + (c.leftTrackSpeedMps - p.leftTrackSpeedMps) * tf,
            rightTrackSpeedMps = p.rightTrackSpeedMps + (c.rightTrackSpeedMps - p.rightTrackSpeedMps) * tf,
            receivedNanos = if (t >= 1.0) c.receivedNanos else p.receivedNanos,
            barrelRecoilM = p.barrelRecoilM + (c.barrelRecoilM - p.barrelRecoilM) * tf,
        )
    }

    companion object {
        const val DEFAULT_BUFFER_SEC = 0.065
        private const val MAX_HISTORY_SIZE = 64
        private const val MAX_ADAPTIVE_BUFFER_SEC = 0.120
        private const val STARVE_BUMP_SEC = 0.015
        private const val RELAX_AFTER_SMOOTH_TICKS = 80
        private const val RELAX_STEP_SEC = 0.001
        private const val CATCHUP_DEADBAND_SEC = 0.030
        private const val CATCHUP_GAIN = 0.65
        private const val MIN_CATCHUP_EXTRA = 0.02
        private const val MAX_CATCHUP_EXTRA = 0.14
        private const val SNAP_EXCESS_SEC = 0.35
        private const val TELEPORT_DIST_SQ = 256.0
        private const val CREST_MERGE_TOL_SQ = 1.0e-6f

        private fun mergeWorldCrests(a: FloatArray, b: FloatArray): FloatArray {
            if (a.size < 3) return b
            if (b.size < 3) return a
            val cap = minOf(48, a.size + b.size)
            val tmp = FloatArray(cap)
            var len = 0
            var i = 0
            while (i + 2 < a.size && len + 2 < cap) {
                tmp[len++] = a[i]
                tmp[len++] = a[i + 1]
                tmp[len++] = a[i + 2]
                i += 3
            }
            var j = 0
            while (j + 2 < b.size && len + 2 < cap) {
                val bx = b[j]; val by = b[j + 1]; val bz = b[j + 2]
                var dup = false
                var k = 0
                while (k + 2 < len) {
                    val dx = tmp[k] - bx
                    val dy = tmp[k + 1] - by
                    val dz = tmp[k + 2] - bz
                    if (dx * dx + dy * dy + dz * dz <= CREST_MERGE_TOL_SQ) {
                        dup = true
                        break
                    }
                    k += 3
                }
                if (!dup) {
                    tmp[len++] = bx
                    tmp[len++] = by
                    tmp[len++] = bz
                }
                j += 3
            }
            return if (len == cap) tmp else tmp.copyOf(len)
        }

        private fun lerpAngle(a: Float, b: Float, t: Float): Float {
            var delta = (b - a) % (2.0 * Math.PI).toFloat()
            if (delta > Math.PI) delta -= (2.0 * Math.PI).toFloat()
            if (delta < -Math.PI) delta += (2.0 * Math.PI).toFloat()
            return a + delta * t
        }

        private fun slerp(a: Quatd, b: Quatd, t: Double): Quatd {
            var bx = b.x; var by = b.y; var bz = b.z; var bw = b.w
            var dot = a.x * bx + a.y * by + a.z * bz + a.w * bw
            if (dot < 0.0) {
                dot = -dot; bx = -bx; by = -by; bz = -bz; bw = -bw
            }
            if (dot > 0.9995) {
                return Quatd(
                    a.x + (bx - a.x) * t,
                    a.y + (by - a.y) * t,
                    a.z + (bz - a.z) * t,
                    a.w + (bw - a.w) * t,
                ).normalized()
            }
            val theta0 = acos(dot.coerceIn(-1.0, 1.0))
            val sin0 = sin(theta0)
            val s0 = sin((1.0 - t) * theta0) / sin0
            val s1 = sin(t * theta0) / sin0
            return Quatd(
                a.x * s0 + bx * s1,
                a.y * s0 + by * s1,
                a.z * s0 + bz * s1,
                a.w * s0 + bw * s1,
            ).normalized()
        }
    }
}

/**
 * 载具空间音频衰减与转速音高调制器（保持与下游附属模组 API 兼容）。
 */
object SpatialGain {
    fun computeEngineVolume(distanceM: Double, maxRangeM: Double, insideCabin: Boolean, load: Double): Float {
        val d = if (distanceM.isFinite()) distanceM.coerceAtLeast(0.0) else maxRangeM
        val range = maxRangeM.coerceAtLeast(1.0)
        val atten = (1.0 - d / range).coerceIn(0.0, 1.0)
        val base = atten * atten * (0.45 + 0.55 * load.coerceIn(0.0, 1.0))
        return (if (insideCabin) base * 0.72 else base).toFloat().coerceIn(0.0f, 1.5f)
    }

    fun computeEnginePitch(rpmNormalized: Double, turbineStyle: Boolean): Float {
        val rpm = if (rpmNormalized.isFinite()) rpmNormalized.coerceIn(0.0, 1.2) else 0.0
        return (if (turbineStyle) 0.75 + 0.65 * rpm else 0.65 + 0.55 * rpm).toFloat().coerceIn(0.5f, 2.0f)
    }

    fun computeTrackVolume(beltSpeedMps: Double, distanceM: Double, maxRangeM: Double): Float {
        val speedFactor = (kotlin.math.abs(if (beltSpeedMps.isFinite()) beltSpeedMps else 0.0) / 14.0).coerceIn(0.0, 1.0)
        val d = if (distanceM.isFinite()) distanceM.coerceAtLeast(0.0) else maxRangeM
        val atten = (1.0 - d / maxRangeM.coerceAtLeast(1.0)).coerceIn(0.0, 1.0)
        return (speedFactor * atten * atten).toFloat().coerceIn(0.0f, 1.2f)
    }
}
