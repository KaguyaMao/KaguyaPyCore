package cn.solarmoon.spark_core.physics.api

import net.minecraft.world.phys.Vec3
import org.joml.Quaterniond
import org.joml.Vector3d
import kotlin.math.sqrt

/**
 * 引擎无关的三维双精度向量（对外 API 始终保持 f64 世界精度，屏蔽底层局部 f32 Origin Shifting）。
 */
data class Vec3d(val x: Double, val y: Double, val z: Double) {
    operator fun plus(other: Vec3d) = Vec3d(x + other.x, y + other.y, z + other.z)
    operator fun minus(other: Vec3d) = Vec3d(x - other.x, y - other.y, z - other.z)
    operator fun times(scale: Double) = Vec3d(x * scale, y * scale, z * scale)
    fun dot(other: Vec3d): Double = x * other.x + y * other.y + z * other.z
    fun cross(other: Vec3d): Vec3d = Vec3d(
        y * other.z - z * other.y,
        z * other.x - x * other.z,
        x * other.y - y * other.x
    )
    fun lengthSqr(): Double = x * x + y * y + z * z
    fun length(): Double = sqrt(lengthSqr())
    fun normalized(): Vec3d {
        val len = length()
        return if (len > 1e-12) Vec3d(x / len, y / len, z / len) else ZERO
    }
    fun isFinite(): Boolean = x.isFinite() && y.isFinite() && z.isFinite()
    fun toMcVec3(): Vec3 = Vec3(x, y, z)
    fun toJoml(): Vector3d = Vector3d(x, y, z)

    companion object {
        val ZERO = Vec3d(0.0, 0.0, 0.0)
        val UNIT_X = Vec3d(1.0, 0.0, 0.0)
        val UNIT_Y = Vec3d(0.0, 1.0, 0.0)
        val UNIT_Z = Vec3d(0.0, 0.0, 1.0)
        val X_AXIS = UNIT_X
        val Y_AXIS = UNIT_Y
        val Z_AXIS = UNIT_Z
        fun from(v: Vec3) = Vec3d(v.x, v.y, v.z)
        fun from(v: Vector3d) = Vec3d(v.x, v.y, v.z)
    }
}

/**
 * 引擎无关的单位四元数 (x, y, z, w)。
 */
data class Quatd(val x: Double, val y: Double, val z: Double, val w: Double) {
    fun normalized(): Quatd {
        val len = sqrt(x * x + y * y + z * z + w * w)
        return if (len > 1e-12) Quatd(x / len, y / len, z / len, w / len) else IDENTITY
    }

    operator fun times(other: Quatd): Quatd = Quatd(
        w * other.x + x * other.w + y * other.z - z * other.y,
        w * other.y - x * other.z + y * other.w + z * other.x,
        w * other.z + x * other.y - y * other.x + z * other.w,
        w * other.w - x * other.x - y * other.y - z * other.z
    )

    fun rotate(v: Vec3d): Vec3d {
        val qx = x; val qy = y; val qz = z; val qw = w
        val tx = 2.0 * (qy * v.z - qz * v.y)
        val ty = 2.0 * (qz * v.x - qx * v.z)
        val tz = 2.0 * (qx * v.y - qy * v.x)
        return Vec3d(
            v.x + qw * tx + (qy * tz - qz * ty),
            v.y + qw * ty + (qz * tx - qx * tz),
            v.z + qw * tz + (qx * ty - qy * tx)
        )
    }

    fun conjugate(): Quatd = Quatd(-x, -y, -z, w)
    fun toJoml(): Quaterniond = Quaterniond(x, y, z, w)
    fun isFinite(): Boolean = x.isFinite() && y.isFinite() && z.isFinite() && w.isFinite()

    companion object {
        val IDENTITY = Quatd(0.0, 0.0, 0.0, 1.0)
        fun from(q: Quaterniond) = Quatd(q.x, q.y, q.z, q.w)
        fun fromAxisAngle(axis: Vec3d, angleRad: Double): Quatd {
            val norm = axis.normalized()
            val half = angleRad * 0.5
            val s = kotlin.math.sin(half)
            val c = kotlin.math.cos(half)
            return Quatd(norm.x * s, norm.y * s, norm.z * s, c).normalized()
        }
    }
}

data class Transformd(val position: Vec3d, val rotation: Quatd) {
    fun transformPoint(localPoint: Vec3d): Vec3d = position + rotation.rotate(localPoint)

    companion object {
        val IDENTITY = Transformd(Vec3d.ZERO, Quatd.IDENTITY)
    }
}
