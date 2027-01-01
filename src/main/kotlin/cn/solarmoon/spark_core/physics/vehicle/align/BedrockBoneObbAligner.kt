package cn.solarmoon.spark_core.physics.vehicle.align

import cn.solarmoon.spark_core.physics.api.Quatd
import cn.solarmoon.spark_core.physics.api.Transformd
import cn.solarmoon.spark_core.physics.api.Vec3d

/**
 * 骨骼局部 OBB 定义（由 Bedrock 模型骨骼包围盒或显式配置导出）。
 */
data class BoneLocalObb(
    val boneName: String,
    val centerLocal: Vec3d,
    val halfExtents: Vec3d,
)

/**
 * 对齐后的世界空间 OBB。
 */
data class AlignedWorldObb(
    val boneName: String,
    val centerWorld: Vec3d,
    val halfExtents: Vec3d,
    val orientationWorld: Quatd,
) {
    /** 提取单位正交三轴 (right, up, forward)，可直接写入 YWZJ / Minecraft OBB 或物理碰撞体。 */
    fun axes(): Triple<Vec3d, Vec3d, Vec3d> {
        val right = orientationWorld.rotate(Vec3d.X_AXIS)
        val up = orientationWorld.rotate(Vec3d.Y_AXIS)
        val forward = orientationWorld.rotate(Vec3d.Z_AXIS)
        return Triple(right, up, forward)
    }
}

/**
 * Bedrock 骨骼 OBB 零滞后实时对齐器：
 * 直接复用多体物理本步输出的世界变换（车体、炮塔、炮管、负重轮），
 * 杜绝动画骨骼与物理碰撞箱之间的 1~2 tick 视觉滞后与炮口错位。
 */
object BedrockBoneObbAligner {

    /**
     * 将定义在骨骼局部空间中的 OBB 与炮口锚点，严格按照该骨骼的世界变换投影至世界空间。
     */
    fun alignObb(localObb: BoneLocalObb, boneWorldTransform: Transformd): AlignedWorldObb {
        val worldCenter = boneWorldTransform.transformPoint(localObb.centerLocal)
        return AlignedWorldObb(
            boneName = localObb.boneName,
            centerWorld = worldCenter,
            halfExtents = localObb.halfExtents,
            orientationWorld = boneWorldTransform.rotation.normalized(),
        )
    }

    /**
     * 通过“根底盘世界变换 + 炮塔方向角 + 炮管俯仰角”精确组合炮管世界位姿与炮口世界坐标/射向，
     * 保证炮弹发射口与渲染炮管 100% 重合。
     */
    fun computeBarrelAndMuzzleTransform(
        hullWorld: Transformd,
        turretPivotInHull: Vec3d,
        turretYawRad: Double,
        barrelPivotInTurret: Vec3d,
        barrelPitchRad: Double,
        muzzleOffsetInBarrel: Vec3d,
    ): Pair<Transformd, Transformd> {
        val turretRotLocal = Quatd.fromAxisAngle(Vec3d.Y_AXIS, turretYawRad)
        val turretWorldPos = hullWorld.transformPoint(turretPivotInHull)
        val turretWorldRot = (hullWorld.rotation * turretRotLocal).normalized()
        val turretWorld = Transformd(turretWorldPos, turretWorldRot)

        val barrelRotLocal = Quatd.fromAxisAngle(Vec3d.X_AXIS, barrelPitchRad)
        val barrelWorldPos = turretWorld.transformPoint(barrelPivotInTurret)
        val barrelWorldRot = (turretWorld.rotation * barrelRotLocal).normalized()
        val barrelWorld = Transformd(barrelWorldPos, barrelWorldRot)

        val muzzleWorldPos = barrelWorld.transformPoint(muzzleOffsetInBarrel)
        val muzzleWorld = Transformd(muzzleWorldPos, barrelWorldRot)
        return barrelWorld to muzzleWorld
    }
}
