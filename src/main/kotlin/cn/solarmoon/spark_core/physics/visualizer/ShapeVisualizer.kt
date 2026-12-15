package cn.solarmoon.spark_core.physics.visualizer

import cn.solarmoon.spark_core.physics.level.PhysicsLevel
import com.jme3.bullet.collision.PhysicsCollisionObject
import com.jme3.bullet.collision.shapes.CollisionShape
import com.mojang.blaze3d.vertex.PoseStack
import com.mojang.blaze3d.vertex.VertexConsumer
import net.minecraft.client.Minecraft
import net.minecraft.client.renderer.MultiBufferSource
import net.minecraft.world.phys.Vec3
import org.joml.Matrix4f
import org.joml.Vector3f

interface ShapeVisualizer {
    fun render(
        level: PhysicsLevel,
        body: PhysicsCollisionObject,
        transform: Matrix4f,
        shape: CollisionShape,
        mc: Minecraft,
        camPos: Vec3,
        poseStack: PoseStack,
        bufferSource: MultiBufferSource,
        partialTicks: Float,
    )
}

internal fun VertexConsumer.emitLineSegment(
    pose: PoseStack.Pose,
    from: Vector3f,
    to: Vector3f,
    argb: Int,
) {
    val normal = to.sub(from, Vector3f())
    if (normal.lengthSquared() < 1.0e-8f) normal.set(0f, 1f, 0f) else normal.normalize()
    val a = (argb ushr 24) and 0xFF
    val r = (argb ushr 16) and 0xFF
    val g = (argb ushr 8) and 0xFF
    val b = argb and 0xFF
    val alpha = if (a == 0) 255 else a
    vertex(pose.pose(), from.x, from.y, from.z)
        .color(r, g, b, alpha)
        .normal(pose.normal(), normal.x, normal.y, normal.z)
        .endVertex()
    vertex(pose.pose(), to.x, to.y, to.z)
        .color(r, g, b, alpha)
        .normal(pose.normal(), normal.x, normal.y, normal.z)
        .endVertex()
}
