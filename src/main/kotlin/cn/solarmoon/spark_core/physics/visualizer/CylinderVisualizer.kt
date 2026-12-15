package cn.solarmoon.spark_core.physics.visualizer

import cn.solarmoon.spark_core.physics.body.isColliding
import cn.solarmoon.spark_core.physics.level.PhysicsLevel
import cn.solarmoon.spark_core.util.toVector3f
import com.jme3.bullet.collision.PhysicsCollisionObject
import com.jme3.bullet.collision.shapes.CollisionShape
import com.jme3.bullet.collision.shapes.CylinderCollisionShape
import com.mojang.blaze3d.vertex.PoseStack
import net.minecraft.client.Minecraft
import net.minecraft.client.renderer.MultiBufferSource
import net.minecraft.client.renderer.RenderType
import net.minecraft.world.phys.Vec3
import org.joml.Matrix4f
import org.joml.Vector3f
import java.awt.Color
import kotlin.math.cos
import kotlin.math.sin

class CylinderVisualizer : ShapeVisualizer {
    override fun render(
        level: PhysicsLevel,
        body: PhysicsCollisionObject,
        transform: Matrix4f,
        shape: CollisionShape,
        mc: Minecraft,
        camPos: Vec3,
        poseStack: PoseStack,
        bufferSource: MultiBufferSource,
        partialTicks: Float,
    ) {
        if (shape is CylinderCollisionShape) {
            val halfExtents = shape.getHalfExtents(null).toVector3f()
            val axis = shape.axis
            val radius = when (axis) {
                0 -> maxOf(halfExtents.y, halfExtents.z)
                1 -> maxOf(halfExtents.x, halfExtents.z)
                2 -> maxOf(halfExtents.x, halfExtents.y)
                else -> maxOf(halfExtents.y, halfExtents.z)
            }
            val color = if (body.isColliding) Color.RED.rgb else Color.WHITE.rgb
            renderCylinderWireframe(transform, radius, shape.height, axis, color, poseStack, bufferSource)
        }
    }

    companion object {
        fun renderCylinderWireframe(
            transform: Matrix4f,
            radius: Float,
            height: Float,
            axis: Int,
            color: Int,
            poseStack: PoseStack,
            bufferSource: MultiBufferSource,
            segments: Int = 16,
        ) {
            val buffer = bufferSource.getBuffer(RenderType.lines())
            val pose = poseStack.last()
            val topOffset = when (axis) {
                0 -> Vector3f(height / 2f, 0f, 0f)
                1 -> Vector3f(0f, height / 2f, 0f)
                2 -> Vector3f(0f, 0f, height / 2f)
                else -> Vector3f(0f, height / 2f, 0f)
            }
            SphereVisualizer.renderCircle(transform, radius, axis, topOffset, segments, color, poseStack, buffer)
            val bottomOffset = Vector3f(topOffset).negate()
            SphereVisualizer.renderCircle(transform, radius, axis, bottomOffset, segments, color, poseStack, buffer)

            val step = (segments / 4).coerceAtLeast(1)
            for (i in 0 until segments step step) {
                val angle = 2f * Math.PI.toFloat() * i / segments
                val topPoint = when (axis) {
                    0 -> Vector3f(height / 2f, radius * cos(angle), radius * sin(angle))
                    1 -> Vector3f(radius * cos(angle), height / 2f, radius * sin(angle))
                    2 -> Vector3f(radius * cos(angle), radius * sin(angle), height / 2f)
                    else -> Vector3f(radius * cos(angle), height / 2f, radius * sin(angle))
                }
                val bottomPoint = when (axis) {
                    0 -> Vector3f(-height / 2f, radius * cos(angle), radius * sin(angle))
                    1 -> Vector3f(radius * cos(angle), -height / 2f, radius * sin(angle))
                    2 -> Vector3f(radius * cos(angle), radius * sin(angle), -height / 2f)
                    else -> Vector3f(radius * cos(angle), -height / 2f, radius * sin(angle))
                }
                val from = transform.transformPosition(topPoint, Vector3f())
                val to = transform.transformPosition(bottomPoint, Vector3f())
                buffer.emitLineSegment(pose, from, to, color)
            }
        }
    }
}
