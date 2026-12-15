package cn.solarmoon.spark_core.physics.visualizer

import cn.solarmoon.spark_core.physics.body.isColliding
import cn.solarmoon.spark_core.physics.level.PhysicsLevel
import com.jme3.bullet.collision.PhysicsCollisionObject
import com.jme3.bullet.collision.shapes.CollisionShape
import com.jme3.bullet.collision.shapes.SphereCollisionShape
import com.mojang.blaze3d.vertex.PoseStack
import com.mojang.blaze3d.vertex.VertexConsumer
import net.minecraft.client.Minecraft
import net.minecraft.client.renderer.MultiBufferSource
import net.minecraft.client.renderer.RenderType
import net.minecraft.world.phys.Vec3
import org.joml.Matrix4f
import org.joml.Vector3f
import java.awt.Color
import kotlin.math.cos
import kotlin.math.sin

class SphereVisualizer : ShapeVisualizer {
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
        if (shape is SphereCollisionShape) {
            val color = if (body.isColliding) Color.RED.rgb else Color.WHITE.rgb
            renderSphereWireframe(transform, shape.radius, color, poseStack, bufferSource)
        }
    }

    companion object {
        fun renderSphereWireframe(
            transform: Matrix4f,
            radius: Float,
            color: Int,
            poseStack: PoseStack,
            bufferSource: MultiBufferSource,
            segments: Int = 16,
        ) {
            val buffer = bufferSource.getBuffer(RenderType.lines())
            renderCircle(transform, radius, 2, Vector3f(), segments, color, poseStack, buffer)
            renderCircle(transform, radius, 1, Vector3f(), segments, color, poseStack, buffer)
            renderCircle(transform, radius, 0, Vector3f(), segments, color, poseStack, buffer)
        }

        fun renderCircle(
            transform: Matrix4f,
            radius: Float,
            normalAxis: Int,
            centerOffset: Vector3f,
            segments: Int,
            color: Int,
            poseStack: PoseStack,
            buffer: VertexConsumer,
        ) {
            val pose = poseStack.last()
            for (i in 0 until segments) {
                val angle1 = 2f * Math.PI.toFloat() * i / segments
                val angle2 = 2f * Math.PI.toFloat() * (i + 1) / segments
                val from = transform.transformPosition(createCirclePoint(radius, angle1, normalAxis, centerOffset), Vector3f())
                val to = transform.transformPosition(createCirclePoint(radius, angle2, normalAxis, centerOffset), Vector3f())
                buffer.emitLineSegment(pose, from, to, color)
            }
        }

        private fun createCirclePoint(radius: Float, angle: Float, normalAxis: Int, centerOffset: Vector3f): Vector3f {
            val c = cos(angle) * radius
            val s = sin(angle) * radius
            return when (normalAxis) {
                0 -> Vector3f(centerOffset.x, centerOffset.y + c, centerOffset.z + s)
                1 -> Vector3f(centerOffset.x + c, centerOffset.y, centerOffset.z + s)
                else -> Vector3f(centerOffset.x + c, centerOffset.y + s, centerOffset.z)
            }
        }
    }
}
