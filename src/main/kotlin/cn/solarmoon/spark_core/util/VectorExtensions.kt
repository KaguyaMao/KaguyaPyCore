package cn.solarmoon.spark_core.util

import org.joml.Vector3f

fun Vector3f.copy(): Vector3f = Vector3f(x, y, z)

fun com.jme3.math.Vector3f.toVector3f(): Vector3f = Vector3f(x, y, z)
