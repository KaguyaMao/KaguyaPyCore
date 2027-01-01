use rapier3d::geometry::{ColliderHandle, SolverFlags};
use rapier3d::glamx::{DVec3, Vec3};
use rapier3d::pipeline::PairFilterContext;
use rapier3d::pipeline::{ContactModificationContext, PhysicsHooks};
use std::collections::{HashMap, HashSet};
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

/// 绑定到单个负重轮/履带碰撞体上的快速索引元数据。
#[derive(Copy, Clone, Debug)]
pub struct ColliderDriveMeta {
    pub tree_key: u64,
    pub group_id: i32,
    pub drive_enabled: bool,
}

/// 同侧履带共享摩擦预算与各向异性驱动运行态（1:1 对齐 SBW `contact_friction.h`）。
#[derive(Debug)]
pub struct FrictionGroupRuntime {
    pub target_surface_speed: f32,
    pub steady_surface_speed: f32,
    pub hull_up_world: Vec3,
    pub base_velocity: Vec3,
    pub max_total_drive_force: f32,
    pub longitudinal_friction: f32,
    pub lateral_friction: f32,
    /// 旧字段保留兼容（passive/coast 标志）；新逻辑以 `passive` 与 `drive_sign` 为准。
    pub one_way_drive: bool,
    /// 单向主动驱动符号（+1 前进、-1 倒车、0 双边完整摩擦锥）。
    pub drive_sign: i8,
    /// 单向主动驱动时的反向滚动阻力系数（SBW 默认 0.03）。
    pub rolling_ratio: f32,
    /// 松油自由滑行标志（零主动传送带速度，保留稳定各向异性切向标架）。
    pub passive: bool,
    /// 全局唯一的求解器共享预算分组 ID（> 0）。
    pub solver_group_id: u32,
    /// 本步车体前向单位向量（由世界步前从底盘姿态同步）。
    pub hull_forward_world: Vec3,
    /// 本步车体右向单位向量。
    pub hull_right_world: Vec3,
    /// 本步用于计算单点等效法向载荷的参考重力（保留作兜底统计）。
    pub reference_group_load_n: f32,
    /// 上一子步统计到的活跃接地接触点数。
    pub prev_contact_count: u32,
    /// 本子步原子累加的接触点数。
    pub curr_contact_count: AtomicU32,
}

impl FrictionGroupRuntime {
    pub fn new(reference_group_load_n: f32, solver_group_id: u32) -> Self {
        Self {
            target_surface_speed: 0.0,
            steady_surface_speed: 0.0,
            hull_up_world: Vec3::Y,
            base_velocity: Vec3::ZERO,
            max_total_drive_force: 180_000.0,
            longitudinal_friction: 2.5,
            lateral_friction: 1.15,
            one_way_drive: false,
            drive_sign: 0,
            rolling_ratio: 0.03,
            passive: false,
            solver_group_id,
            hull_forward_world: Vec3::Z,
            hull_right_world: Vec3::X,
            reference_group_load_n: reference_group_load_n.max(1000.0),
            prev_contact_count: 1,
            curr_contact_count: AtomicU32::new(0),
        }
    }

    /// During compression solve (v_base + rate * hull_up) · normal = 0. Cancel only
    /// the apparent overspeed at the rising contact. Keep the signed speed cap on flat
    /// ground and when already moving too fast. Coasting/crest unload sends a zero cap.
    fn drive_contact_target(&self, normal: Vec3, tangent: Vec3) -> f32 {
        let target = self.target_surface_speed;
        let limit = self.steady_surface_speed;
        if self.passive || self.one_way_drive || normal.y >= 0.995 || target * limit <= 0.0 || !limit.is_finite() {
            return target;
        }
        let v = self.base_velocity;
        let projected = v.dot(tangent);
        let direction = target.signum();
        let base_target = if (projected - target) * direction > 0.0 {
            direction * projected.abs().min(limit.abs())
        } else {
            target
        };
        if v.x.hypot(v.z) > limit.abs() + 0.65 {
            return base_target;
        }
        let into_surface = -v.dot(normal);
        let up_normal = self.hull_up_world.dot(normal);
        let up_tangent = self.hull_up_world.dot(tangent);
        let mut speed = projected;
        if into_surface > 1.0e-4 && up_normal >= MIN_SUPPORT_NORMAL_Y && up_tangent.abs() > 1.0e-4 {
            speed += (into_surface / up_normal).min(24.0) * up_tangent;
        }
        if speed.is_finite() && (speed - base_target) * direction > 0.0 {
            speed
        } else {
            base_target
        }
    }

    pub fn roll_substep_counter(&mut self) {
        let counted = self.curr_contact_count.swap(0, Ordering::Relaxed);
        self.prev_contact_count = counted.max(1);
    }
}

const MESH_MARGIN: f32 = 0.0001;
const RIDGE_TOLERANCE_M: f64 = 0.045;
const FACE_ALIGNED_COS: f32 = 0.9999;

pub struct TerrainContact {
    pub edges: Arc<[TerrainRidge]>,
    pub overturned: bool,
}

/// World coordinates are independent of Rapier's local origin shifts.
pub struct TerrainRidge {
    start: DVec3,
    delta: DVec3,
    min: DVec3,
    max: DVec3,
}

impl TerrainRidge {
    pub fn new(start: DVec3, end: DVec3) -> Self {
        let margin = DVec3::splat(RIDGE_TOLERANCE_M);
        Self {
            start,
            delta: end - start,
            min: start.min(end) - margin,
            max: start.max(end) + margin,
        }
    }

    fn near(&self, point: DVec3) -> bool {
        if point.cmplt(self.min).any() || point.cmpgt(self.max).any() {
            return false;
        }
        let len_sq = self.delta.length_squared();
        let t = if len_sq > 1.0e-12 {
            ((point - self.start).dot(self.delta) / len_sq).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let foot = self.start + self.delta * t;
        point.distance_squared(foot) <= RIDGE_TOLERANCE_M * RIDGE_TOLERANCE_M
    }
}

/// Rapier stores one normal per manifold. Preserve it if any member sits on a true crest.
fn correct_support_seam(
    rigid: &mut rapier3d::pipeline::ModifiableManifold<'_>,
    terrain_first: bool,
    face: Vec3,
    outward: Vec3,
    origin: DVec3,
    ridges: &[TerrainRidge],
    contact_skin: f32,
) {
    for point in rigid.solver_contacts.iter() {
        let anchor = if terrain_first {
            point.anchor1
        } else {
            point.anchor2
        };
        let check = origin + anchor.as_dvec3() + face.as_dvec3() * f64::from(MESH_MARGIN);
        if ridges.iter().any(|ridge| ridge.near(check)) {
            return;
        }
    }
    let shift = (face - outward) * MESH_MARGIN;
    *rigid.normal = if terrain_first { face } else { -face };
    for point in rigid.solver_contacts.iter_mut() {
        if terrain_first {
            point.anchor1 += shift;
        } else {
            point.anchor2 += shift;
        }
        // Rapier gives us uninflated anchors, but expects a skin-adjusted solver distance.
        point.dist = (point.anchor2 - point.anchor1).dot(*rigid.normal) - contact_skin;
    }
}

const MIN_SUPPORT_NORMAL_Y: f32 = 0.447_113_6; // cos(atan(2)) - 1e-4（最高仅支持 2:1 = 63.4° 真实可爬坡面）
const MIN_EDGE_TRANSITION_NORMAL_Y: f32 = 0.38; // 仅允许在有效坡顶温和过渡棱角处平滑衔接，严禁垂直/近垂直撞墙面借顶面偷渡爬墙
const MIN_CLIMB_BITE_NORMAL_Y: f32 = 0.22; // 陡沟沿/矮坎棱角履刺咬合门槛（约 77°）
const WALL_SLIDE_FRICTION: f32 = 0.10; // 1:1 对齐 SBW 垂直墙被动滑动摩擦，松油后车头顺滑回落不粘墙
const WALL_TRACK_FRICTION: f32 = 0.56; // 旋转履带顶垂直硬墙的真实动摩擦上限（可自然蹭起车头 ~9°~13°，绝不翻越 2m+ 垂直墙）
const CLIMB_BITE_FRICTION: f32 = 0.95; // 陡沟沿/暴露棱角向上咬合履刺摩擦上限
const WALL_TRACK_MAX_SPEED_MPS: f32 = 2.0; // 垂直墙面履带摩擦切向线速度上限（沉稳蹭起不弹射）
const CLIMB_BITE_MAX_SPEED_MPS: f32 = 4.0; // 陡沟沿向上爬出线速度上限
const WALL_PITCH_FADE_START_SIN: f32 = 0.085; // 约 4.9° 仰角起平滑衰减垂直墙向上摩擦
const WALL_PITCH_FADE_END_SIN: f32 = 0.175; // 约 10.1° 仰角彻底归零，车头明显蹭起且严格阻止前导轮挂上 2m+ 无坡墙顶

fn has_support(normal_y: f32, face_y: f32) -> bool {
    normal_y >= MIN_SUPPORT_NORMAL_Y
        || (normal_y >= MIN_EDGE_TRANSITION_NORMAL_Y && face_y >= MIN_SUPPORT_NORMAL_Y)
}

fn belt_direction(normal: Vec3, axle: Vec3, forward: Vec3) -> Option<Vec3> {
    let direction = axle.cross(normal);
    let alignment = direction.dot(forward);
    if !alignment.is_finite() || direction.length_squared() < 1.0e-10 || alignment.abs() < 1.0e-8 {
        return None;
    }
    Some(direction.normalize() * alignment.signum())
}

/// 连续无奇点的全角履带切向矢量（右手系 `right(+X) × ground_normal`）：
/// - 水平地面 `n=(0,+1,0)` -> `(0,0,+1)` 向前；
/// - 前方垂直墙 `n=(0,0,-1)` -> `(0,+1,0)` 竖直向上（前进时履带前缘向上卷）；
/// - 后方垂直墙 `n=(0,0,+1)` -> `(0,-1,0)`（倒车乘以负速度同样竖直向上）；
/// - 侧面垂直墙 `n=(±1,0,0)` -> `None`（绝不向侧面墙制造向上爬力）。
fn belt_continuous_direction(normal: Vec3, right_axis: Vec3) -> Option<Vec3> {
    let direction = right_axis.cross(normal);
    let len_sq = direction.length_squared();
    if !len_sq.is_finite() || len_sq < 1.0e-4 {
        return None;
    }
    Some(direction / len_sq.sqrt())
}

/// Per-vehicle terrain filtering, contact normals and belt traction in the native solver.
pub struct SparkContactHooks<'a> {
    /// Only conflicting variants and generated ramp tiles need an owner filter.
    pub terrain_owners: &'a HashMap<ColliderHandle, HashSet<u128>>,
    pub terrain_contacts: &'a HashMap<u128, TerrainContact>,
    pub origin: DVec3,
    pub collider_meta: &'a HashMap<u128, ColliderDriveMeta>,
    pub groups: &'a HashMap<(u64, i32), FrictionGroupRuntime>,
}

impl<'a> PhysicsHooks for SparkContactHooks<'a> {
    fn filter_contact_pair(&self, context: &PairFilterContext) -> Option<SolverFlags> {
        let (tile, other) = if context.rigid_body1.is_none() {
            (context.collider1, context.collider2)
        } else {
            (context.collider2, context.collider1)
        };
        if let Some(allowed) = self.terrain_owners.get(&tile) {
            let id = context.colliders.get(other)?.user_data;
            if !allowed.contains(&id) {
                return None;
            }
        }
        Some(SolverFlags::COMPUTE_RIGID_IMPULSES)
    }

    fn modify_solver_contacts(&self, context: &mut ContactModificationContext) {
        let col1 = context.colliders.get(context.collider1);
        let col2 = context.colliders.get(context.collider2);
        let ud1 = col1.map(|c| c.user_data).unwrap_or(0);
        let ud2 = col2.map(|c| c.user_data).unwrap_or(0);

        // 0. 静态 TriMesh 地形单向正面几何保护（对车体底盘、负重轮、炮塔/炮管全部生效）：
        // 防止重型载具在斜装甲楔入墙角或高速冲击时，球心/顶点略微压过 0 厚度纸片平面触发背面法线翻转
        // （例如把车向下踹进地下虚空或反向吸入墙体内部）。真实桥底/拱门的外法线本身朝下，完全不受影响。
        let trimesh_tri_info_for_body = if let Some(c1) = col1 {
            c1.shape().as_trimesh().and_then(|tm| {
                let tri_idx = context.rigid()?.manifold.subshape1;
                let tri = tm.triangle(tri_idx);
                let n_local = tri.normal()?;
                let pos = c1.position();
                let a = pos.transform_point(tri.a);
                let b = pos.transform_point(tri.b);
                let c = pos.transform_point(tri.c);
                let max_y = a.y.max(b.y).max(c.y);
                Some((true, (pos.rotation * n_local).normalize_or_zero(), max_y))
            })
        } else {
            None
        }
        .or_else(|| {
            col2.and_then(|c2| {
                c2.shape().as_trimesh().and_then(|tm| {
                    let tri_idx = context.rigid()?.manifold.subshape2;
                    let tri = tm.triangle(tri_idx);
                    let n_local = tri.normal()?;
                    let pos = c2.position();
                    let a = pos.transform_point(tri.a);
                    let b = pos.transform_point(tri.b);
                    let c = pos.transform_point(tri.c);
                    let max_y = a.y.max(b.y).max(c.y);
                    Some((false, (pos.rotation * n_local).normalize_or_zero(), max_y))
                })
            })
        });
        let trimesh_face_normal_for_body =
            trimesh_tri_info_for_body.map(|(first, face_n, _)| (first, face_n));

        let support = trimesh_face_normal_for_body
            .and_then(|(first, _)| self.terrain_contacts.get(if first { &ud2 } else { &ud1 }));
        if let Some((tm_is_first, face_n)) = trimesh_face_normal_for_body {
            if face_n.length_squared() > 0.5 {
                if let Some(rigid) = context.rigid_mut() {
                    // 约定 outward_n 为从地形 TriMesh 指向载具的方向
                    let outward_n = if tm_is_first {
                        *rigid.normal
                    } else {
                        -*rigid.normal
                    };
                    let alignment = outward_n.dot(face_n);
                    if face_n.y > 0.1 && alignment > 0.0 && alignment < FACE_ALIGNED_COS {
                        if let (Some(policy), Some(a), Some(b)) = (support, col1, col2) {
                            correct_support_seam(
                                rigid,
                                tm_is_first,
                                face_n,
                                outward_n,
                                self.origin,
                                &policy.edges,
                                a.contact_skin() + b.contact_skin(),
                            );
                        }
                    } else if alignment < -0.15_f32 {
                        *rigid.normal = if tm_is_first { face_n } else { -face_n };
                        for sc in rigid.solver_contacts.iter_mut() {
                            sc.dist = (-sc.dist.abs()).min(-0.002_f32);
                        }
                    }
                }
            }
        }

        let (meta, is_first) = if let Some(m) = self.collider_meta.get(&ud1) {
            (*m, true)
        } else if let Some(m) = self.collider_meta.get(&ud2) {
            (*m, false)
        } else {
            // Active chassis slides on all terrain faces until it tips over. Other colliders
            // retain the backend's existing material rules.
            if let Some(hull) = support {
                if !hull.overturned {
                    if let Some(rigid) = context.rigid_mut() {
                        *rigid.friction = 0.05;
                    }
                }
                return;
            }
            if let Some(rigid) = context.rigid_mut() {
                let is_col1_static = col1.map(|c| c.parent().is_none()).unwrap_or(false);
                let is_col2_static = col2.map(|c| c.parent().is_none()).unwrap_or(false);
                if is_col1_static != is_col2_static {
                    let gn = if is_col1_static {
                        *rigid.normal
                    } else {
                        -*rigid.normal
                    };
                    if gn.y >= 0.25_f32 && gn.y < 0.96_f32 {
                        *rigid.friction = (*rigid.friction).min(0.05_f32);
                    }
                }
            }
            return;
        };

        if !meta.drive_enabled || meta.group_id <= 0 {
            return;
        }
        let Some(group) = self.groups.get(&(meta.tree_key, meta.group_id)) else {
            return;
        };

        let Some(rigid) = context.rigid_mut() else {
            return;
        };

        // 0.5 圆柱负重轮跨越无建坡沟沿/低矮凸棱时的解析几何法线修复：
        // 当圆柱轮底缘仅略低于沟对岸顶面（轮心高度 wheel_c.y 严格高于垂直壁三角形顶边 tri_max_y + 0.05 m），
        // 且碰撞发生在真实暴露的顶部凸棱（policy.edges）上时，Parry 对垂直壁三角形可能退化给出纯水平撞墙法线 (0,0,-1)，
        // 导致 1 cm 微小下沉就砸出数百 kN·s 刚性撞墙冲量把重坦瞬间刹停。
        // 严格按欧氏几何：将接触法线纠正为从壁顶棱边指向圆柱轴心的真实径向法线，同时绝不对 1~4 格高墙生效！
        if let (Some((tm_is_first, face_n, tri_max_y)), Some(policy)) =
            (trimesh_tri_info_for_body, support)
        {
            if !policy.overturned && face_n.y < 0.25 && face_n.y > -0.25 {
                let outward_n = if tm_is_first {
                    *rigid.normal
                } else {
                    -*rigid.normal
                };
                if outward_n.y < 0.25 {
                    let wheel_col_opt = if is_first { col1 } else { col2 };
                    if let Some(wheel_col) = wheel_col_opt {
                        let cyl_radius_opt = wheel_col
                            .shape()
                            .as_round_cylinder()
                            .map(|rc| rc.inner_shape.radius + rc.border_radius)
                            .or_else(|| wheel_col.shape().as_cylinder().map(|c| c.radius));
                        if let Some(cyl_radius) = cyl_radius_opt {
                            let wheel_center = wheel_col.position().translation;
                            let contact_skin = col1.map(|c| c.contact_skin()).unwrap_or(0.0)
                                + col2.map(|c| c.contact_skin()).unwrap_or(0.0);
                            // 纯欧氏几何修正（仅针对跨深沟/矮棱暴露顶棱，绝不在高仰角顶 2m+ 墙时帮前导轮挂上墙顶）：
                            // 当圆柱负重轮跨越 1~3.5+ 格深沟时（车身处于水平或微低头状态 `hull_forward.y <= 0.14`），
                            // 车头轻度低头可能使前轮心落至沟沿顶棱附近 (`wheel_center.y > tri_max_y - 0.22 * cyl_radius`)，
                            // Parry 对垂直沟壁三角形会退化给出纯水平撞墙法线 `(0,0,-1)` 导致 100+ kN·s 硬撞刹停。
                            if group.hull_forward_world.y <= 0.14
                                && wheel_center.y > tri_max_y - cyl_radius * 0.22
                                && !rigid.solver_contacts.is_empty()
                            {
                                let mut near_exposed_lip = false;
                                let mut avg_edge_pt = Vec3::ZERO;
                                let mut count = 0u32;
                                for sc in rigid.solver_contacts.iter() {
                                    let wall_anchor = if tm_is_first {
                                        sc.anchor1
                                    } else {
                                        sc.anchor2
                                    };
                                    let lip_local =
                                        Vec3::new(wall_anchor.x, tri_max_y, wall_anchor.z);
                                    let lip_world = self.origin + lip_local.as_dvec3();
                                    if policy.edges.iter().any(|r| r.near(lip_world)) {
                                        near_exposed_lip = true;
                                    }
                                    avg_edge_pt += lip_local;
                                    count += 1;
                                }
                                if near_exposed_lip && count > 0 {
                                    let edge_pt = avg_edge_pt / (count as f32);
                                    let axle = group.hull_right_world.normalize_or_zero();
                                    let to_center = wheel_center - edge_pt;
                                    let radial = if axle.length_squared() > 0.5 {
                                        to_center - axle * to_center.dot(axle)
                                    } else {
                                        to_center
                                    };
                                    let radial_len = radial.length();
                                    if radial_len > 1.0e-4 {
                                        // 当轮心位于空侧（radial·face_n >= 0）时，采用精确欧氏径向法线滚上沟沿；
                                        // 当轮心已越过顶棱处于顶面正上方（radial·face_n < 0）时，剥离朝向块体内部的寄生水平分量，
                                        // 还原为真实顶面支撑法线，避免圆柱前后缘擦过侧壁顶边被 Parry 退化为纯水平撞墙急刹。
                                        let face_proj = radial.dot(face_n);
                                        let clamped_radial = if face_proj < 0.0 {
                                            radial - face_n * face_proj
                                        } else {
                                            radial
                                        };
                                        let clamped_len = clamped_radial.length();
                                        if clamped_len > 1.0e-4 {
                                            let raw_true = clamped_radial / clamped_len;
                                            // 当跨 2.5~3.0 m 宽深沟低头致轮心刚好擦过顶棱高度时，
                                            // 真实履带外包络（前斜履带段 + 圆柱圆角）作用在沟沿上的合成法线仰角不低于 MIN_CLIMB_BITE_NORMAL_Y，
                                            // 既平滑解除伪水平撞死，又绝不影响任何 1~4 m 高墙（已被 wheel_center.y 门控 100% 隔绝）。
                                            let n_true = if raw_true.y >= MIN_CLIMB_BITE_NORMAL_Y {
                                                raw_true
                                            } else {
                                                let horiz = Vec3::new(raw_true.x, 0.0, raw_true.z)
                                                    .normalize_or_zero();
                                                let min_y = MIN_CLIMB_BITE_NORMAL_Y + 0.06;
                                                let h_scale = (1.0 - min_y * min_y).sqrt();
                                                (horiz * h_scale + Vec3::Y * min_y).normalize_or_zero()
                                            };
                                            if n_true.y >= MIN_CLIMB_BITE_NORMAL_Y {
                                                *rigid.normal =
                                                    if tm_is_first { n_true } else { -n_true };
                                                for sc in rigid.solver_contacts.iter_mut() {
                                                    let old_dist = sc.dist;
                                                    let wall_anchor = if tm_is_first {
                                                        sc.anchor1
                                                    } else {
                                                        sc.anchor2
                                                    };
                                                    let lip_local = Vec3::new(
                                                        wall_anchor.x,
                                                        tri_max_y,
                                                        wall_anchor.z,
                                                    );
                                                    let pt_to_c = wheel_center - lip_local;
                                                    let pt_rad = if axle.length_squared() > 0.5 {
                                                        pt_to_c - axle * pt_to_c.dot(axle)
                                                    } else {
                                                        pt_to_c
                                                    };
                                                    let slice_center = lip_local + pt_rad;
                                                    let new_wheel_anchor =
                                                        slice_center - n_true * cyl_radius;
                                                    let rad_dist = if face_proj < 0.0 {
                                                        (wheel_center.y - tri_max_y) - cyl_radius
                                                    } else {
                                                        pt_rad.length() - cyl_radius
                                                    };
                                                    if tm_is_first {
                                                        sc.anchor1 = lip_local;
                                                        sc.anchor2 = new_wheel_anchor;
                                                    } else {
                                                        sc.anchor2 = lip_local;
                                                        sc.anchor1 = new_wheel_anchor;
                                                    }
                                                    sc.dist = (rad_dist - contact_skin)
                                                        .max(old_dist)
                                                        .max(-0.012)
                                                        .min(0.0);
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        // 约定 `ground_normal` 指向从地面推向车轮的上方方向
        let raw_n = *rigid.normal;
        let ground_normal = if is_first { -raw_n } else { raw_n };
        let slope_cos = ground_normal.y;

        // 1. 统计活跃接触点数（仅对可支撑地面计数）
        let pts = rigid.solver_contacts.len() as u32;
        if pts == 0 {
            return;
        }

        // 真实履带接触分类：
        // 1) 可支撑坡面（supported，坡度 <= 63.4°）：完整各向异性履带驱动与侧向履刺抓地；
        // 2) 陡峭沟沿与垂直墙面（!supported，坡度 > 63.4°）：
        //    运转中的履带顶压在墙面/陡沟壁时具有真实向上的库仑摩擦力（可自然把车头蹭起约 12°~26° 并助前轮爬出深沟），
        //    但受墙面有限动摩擦系数与车身仰角衰减包络（~20° 开始衰减，~31° 归零）约束，绝不可能直立翻越 3~4 格垂直高墙；
        //    松油/刹车或向下滑时零向上驱动且保持温和滑动摩擦，车头自然回落且绝不卡死沟壁。
        let (supported, tangent) = if support.is_some() {
            let face_y = trimesh_face_normal_for_body.map_or(0.0, |(_, n)| n.y);
            (
                has_support(slope_cos, face_y),
                belt_direction(
                    ground_normal,
                    group.hull_right_world,
                    group.hull_forward_world,
                ),
            )
        } else {
            // Do not change legacy friction groups that have no tracked terrain controller.
            let n = raw_n.normalize_or_zero();
            let projected = group.hull_forward_world - n * group.hull_forward_world.dot(n);
            let length = projected.length();
            let tangent = if length > 1e-4 {
                projected / length
            } else {
                Vec3::ZERO
            };
            (slope_cos >= MIN_SUPPORT_NORMAL_Y, Some(tangent))
        };
        let overturned = support.is_some_and(|policy| policy.overturned);
        let sign = if is_first { -1.0_f32 } else { 1.0_f32 };

        if overturned {
            *rigid.friction = WALL_SLIDE_FRICTION;
            *rigid.restitution = 0.0;
            *rigid.anisotropic_friction = rapier3d::geometry::AnisotropicContactFriction::default();
            for sc in rigid.solver_contacts.iter_mut() {
                sc.tangent_velocity = Vec3::ZERO;
            }
            return;
        }

        if !supported {
            // 陡沟沿（>= 0.22）与垂直墙面（< 0.22）统一按连续无奇点履带切向计算真实向上摩擦力
            let wall_dir = if support.is_some() {
                belt_continuous_direction(ground_normal, group.hull_right_world)
            } else {
                None
            };
            let raw_target = group.target_surface_speed;
            let steady_target = group.steady_surface_speed;
            // 顶墙零速堵转时 `TrackedDriveController` 下发的单步增量目标速度约为 `a*dt ≈ 0.05 m/s`，
            // 因此以 `0.015 m/s` 识别主动驱动意图，并以油门对应的 `steady_surface_speed` 作为真实履带打滑线速度参考。
            let drive_ref = if steady_target.is_finite()
                && steady_target.abs() > raw_target.abs()
                && (raw_target * steady_target >= 0.0)
            {
                steady_target
            } else {
                raw_target
            };
            let target_sign = if raw_target.is_finite() && raw_target > 0.015 {
                1.0_f32
            } else if raw_target.is_finite() && raw_target < -0.015 {
                -1.0_f32
            } else {
                0.0_f32
            };
            if let Some(w_tan) = wall_dir {
                // 仅当主动驱动推动履带沿陡面/垂直墙面**向上**滚动（w_tan.y * target_sign > 0.15）时赋予有界库仑摩擦
                if !group.passive
                    && target_sign != 0.0
                    && drive_ref.is_finite()
                    && (w_tan.y * target_sign) > 0.15
                {
                    let is_steep_lip = slope_cos >= MIN_CLIMB_BITE_NORMAL_Y;
                    let pitch_sin = group.hull_forward_world.y * target_sign;
                    let diving_into_trench = pitch_sin < -0.02;
                    let incline_scale = if is_steep_lip || diving_into_trench {
                        // 陡沟沿咬合或车头下探深沟时保持强劲向上履带摩擦拉出（车头向下绝不可能翻越垂直高墙）
                        ((0.68 - pitch_sin) / 0.24).clamp(0.0, 1.0)
                    } else {
                        // 水平/抬头顶垂直墙面：约 5° 起平滑衰减、10° 归零，车头明显蹭起但严格阻止 2m+ 无坡垂直墙翻越
                        ((WALL_PITCH_FADE_END_SIN - pitch_sin)
                            / (WALL_PITCH_FADE_END_SIN - WALL_PITCH_FADE_START_SIN))
                            .clamp(0.0, 1.0)
                    };
                    if incline_scale > 0.02 {
                        let base_mu = if is_steep_lip {
                            group.longitudinal_friction.min(CLIMB_BITE_FRICTION)
                        } else if diving_into_trench {
                            group.longitudinal_friction.min(0.85)
                        } else {
                            group.longitudinal_friction.min(WALL_TRACK_FRICTION)
                        };
                        let eff_mu = base_mu * incline_scale;
                        let max_spd = if is_steep_lip || diving_into_trench {
                            CLIMB_BITE_MAX_SPEED_MPS
                        } else {
                            WALL_TRACK_MAX_SPEED_MPS * (0.35 + 0.65 * incline_scale)
                        };
                        let clamped_target = drive_ref.clamp(-max_spd, max_spd);
                        let desired_tangent_vel = w_tan * (sign * clamped_target);
                        *rigid.friction = eff_mu.max(WALL_SLIDE_FRICTION);
                        *rigid.restitution = 0.0;
                        *rigid.anisotropic_friction =
                            rapier3d::geometry::AnisotropicContactFriction {
                                enabled: true,
                                forward_tangent: w_tan,
                                mu_long: eff_mu.max(WALL_SLIDE_FRICTION),
                                mu_lat: WALL_SLIDE_FRICTION,
                                drive_sign: if target_sign > 0.0 { 1 } else { -1 },
                                rolling_ratio: 0.05,
                                group_id: 0,
                                group_max_force_n: 0.0,
                                body_is_first: is_first,
                            };
                        for sc in rigid.solver_contacts.iter_mut() {
                            sc.tangent_velocity = desired_tangent_vel;
                        }
                        return;
                    }
                }
            }
            *rigid.friction = WALL_SLIDE_FRICTION;
            *rigid.restitution = 0.0;
            *rigid.anisotropic_friction = rapier3d::geometry::AnisotropicContactFriction::default();
            for sc in rigid.solver_contacts.iter_mut() {
                sc.tangent_velocity = Vec3::ZERO;
            }
            return;
        }

        if tangent.is_none() {
            *rigid.friction = WALL_SLIDE_FRICTION;
            *rigid.restitution = 0.0;
            *rigid.anisotropic_friction = rapier3d::geometry::AnisotropicContactFriction::default();
            for sc in rigid.solver_contacts.iter_mut() {
                sc.tangent_velocity = Vec3::ZERO;
            }
            return;
        }
        let drive_tangent = tangent.unwrap_or_default();

        group.curr_contact_count.fetch_add(pts, Ordering::Relaxed);

        // 松油自由滑行（斜坡驻车与低速停车已由控制器无缝切入完整静摩擦锁地，不进 passive）：
        // 平地高速滑行保留自然厚重履带滚阻 + 完整侧向履刺抓地（过弯绝不侧滑失控）。
        if group.passive {
            let roll_mu = (group.rolling_ratio * 2.5).clamp(0.055, 0.085);
            *rigid.friction = roll_mu;
            *rigid.restitution = 0.0;
            *rigid.anisotropic_friction = rapier3d::geometry::AnisotropicContactFriction {
                enabled: true,
                forward_tangent: drive_tangent,
                mu_long: roll_mu,
                mu_lat: group.lateral_friction,
                drive_sign: 0,
                rolling_ratio: roll_mu,
                group_id: 0,
                group_max_force_n: 0.0,
                body_is_first: is_first,
            };
            for sc in rigid.solver_contacts.iter_mut() {
                sc.tangent_velocity = Vec3::ZERO;
            }
            return;
        }

        let target = if support.is_some() {
            group.drive_contact_target(ground_normal, drive_tangent)
        } else {
            group.target_surface_speed
        };
        let desired_tangent_vel = drive_tangent * (sign * target);

        // 1:1 对齐 SBW `contact_friction.h`：
        // - 纵向附着 `mu_long`（如 2.5）与侧向履刺 `mu_lat`（正常 1.15 / 原地差速 0.30）在求解器椭圆摩擦锥内完全解耦，
        //   彻底消除旧版 `min(mu_long, mu_lat)` 误把爬坡纵向砍死在 1.15、把原地转向纵向砍死在 0.30 的致命 Bug；
        // - `drive_sign`（±1/0）在求解器内执行单向主动驱动不对称界（反向仅 3% 滚动阻力），消除跨坡脚/隔行台阶前后轮互锁；
        // - `group_max_force_n` 在求解器内按每轮实时汇总的同侧真实法向冲量 sum(N_p) 与内部子步长 params.dt 动态分配！
        *rigid.friction = group.longitudinal_friction;
        *rigid.restitution = 0.0;
        *rigid.anisotropic_friction = rapier3d::geometry::AnisotropicContactFriction {
            enabled: true,
            forward_tangent: drive_tangent,
            mu_long: group.longitudinal_friction,
            mu_lat: group.lateral_friction,
            drive_sign: group.drive_sign,
            rolling_ratio: group.rolling_ratio,
            group_id: if group.max_total_drive_force > 0.0 {
                group.solver_group_id
            } else {
                0
            },
            group_max_force_n: group.max_total_drive_force,
            body_is_first: is_first,
        };
        for sc in rigid.solver_contacts.iter_mut() {
            sc.tangent_velocity = desired_tangent_vel;
        }
    }
}

#[cfg(test)]
mod ridge_tests {
    use super::*;

    #[test]
    fn support_needs_an_upward_contact_and_rejects_vertical_wall_edge_sneak() {
        assert!(has_support(0.4472136, 0.0));
        assert!(has_support(0.40, 0.4472136));
        // 严禁垂直/近垂直撞墙接触借顶面 face_y=1.0 偷渡成支撑面触发爬墙驱动！
        assert!(!has_support(0.20, 1.0));
        assert!(!has_support(0.05, 1.0));
        assert!(!has_support(0.0, 1.0));
        assert!(!has_support(0.4471, 0.4471));
        assert!(!has_support(-0.1, 1.0));
    }

    #[test]
    fn a_belt_cannot_drive_along_its_axle_or_up_a_vertical_front_wall() {
        let n = Vec3::new(0.2, 1.0, -2.0).normalize();
        let tangent = belt_direction(n, Vec3::X, Vec3::Z).unwrap();
        assert!(tangent.z > 0.0 && tangent.y > 0.0);
        assert!(tangent.dot(n).abs() < 1.0e-6);
        assert_eq!(tangent.x, 0.0);
        assert_eq!(belt_direction(Vec3::X, Vec3::X, Vec3::Z), None);
        assert_eq!(belt_direction(-Vec3::Z, Vec3::X, Vec3::Z), None);
    }

    #[test]
    fn suspension_projection_requires_an_active_drive_demand() {
        let mut g = FrictionGroupRuntime::new(100_000.0, 1);
        g.target_surface_speed = 3.1;
        g.steady_surface_speed = 15.0;
        g.base_velocity = Vec3::Z * 3.0;
        let n = Vec3::new(0.0, 1.0, -2.0).normalize();
        let t = Vec3::X.cross(n);
        assert!((g.drive_contact_target(n, t) - 3.0 * 5.0f32.sqrt()).abs() < 1e-5);
        assert_eq!(g.drive_contact_target(Vec3::Y, Vec3::Z), 3.1);
        g.one_way_drive = true;
        assert_eq!(g.drive_contact_target(n, t), 3.1);
        g.one_way_drive = false;
        g.steady_surface_speed = 0.0;
        assert_eq!(g.drive_contact_target(n, t), 3.1);
        g.steady_surface_speed = 2.0;
        assert_eq!(g.drive_contact_target(n, t), 3.1);
        g.steady_surface_speed = -15.0;
        g.target_surface_speed = -3.1;
        g.base_velocity = -Vec3::Z * 3.0;
        let reverse = Vec3::new(0.0, 1.0, 2.0).normalize();
        assert!(
            (g.drive_contact_target(reverse, Vec3::X.cross(reverse)) + 3.0 * 5.0f32.sqrt()).abs()
                < 1e-5
        );
    }

    #[test]
    fn tolerance_is_measured_to_a_finite_segment_in_world_space() {
        let a = DVec3::new(-10500.0, 81.0, 93100.0);
        let ridge = TerrainRidge::new(a, a + DVec3::X * 3.0);
        assert!(ridge.near(a + DVec3::new(1.0, 0.0449, 0.0)));
        assert!(!ridge.near(a + DVec3::new(1.0, 0.0451, 0.0)));
        assert!(!ridge.near(a + DVec3::new(3.04, 0.04, 0.0)));
        assert!(ridge.near(a - DVec3::X * 0.03));
        assert!(!ridge.near(a - DVec3::X * 0.06));
    }
}
