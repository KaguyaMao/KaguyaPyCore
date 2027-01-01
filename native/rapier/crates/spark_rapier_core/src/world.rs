use crate::contact_hooks::{ColliderDriveMeta, FrictionGroupRuntime, SparkContactHooks};
use crate::origin::WorldOrigin;
use crate::contact_hooks::{TerrainRidge, TerrainContact};
use std::sync::Arc;
use rapier3d::dynamics::{
    CCDSolver, FrictionModel, GenericJoint, GenericJointBuilder, ImpulseJointSet,
    IntegrationParameters, IslandManager, JointAxesMask, JointAxis, MultibodyJointHandle,
    MultibodyJointSet, MultibodyWeightedRow, RigidBodyBuilder, RigidBodyHandle, RigidBodySet,
    SoftBodySet, SpringCoefficients, WeightedRowTerm,
};
use rapier3d::geometry::{
    BroadPhaseBvh, ColliderBuilder, ColliderHandle, ColliderSet, Group, InteractionGroups,
    InteractionTestMode, NarrowPhase, Ray, SharedShape, TriMeshFlags,
};
use rapier3d::glamx::{DVec3, Quat, Vec3};
use rapier3d::math::Pose;
use rapier3d::pipeline::{ActiveHooks, PhysicsPipeline, QueryFilter};
use slotmap::{Key, KeyData, SlotMap, new_key_type};
use std::collections::{HashMap, HashSet};
use std::time::Instant;

pub const JOINT_FIXED: i32 = 0;
pub const JOINT_PRISMATIC: i32 = 1;
pub const JOINT_REVOLUTE: i32 = 2;

pub const EVENT_KIND_HARD_IMPACT: i32 = 1;
pub const EVENT_KIND_QUARANTINED: i32 = 2;

pub const FLAG_GROUNDED: u32 = 1;
pub const FLAG_SLEEPING: u32 = 2;
pub const FLAG_QUARANTINED: u32 = 4;

new_key_type! {
    pub struct StaticHandle;
    pub struct TreeHandle;
}

#[derive(Clone, Debug)]
pub struct WorldConfig {
    pub gravity: DVec3,
    pub worker_threads: usize,
    pub solver_iterations: usize,
    pub impact_event_threshold_ns: f64,
}

impl Default for WorldConfig {
    fn default() -> Self {
        Self {
            gravity: DVec3::new(0.0, -9.80665, 0.0),
            worker_threads: 0,
            solver_iterations: 4,
            impact_event_threshold_ns: 8000.0,
        }
    }
}

#[derive(Clone, Debug)]
pub enum ShapeSpec {
    Box { hx: f64, hy: f64, hz: f64 },
    Sphere { radius: f64 },
    CapsuleY { radius: f64, half_height: f64 },
    CylinderX { radius: f64, half_width: f64 },
    Compound(Vec<([f64; 3], [f64; 4], ShapeSpec)>),
    ConvexHull(Vec<[f64; 3]>),
}

#[derive(Clone, Debug)]
pub struct LinkSpec {
    pub parent_index: i32,
    pub joint_kind: i32,
    pub anchor_parent: [f64; 3],
    pub anchor_child: [f64; 3],
    pub axis: [f64; 3],
    pub mass_kg: f64,
    pub inertia_diag: Option<[f64; 3]>,
    pub friction: f64,
    pub restitution: f64,
    pub lower_limit: f64,
    pub upper_limit: f64,
    pub spring_stiffness: f64,
    pub spring_damping: f64,
    pub rest_position: f64,
    pub max_motor_force: f64,
    pub armature: f64,
    pub collision_group: u32,
    pub collision_mask: u32,
    pub friction_group_id: i32,
    pub drive_enabled: bool,
    pub shape: ShapeSpec,
}

#[derive(Clone, Debug)]
pub struct MultiBodySpec {
    pub pos: [f64; 3],
    pub quat_xyzw: [f64; 4],
    pub base_mass_kg: f64,
    pub base_inertia_diag: Option<[f64; 3]>,
    pub base_friction: f64,
    pub base_restitution: f64,
    pub linear_damping: f64,
    pub angular_damping: f64,
    pub self_contacts_enabled: bool,
    pub base_shape: ShapeSpec,
    pub links: Vec<LinkSpec>,
}

#[derive(Clone, Debug)]
pub struct WeightedRowCmd {
    pub row_key: i32,
    pub terms: Vec<(i32, f64)>, // (link_index_0_based, weight)
    pub target_offset: f64,
    pub min_impulse: f64,
    pub max_impulse: f64,
    pub erp: f64,
    pub cfm: f64,
}

#[derive(Clone, Debug)]
pub struct PointWeightedRowCmd {
    pub row_key: i32,
    pub world_point: [f64; 3],
    pub lin_dir: [f64; 3],
    pub terms: Vec<(i32, f64)>,
    pub pos_error: f64,
    pub target_vel: f64,
    pub spring_stiffness: f64,
    pub spring_damping: f64,
    pub min_force_n: f64,
    pub max_force_n: f64,
    pub erp: f64,
    pub cfm: f64,
}

#[derive(Copy, Clone, Debug, Default)]
pub struct WheelContactRecord {
    pub link_index: i32,
    pub world_point: [f64; 3],
    pub ground_normal: [f64; 3],
    pub normal_impulse_ns: f64,
    pub long_impulse_ns: f64,
    pub lat_impulse_ns: f64,
    pub supported: bool,
}

#[derive(Clone, Debug)]
pub struct FrictionGroupCmd {
    pub group_id: i32,
    pub target_surface_speed: f64,
    pub steady_surface_speed: f64,
    pub max_total_drive_force_n: f64,
    pub longitudinal_friction: f64,
    pub lateral_friction: f64,
    pub one_way_drive: bool,
    pub drive_sign: i32,
    pub rolling_ratio: f64,
    pub passive: bool,
}

#[derive(Copy, Clone, Debug, Default)]
pub struct LinkPoseRecord {
    pub pos: [f64; 3],
    pub quat_xyzw: [f64; 4],
    pub lin_vel: [f64; 3],
    pub ang_vel: [f64; 3],
    pub joint_coord: f64,
    pub flags: u32,
}

#[derive(Copy, Clone, Debug, Default)]
pub struct StepEventRecord {
    pub kind: i32,
    pub body_a: u64,
    pub body_b: u64,
    pub link_a: i32,
    pub world_pos: [f64; 3],
    pub normal: [f64; 3],
    pub impulse: f64,
}

#[derive(Copy, Clone, Debug)]
pub struct RaycastHitRecord {
    pub handle: u64,
    pub distance: f64,
    pub point: [f64; 3],
    pub normal: [f64; 3],
}

#[derive(Copy, Clone, Debug, Default)]
pub struct StepBatchResult {
    pub substeps_executed: i32,
    pub native_nanos: u64,
    pub active_trees: usize,
    pub pose_records_written: usize,
    pub event_records_written: usize,
    pub quarantined_count: usize,
}

struct ManagedLink {
    body_handle: RigidBodyHandle,
    collider_handle: ColliderHandle,
    joint_handle: Option<MultibodyJointHandle>,
    joint_kind: i32,
    /// 对应 `JointAxis` 在 `0..6` 空间坐标中的索引（0=LinX/棱柱沿X，3=AngX/转动绕X）
    free_axis_idx: usize,
    user_data: u128,
}

struct ManagedTree {
    root_body: RigidBodyHandle,
    root_collider: ColliderHandle,
    root_user_data: u128,
    links: Vec<ManagedLink>,
    quarantined: bool,
    group_ids: Vec<i32>,
}

pub struct SparkRapierWorld {
    gravity: Vec3,
    integration: IntegrationParameters,
    pipeline: PhysicsPipeline,
    islands: IslandManager,
    broad_phase: BroadPhaseBvh,
    narrow_phase: NarrowPhase,
    bodies: RigidBodySet,
    colliders: ColliderSet,
    impulse_joints: ImpulseJointSet,
    multibody_joints: MultibodyJointSet,
    soft_bodies: SoftBodySet,
    ccd_solver: CCDSolver,

    origin: WorldOrigin,
    static_colliders: SlotMap<StaticHandle, ColliderHandle>,
    trees: SlotMap<TreeHandle, ManagedTree>,
    tree_order: Vec<TreeHandle>,
    terrain_owners: HashMap<ColliderHandle, HashSet<u128>>,
    terrain_contacts: HashMap<u128, TerrainContact>,
    next_user_data: u128,
    next_solver_group_id: u32,
    collider_meta: HashMap<u128, ColliderDriveMeta>,
    friction_groups: HashMap<(u64, i32), FrictionGroupRuntime>,
    /// 本批次施加过单步外力/外力矩的刚体列表：步后自动 `reset_forces/reset_torques(false)`，
    /// 严格对齐 Bullet `clearForces()` 语义，防止单步滑行阻力与越顶压制力永久累加。
    dirty_force_bodies: Vec<RigidBodyHandle>,
    impact_threshold_ns: f32,
}

impl SparkRapierWorld {
    pub fn new(config: WorldConfig) -> Self {
        // 对标 MCSP 实证：Minecraft 载具场景孤岛数少、单步亚毫秒级，
        // 禁用 Rayon 多线程唤醒争抢，单线程 + Rapier 默认 4-wide SIMD 实现最低延迟与确定性。
        let pipeline = PhysicsPipeline::new();

        // 对标 MCSP 黄金求解器调优：
        // - static_contact_softness 压平至 (30, 5) 消除 60Hz 硬静态壁高频震颤；
        // - prediction_distance 缩至 2mm 根除相邻方块/棱角提前触发幽灵斜法线；
        // - allowed_linear_error 收紧至 1mm、max_corrective_velocity 放宽至 10 m/s 防卡底；
        // - friction_in_bias_pass = true 杜绝斜坡/棱角静止微溜；
        // - num_internal_stabilization_iterations = 2 与 Coulomb 摩擦消除微颤。
        let mut integration = IntegrationParameters::default();
        integration.dt = 1.0 / 60.0;
        integration.num_solver_iterations = config.solver_iterations.clamp(4, 32);
        integration.num_internal_pgs_iterations = 1;
        integration.num_internal_stabilization_iterations = 1;
        integration.contact_softness = SpringCoefficients::new(30.0, 5.0);
        integration.static_contact_softness = SpringCoefficients::new(30.0, 5.0);
        integration.normalized_allowed_linear_error = 0.001;
        integration.normalized_max_corrective_velocity = 10.0;
        integration.normalized_prediction_distance = 0.002;
        integration.contact_clustering = true;
        integration.contact_recycling = false;
        integration.friction_in_bias_pass = true;
        integration.friction_model = FrictionModel::Coulomb;

        Self {
            gravity: Vec3::new(
                config.gravity.x as f32,
                config.gravity.y as f32,
                config.gravity.z as f32,
            ),
            integration,
            pipeline,
            islands: IslandManager::new(),
            broad_phase: BroadPhaseBvh::new(),
            narrow_phase: NarrowPhase::new(),
            bodies: RigidBodySet::new(),
            colliders: ColliderSet::new(),
            impulse_joints: ImpulseJointSet::new(),
            multibody_joints: MultibodyJointSet::new(),
            soft_bodies: SoftBodySet::new(),
            ccd_solver: CCDSolver::new(),
            origin: WorldOrigin::default(),
            static_colliders: SlotMap::with_key(),
            trees: SlotMap::with_key(),
            tree_order: Vec::new(),
            terrain_owners: HashMap::new(),
            terrain_contacts: HashMap::new(),
            next_user_data: 1,
            next_solver_group_id: 1,
            collider_meta: HashMap::new(),
            friction_groups: HashMap::new(),
            dirty_force_bodies: Vec::new(),
            impact_threshold_ns: config.impact_event_threshold_ns.max(100.0) as f32,
        }
    }

    pub fn set_gravity(&mut self, gx: f64, gy: f64, gz: f64) {
        if gx.is_finite() && gy.is_finite() && gz.is_finite() {
            self.gravity = Vec3::new(gx as f32, gy as f32, gz as f32);
        }
    }

    fn alloc_user_data(&mut self) -> u128 {
        let id = self.next_user_data;
        self.next_user_data = self.next_user_data.wrapping_add(1).max(1);
        id
    }

    fn alloc_solver_group_id(&mut self) -> u32 {
        let id = self.next_solver_group_id;
        self.next_solver_group_id = self.next_solver_group_id.wrapping_add(1).max(1);
        id
    }

    pub fn create_static_box(
        &mut self,
        center: DVec3,
        half_extents: DVec3,
        friction: f64,
    ) -> u64 {
        self.origin.ensure_initialized(center);
        let local = self.origin.world_to_local(center);
        let collider = ColliderBuilder::cuboid(
            half_extents.x.max(1e-4) as f32,
            half_extents.y.max(1e-4) as f32,
            half_extents.z.max(1e-4) as f32,
        )
        .position(Pose::from_translation(local))
        .contact_skin(0.0)
        .friction(friction.clamp(0.0, 5.0) as f32)
        .restitution(0.0)
        .collision_groups(InteractionGroups::new(
            Group::GROUP_1,
            Group::ALL ^ Group::GROUP_1,
            InteractionTestMode::And,
        ))
        .active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS)
        .build();
        let ch = self.colliders.insert(collider);
        let key = self.static_colliders.insert(ch);
        key.data().as_ffi()
    }

    pub fn create_static_trimesh(
        &mut self,
        vertices: &[f32],
        indices: &[u32],
        fix_internal_edges: bool,
        world_pos: DVec3,
        quat_xyzw: [f64; 4],
        friction: f64,
    ) -> u64 {
        if vertices.len() < 9 || indices.len() < 3 {
            return 0;
        }
        self.origin.ensure_initialized(world_pos);
        let Some(builder) = build_trimesh_collider(
            vertices,
            indices,
            fix_internal_edges,
            self.origin.world_pose_to_local(world_pos, quat_xyzw),
            friction,
        ) else {
            return 0;
        };
        let ch = self.colliders.insert(builder);
        let key = self.static_colliders.insert(ch);
        key.data().as_ffi()
    }

    pub fn update_static_trimesh(
        &mut self,
        handle_bits: u64,
        vertices: &[f32],
        indices: &[u32],
        fix_internal_edges: bool,
        world_pos: DVec3,
        quat_xyzw: [f64; 4],
        friction: f64,
    ) -> bool {
        let key = StaticHandle::from(KeyData::from_ffi(handle_bits));
        let Some(&old_ch) = self.static_colliders.get(key) else {
            return false;
        };
        let Some(new_col) = build_trimesh_collider(
            vertices,
            indices,
            fix_internal_edges,
            self.origin.world_pose_to_local(world_pos, quat_xyzw),
            friction,
        ) else {
            return false;
        };
        if let Some(col) = self.colliders.get_mut(old_ch) {
            col.set_shape(new_col.shared_shape().clone());
            col.set_position(*new_col.position());
            col.set_friction(friction.clamp(0.0, 5.0) as f32);
            return true;
        }
        false
    }

    /// Replace a tile's membership atomically. Empty means an uncontested shared floor.
    /// Include the chassis, suspension and articulated links, even non-driven links.
    pub fn set_static_owners(&mut self, handle: u64, owners: &[i64]) -> bool {
        let key = StaticHandle::from(KeyData::from_ffi(handle));
        let Some(&ch) = self.static_colliders.get(key) else {
            return false;
        };
        let mut allowed = HashSet::new();
        for &owner in owners {
            let key = TreeHandle::from(KeyData::from_ffi(owner as u64));
            let Some(tree) = self.trees.get(key) else {
                return false;
            };
            allowed.insert(tree.root_user_data);
            allowed.extend(tree.links.iter().map(|link| link.user_data));
        }
        let Some(tile) = self.colliders.get_mut(ch) else {
            return false;
        };
        let mut hooks = tile.active_hooks();
        hooks.set(ActiveHooks::FILTER_CONTACT_PAIRS, !allowed.is_empty());
        tile.set_active_hooks(hooks);
        if allowed.is_empty() {
            self.terrain_owners.remove(&ch);
        } else {
            self.terrain_owners.insert(ch, allowed);
        }
        // Changing only a hook does not invalidate persistent broadphase pairs.
        // Mark the unchanged static pose dirty so sleeping contacts are revisited.
        tile.set_position(*tile.position());
        true
    }

    /// Install the complete surface's ridges once per vehicle, including across tile boundaries.
    pub fn set_terrain_ridges(&mut self, owner: u64, coords: &[f64]) -> bool {
        let Some(tree) = self.trees.get(TreeHandle::from(KeyData::from_ffi(owner))) else {
            return false;
        };
        if coords.len() % 6 != 0 || !coords.iter().all(|n| n.is_finite()) {
            return false;
        }
        let edges: Arc<[TerrainRidge]> = coords.chunks_exact(6).map(|v| {
            TerrainRidge::new(DVec3::from_slice(v), DVec3::from_slice(&v[3..]))
        }).collect();
        // Only the chassis and the wheel links take part in support-seam correction.
        let overturned = self.terrain_contacts.get(&tree.root_user_data).is_some_and(|c| c.overturned);
        self.terrain_contacts.insert(tree.root_user_data, TerrainContact { edges: edges.clone(), overturned });
        for link in &tree.links {
            if self.collider_meta.contains_key(&link.user_data) {
                self.terrain_contacts.insert(link.user_data, TerrainContact { edges: edges.clone(), overturned });
            }
        }
        true
    }

    pub fn remove_static_collider(&mut self, handle_bits: u64) {
        let key = StaticHandle::from(KeyData::from_ffi(handle_bits));
        if let Some(ch) = self.static_colliders.remove(key) {
            self.terrain_owners.remove(&ch);
            self.colliders.remove(
                ch,
                &mut self.islands,
                &mut self.bodies,
                &mut self.soft_bodies,
                true,
            );
        }
    }

    pub fn create_multibody(&mut self, spec: &MultiBodySpec) -> u64 {
        let world_pos = DVec3::new(spec.pos[0], spec.pos[1], spec.pos[2]);
        self.origin.ensure_initialized(world_pos);
        let root_pose = self.origin.world_pose_to_local(world_pos, spec.quat_xyzw);

        let mut root_builder = RigidBodyBuilder::dynamic()
            .pose(root_pose)
            .linear_damping(spec.linear_damping.max(0.0) as f32)
            .angular_damping(spec.angular_damping.max(0.0) as f32)
            .ccd_enabled(true)
            .can_sleep(true);
        if let Some(diag) = spec.base_inertia_diag {
            root_builder = root_builder.additional_mass_properties(
                rapier3d::dynamics::MassProperties::new(
                    Vec3::ZERO,
                    spec.base_mass_kg.max(1.0) as f32,
                    Vec3::new(
                        diag[0].max(1.0) as f32,
                        diag[1].max(1.0) as f32,
                        diag[2].max(1.0) as f32,
                    ),
                ),
            );
        } else {
            root_builder = root_builder.additional_mass(spec.base_mass_kg.max(1.0) as f32);
        }
        let mut root_rb = root_builder.build();
        root_rb.activation_mut().time_until_sleep = 2.0;
        let root_body = self.bodies.insert(root_rb);

        let root_ud = self.alloc_user_data();
        let (root_shape, root_local_rot) = build_shared_shape_with_local_rot(&spec.base_shape);
        let root_col = ColliderBuilder::new(root_shape)
            .position(Pose::from_rotation(root_local_rot))
            .contact_skin(0.0)
            .density(0.0) // 质量完全由 RigidBody 显式指定，避免双重计重
            .friction(spec.base_friction.clamp(0.0, 5.0) as f32)
            .restitution(spec.base_restitution.clamp(0.0, 1.0) as f32)
            .user_data(root_ud)
            .build();
        let root_collider =
            self.colliders
                .insert_with_parent(root_col, root_body, &mut self.bodies);

        // 先预分配 TreeHandle 以便在 collider_meta 中写入稳定 tree_key
        let total_mass = spec.base_mass_kg
            + spec.links.iter().map(|l| l.mass_kg.max(1.0)).sum::<f64>();
        let ref_side_load = (total_mass * 9.80665 * 0.5).max(1000.0) as f32;

        let tree_handle = self.trees.insert(ManagedTree {
            root_body,
            root_collider,
            root_user_data: root_ud,
            links: Vec::with_capacity(spec.links.len()),
            quarantined: false,
            group_ids: Vec::new(),
        });
        let tree_key = tree_handle.data().as_ffi();

        let mut has_children = vec![false; spec.links.len()];
        for l in &spec.links {
            if l.parent_index >= 0 && (l.parent_index as usize) < has_children.len() {
                has_children[l.parent_index as usize] = true;
            }
        }

        let mut created_bodies: Vec<RigidBodyHandle> = Vec::with_capacity(spec.links.len());
        let mut created_links: Vec<ManagedLink> = Vec::with_capacity(spec.links.len());
        let mut group_set: HashSet<i32> = HashSet::new();
        let mut fused_mass_kg = 0.0f32;
        let mut fused_inertia_diag = Vec3::ZERO;

        for (idx, link) in spec.links.iter().enumerate() {
            // SparkCore 优化：直接挂在根底盘且无子链接的 FIXED 刚性件（如前诱导轮/后主动轮）
            // 融合为 root_body 的附加 Collider 并叠加质量/平行轴惯量，将 19-link 缩至 15-link，
            // 物理动力学 100% 等价且大幅降低 Multibody 质量矩阵与雅可比维度！
            if link.parent_index < 0 && link.joint_kind == JOINT_FIXED && !has_children[idx] {
                created_bodies.push(root_body);
                let offset = Vec3::new(
                    (link.anchor_parent[0] - link.anchor_child[0]) as f32,
                    (link.anchor_parent[1] - link.anchor_child[1]) as f32,
                    (link.anchor_parent[2] - link.anchor_child[2]) as f32,
                );
                let m = link.mass_kg.max(0.5) as f32;
                fused_mass_kg += m;
                // 平行轴定理：I_xx += m*(y^2+z^2), I_yy += m*(x^2+z^2), I_zz += m*(x^2+y^2)
                fused_inertia_diag += Vec3::new(
                    m * (offset.y * offset.y + offset.z * offset.z),
                    m * (offset.x * offset.x + offset.z * offset.z),
                    m * (offset.x * offset.x + offset.y * offset.y),
                );
                let ud = self.alloc_user_data();
                let (shape, local_rot) = build_shared_shape_with_local_rot(&link.shape);
                let mut col_builder = ColliderBuilder::new(shape)
                    .position(Pose::from_parts(offset, local_rot))
                    .contact_skin(0.0)
                    .density(0.0)
                    .friction(link.friction.clamp(0.0, 5.0) as f32)
                    .restitution(link.restitution.clamp(0.0, 1.0) as f32)
                    .collision_groups(InteractionGroups::new(
                        Group::from_bits_truncate(link.collision_group),
                        Group::from_bits_truncate(link.collision_mask),
                        InteractionTestMode::And,
                    ))
                    .user_data(ud);
                if link.drive_enabled && link.friction_group_id > 0 {
                    col_builder = col_builder.active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS);
                    self.collider_meta.insert(
                        ud,
                        ColliderDriveMeta {
                            tree_key,
                            group_id: link.friction_group_id,
                            drive_enabled: true,
                        },
                    );
                    if group_set.insert(link.friction_group_id) {
                        let sgid = self.alloc_solver_group_id();
                        self.friction_groups.insert(
                            (tree_key, link.friction_group_id),
                            FrictionGroupRuntime::new(ref_side_load, sgid),
                        );
                    }
                }
                let link_collider =
                    self.colliders
                        .insert_with_parent(col_builder.build(), root_body, &mut self.bodies);
                created_links.push(ManagedLink {
                    body_handle: root_body,
                    collider_handle: link_collider,
                    joint_handle: None,
                    joint_kind: link.joint_kind,
                    free_axis_idx: 0,
                    user_data: ud,
                });
                continue;
            }

            let parent_body = if link.parent_index < 0 {
                root_body
            } else {
                created_bodies
                    .get(link.parent_index as usize)
                    .copied()
                    .unwrap_or(root_body)
            };

            let mut link_rb_builder = RigidBodyBuilder::dynamic()
                .pose(root_pose)
                .can_sleep(true);
            if let Some(diag) = link.inertia_diag {
                link_rb_builder = link_rb_builder.additional_mass_properties(
                    rapier3d::dynamics::MassProperties::new(
                        Vec3::ZERO,
                        link.mass_kg.max(0.5) as f32,
                        Vec3::new(
                            diag[0].max(0.05) as f32,
                            diag[1].max(0.05) as f32,
                            diag[2].max(0.05) as f32,
                        ),
                    ),
                );
            } else {
                link_rb_builder = link_rb_builder.additional_mass(link.mass_kg.max(0.5) as f32);
            }
            let mut link_rb = link_rb_builder.build();
            link_rb.activation_mut().time_until_sleep = 2.0;
            let link_body = self.bodies.insert(link_rb);
            created_bodies.push(link_body);

            let ud = self.alloc_user_data();
            let (shape, local_rot) = build_shared_shape_with_local_rot(&link.shape);
            let mut col_builder = ColliderBuilder::new(shape)
                .position(Pose::from_rotation(local_rot))
                .contact_skin(0.0)
                .density(0.0)
                .friction(link.friction.clamp(0.0, 5.0) as f32)
                .restitution(link.restitution.clamp(0.0, 1.0) as f32)
                .collision_groups(InteractionGroups::new(
                    Group::from_bits_truncate(link.collision_group),
                    Group::from_bits_truncate(link.collision_mask),
                    InteractionTestMode::And,
                ))
                .user_data(ud);
            if link.drive_enabled && link.friction_group_id > 0 {
                col_builder = col_builder.active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS);
                self.collider_meta.insert(
                    ud,
                    ColliderDriveMeta {
                        tree_key,
                        group_id: link.friction_group_id,
                        drive_enabled: true,
                    },
                );
                if group_set.insert(link.friction_group_id) {
                    let sgid = self.alloc_solver_group_id();
                    self.friction_groups.insert(
                        (tree_key, link.friction_group_id),
                        FrictionGroupRuntime::new(ref_side_load, sgid),
                    );
                }
            }
            let link_collider =
                self.colliders
                    .insert_with_parent(col_builder.build(), link_body, &mut self.bodies);

            let (generic_joint, free_axis_idx) = build_generic_joint(link);
            let Some(jh) =
                self.multibody_joints
                    .insert(parent_body, link_body, generic_joint, true)
            else {
                continue;
            };

            // 同步配置隐式关节弹簧、阻尼与转子惯量（armature）
            if let Some((mb, link_id)) = self.multibody_joints.get_mut(jh) {
                mb.set_self_contacts_enabled(spec.self_contacts_enabled);
                if let Some(mb_link) = mb.link_mut(link_id) {
                    if link.joint_kind == JOINT_PRISMATIC && link.spring_stiffness > 0.0 {
                        mb_link.joint.set_spring(
                            free_axis_idx,
                            link.spring_stiffness as f32,
                            link.rest_position as f32,
                        );
                        if link.max_motor_force > 0.0 && link.max_motor_force.is_finite() {
                            mb_link.joint.data.motors[free_axis_idx].max_force =
                                link.max_motor_force as f32;
                        }
                    }
                    let assembly_id = mb_link.assembly_id();
                    let ndofs = mb_link.joint().ndofs();
                    if ndofs > 0 {
                        let d_vec = mb.damping_mut();
                        if assembly_id < d_vec.len() && link.spring_damping > 0.0 {
                            d_vec[assembly_id] = link.spring_damping as f32;
                        }
                        if link.armature > 0.0 {
                            let a_vec = mb.armature_mut();
                            if assembly_id < a_vec.len() {
                                a_vec[assembly_id] = link.armature as f32;
                            }
                        }
                    }
                }
            }

            created_links.push(ManagedLink {
                body_handle: link_body,
                collider_handle: link_collider,
                joint_handle: Some(jh),
                joint_kind: link.joint_kind,
                free_axis_idx,
                user_data: ud,
            });
        }

        if fused_mass_kg > 0.0 {
            if let Some(root_rb) = self.bodies.get_mut(root_body) {
                if let Some(diag) = spec.base_inertia_diag {
                    let combined = rapier3d::dynamics::MassProperties::new(
                        Vec3::ZERO,
                        spec.base_mass_kg.max(1.0) as f32 + fused_mass_kg,
                        Vec3::new(
                            diag[0].max(1.0) as f32 + fused_inertia_diag.x,
                            diag[1].max(1.0) as f32 + fused_inertia_diag.y,
                            diag[2].max(1.0) as f32 + fused_inertia_diag.z,
                        ),
                    );
                    root_rb.set_additional_mass_properties(combined, true);
                } else {
                    root_rb.set_additional_mass(spec.base_mass_kg.max(1.0) as f32 + fused_mass_kg, true);
                }
            }
        }

        // 前向运动学立即对齐全部子链接初始位姿
        if let Some(link_id) = self.multibody_joints.rigid_body_link(root_body) {
            if let Some(mb) = self.multibody_joints.get_multibody_mut(link_id.multibody) {
                mb.set_self_contacts_enabled(spec.self_contacts_enabled);
                mb.forward_kinematics(&self.bodies, true);
                mb.update_rigid_bodies_internal(&mut self.bodies, true, false, false);
            }
        }

        if let Some(tree) = self.trees.get_mut(tree_handle) {
            tree.links = created_links;
            tree.group_ids = group_set.into_iter().collect();
        }
        self.tree_order.push(tree_handle);
        tree_key
    }

    pub fn remove_multibody(&mut self, handle_bits: u64) {
        let key = TreeHandle::from(KeyData::from_ffi(handle_bits));
        let Some(tree) = self.trees.remove(key) else {
            return;
        };
        self.tree_order.retain(|&h| h != key);
        self.terrain_contacts.remove(&tree.root_user_data);
        self.collider_meta.remove(&tree.root_user_data);
        for gid in tree.group_ids {
            self.friction_groups.remove(&(handle_bits, gid));
        }
        for link in tree.links.iter().rev() {
            self.terrain_contacts.remove(&link.user_data);
            self.collider_meta.remove(&link.user_data);
            if let Some(jh) = link.joint_handle {
                self.multibody_joints.remove(jh, true);
                self.bodies.remove(
                    link.body_handle,
                    &mut self.islands,
                    &mut self.colliders,
                    &mut self.impulse_joints,
                    &mut self.multibody_joints,
                    &mut self.soft_bodies,
                    true,
                );
            }
        }
        self.bodies.remove(
            tree.root_body,
            &mut self.islands,
            &mut self.colliders,
            &mut self.impulse_joints,
            &mut self.multibody_joints,
            &mut self.soft_bodies,
            true,
        );
    }

    pub fn configure_link_suspension(
        &mut self,
        handle_bits: u64,
        link_index: i32,
        stiffness: f64,
        damping: f64,
        rest_position: f64,
        lower_limit: f64,
        upper_limit: f64,
        max_force: f64,
    ) {
        let key = TreeHandle::from(KeyData::from_ffi(handle_bits));
        let Some(tree) = self.trees.get(key) else {
            return;
        };
        let Some(link) = tree.links.get(link_index as usize) else {
            return;
        };
        if link.joint_kind != JOINT_PRISMATIC {
            return;
        }
        if let Some(jh) = link.joint_handle {
        if let Some((mb, mb_link_id)) = self.multibody_joints.get_mut(jh) {
            if let Some(mb_link) = mb.link_mut(mb_link_id) {
                mb_link.joint.set_spring(
                    link.free_axis_idx,
                    stiffness.max(0.0) as f32,
                    rest_position as f32,
                );
                if lower_limit.is_finite() && upper_limit.is_finite() && lower_limit <= upper_limit {
                    mb_link
                        .joint
                        .data
                        .set_limits(JointAxis::LinX, [lower_limit as f32, upper_limit as f32]);
                }
                if max_force > 0.0 && max_force.is_finite() {
                    mb_link.joint.data.motors[JointAxis::LinX as usize].max_force =
                        max_force as f32;
                }
                let assembly_id = mb_link.assembly_id();
                let ndofs = mb_link.joint().ndofs();
                if ndofs > 0 {
                    let d_vec = mb.damping_mut();
                    if assembly_id < d_vec.len() {
                        d_vec[assembly_id] = damping.max(0.0) as f32;
                    }
                }
            }
        }
        }
    }

    pub fn set_link_shape(&mut self, handle_bits: u64, link_index: i32, shape: &ShapeSpec) {
        let key = TreeHandle::from(KeyData::from_ffi(handle_bits));
        let Some((root_body, parent_body, old_col_handle)) = self.trees.get(key).and_then(|tree| {
            if link_index < 0 {
                Some((tree.root_body, tree.root_body, tree.root_collider))
            } else {
                tree.links
                    .get(link_index as usize)
                    .map(|l| (tree.root_body, l.body_handle, l.collider_handle))
            }
        }) else {
            return;
        };

        let Some(old_col) = self.colliders.remove(
            old_col_handle,
            &mut self.islands,
            &mut self.bodies,
            &mut self.soft_bodies,
            true,
        ) else {
            return;
        };

        let cur_translation = old_col
            .position_wrt_parent()
            .map(|p| p.translation)
            .unwrap_or(Vec3::ZERO);
        let (shared_shape, local_rot) = build_shared_shape_with_local_rot(shape);
        let new_col = ColliderBuilder::new(shared_shape)
            .position(Pose::from_parts(cur_translation, local_rot))
            .contact_skin(old_col.contact_skin())
            .density(0.0)
            .friction(old_col.friction())
            .restitution(old_col.restitution())
            .collision_groups(old_col.collision_groups())
            .active_hooks(old_col.active_hooks())
            .user_data(old_col.user_data)
            .build();
        let new_col_handle =
            self.colliders
                .insert_with_parent(new_col, parent_body, &mut self.bodies);

        if let Some(tree) = self.trees.get_mut(key) {
            if link_index < 0 {
                tree.root_collider = new_col_handle;
            } else if let Some(link) = tree.links.get_mut(link_index as usize) {
                link.collider_handle = new_col_handle;
            }
        }
        self.islands.wake_up(&mut self.bodies, root_body, true);
        if parent_body != root_body {
            self.islands.wake_up(&mut self.bodies, parent_body, true);
        }
    }

    pub fn set_revolute_servo(
        &mut self,
        handle_bits: u64,
        link_index: i32,
        target_angle_rad: f64,
        target_vel_rad_s: f64,
        stiffness: f64,
        damping: f64,
        max_torque_nm: f64,
    ) {
        let key = TreeHandle::from(KeyData::from_ffi(handle_bits));
        let Some(tree) = self.trees.get(key) else {
            return;
        };
        let Some(link) = tree.links.get(link_index as usize) else {
            return;
        };
        if link.joint_kind != JOINT_REVOLUTE {
            return;
        }
        if let Some(jh) = link.joint_handle {
        if let Some((mb, mb_link_id)) = self.multibody_joints.get_mut(jh) {
            if let Some(mb_link) = mb.link_mut(mb_link_id) {
                mb_link.joint.data.set_motor(
                    JointAxis::AngX,
                    target_angle_rad as f32,
                    target_vel_rad_s as f32,
                    stiffness.max(0.0) as f32,
                    damping.max(0.0) as f32,
                );
                if max_torque_nm > 0.0 && max_torque_nm.is_finite() {
                    mb_link
                        .joint
                        .data
                        .set_motor_max_force(JointAxis::AngX, max_torque_nm as f32);
                }
            }
        }
        }
    }

    pub fn upsert_weighted_row(&mut self, handle_bits: u64, cmd: &WeightedRowCmd) {
        let key = TreeHandle::from(KeyData::from_ffi(handle_bits));
        let Some(tree) = self.trees.get(key) else {
            return;
        };
        let deactivate = cmd.terms.is_empty()
            || (cmd.min_impulse.abs() <= 1e-9 && cmd.max_impulse.abs() <= 1e-9);
        if deactivate {
            if let Some(mb_link_id) = self.multibody_joints.rigid_body_link(tree.root_body) {
                if let Some(mb) = self.multibody_joints.get_multibody_mut(mb_link_id.multibody) {
                    mb.remove_weighted_row(cmd.row_key);
                }
            }
            return;
        }
        let Some(first_link) = tree.links.get(cmd.terms[0].0 as usize) else {
            return;
        };
        let Some(mb_link_id) = self.multibody_joints.rigid_body_link(first_link.body_handle) else {
            return;
        };
        let mut terms = Vec::with_capacity(cmd.terms.len());
        for &(li, weight) in &cmd.terms {
            if let Some(l) = tree.links.get(li as usize) {
                if let Some(lid) = self.multibody_joints.rigid_body_link(l.body_handle) {
                    if lid.multibody == mb_link_id.multibody {
                        terms.push(WeightedRowTerm {
                            link: lid.id,
                            dof: 0,
                            axis: l.free_axis_idx,
                            weight: weight as f32,
                        });
                    }
                }
            }
        }
        if terms.is_empty() {
            return;
        }
        let owner_link = terms[0].link;
        if let Some(mb) = self.multibody_joints.get_multibody_mut(mb_link_id.multibody) {
            mb.upsert_weighted_row(MultibodyWeightedRow {
                row_key: cmd.row_key,
                owner_link,
                terms,
                chassis_lin_dir: Vec3::ZERO,
                chassis_ang_dir: Vec3::ZERO,
                use_direct_rhs: false,
                direct_pos_error: 0.0,
                direct_target_vel: 0.0,
                spring_stiffness: 0.0,
                spring_damping: 0.0,
                min_force_n: 0.0,
                max_force_n: 0.0,
                target_offset: cmd.target_offset as f32,
                min_impulse: cmd.min_impulse as f32,
                max_impulse: cmd.max_impulse as f32,
                erp: cmd.erp as f32,
                cfm: cmd.cfm.max(0.0) as f32,
            });
        }
    }

    /// SparkCore 扩展：安装或更新世界点/非对称油气悬挂加权约束行（直接进入 Rapier PGS/TGS 联立求解）。
    pub fn upsert_point_weighted_row(&mut self, handle_bits: u64, cmd: &PointWeightedRowCmd) {
        let key = TreeHandle::from(KeyData::from_ffi(handle_bits));
        let Some(tree) = self.trees.get(key) else {
            return;
        };
        let Some(root_link_id) = self.multibody_joints.rigid_body_link(tree.root_body) else {
            return;
        };
        if cmd.min_force_n == 0.0 && cmd.max_force_n == 0.0 {
            if let Some(mb) = self.multibody_joints.get_multibody_mut(root_link_id.multibody) {
                mb.remove_weighted_row(cmd.row_key);
            }
            return;
        }
        let lin_dir = Vec3::new(
            cmd.lin_dir[0] as f32,
            cmd.lin_dir[1] as f32,
            cmd.lin_dir[2] as f32,
        );
        let ang_dir = if lin_dir.length_squared() > 1.0e-10 {
            if let Some(root_rb) = self.bodies.get(tree.root_body) {
                let local_pt = self.origin.world_to_local(DVec3::new(
                    cmd.world_point[0],
                    cmd.world_point[1],
                    cmd.world_point[2],
                ));
                let arm = local_pt - root_rb.center_of_mass();
                arm.cross(lin_dir)
            } else {
                Vec3::ZERO
            }
        } else {
            Vec3::ZERO
        };

        let mut terms = Vec::with_capacity(cmd.terms.len());
        for &(li, weight) in &cmd.terms {
            if let Some(l) = tree.links.get(li as usize) {
                // 严禁将已融合到 root_body 的 FIXED 导轮（lid.id == 0）压入关节 DoF 项：
                // link 0 的 DoF 0 是底盘世界 +X 平动自由度，底盘 6-DoF 已由 chassis_lin_dir/chassis_ang_dir 完整表达！
                if l.joint_kind == JOINT_FIXED {
                    continue;
                }
                if let Some(lid) = self.multibody_joints.rigid_body_link(l.body_handle) {
                    if lid.multibody == root_link_id.multibody && lid.id != 0 {
                        terms.push(WeightedRowTerm {
                            link: lid.id,
                            dof: 0,
                            axis: l.free_axis_idx,
                            weight: weight as f32,
                        });
                    }
                }
            }
        }
        if lin_dir.length_squared() <= 1.0e-10 && terms.is_empty() {
            if let Some(mb) = self.multibody_joints.get_multibody_mut(root_link_id.multibody) {
                mb.remove_weighted_row(cmd.row_key);
            }
            return;
        }
        let owner_link = terms.first().map(|t| t.link).unwrap_or(0);
        if let Some(mb) = self.multibody_joints.get_multibody_mut(root_link_id.multibody) {
            mb.upsert_weighted_row(MultibodyWeightedRow {
                row_key: cmd.row_key,
                owner_link,
                terms,
                chassis_lin_dir: lin_dir,
                chassis_ang_dir: ang_dir,
                use_direct_rhs: true,
                direct_pos_error: cmd.pos_error as f32,
                direct_target_vel: cmd.target_vel as f32,
                spring_stiffness: cmd.spring_stiffness.max(0.0) as f32,
                spring_damping: cmd.spring_damping.max(0.0) as f32,
                min_force_n: cmd.min_force_n as f32,
                max_force_n: cmd.max_force_n as f32,
                target_offset: 0.0,
                min_impulse: 0.0,
                max_impulse: 0.0,
                erp: cmd.erp as f32,
                cfm: cmd.cfm.max(0.0) as f32,
            });
        }
    }

    /// 1:1 供 SBW Post-Solve `BeltPathTraction` 与 `SupportMotion` 读取：
    /// 批量返回本子步全部车轮与静态地形的真实解出法向、纵向、侧向冲量及支撑法线。
    pub fn read_multibody_wheel_contacts(
        &self,
        handle_bits: u64,
        out: &mut [WheelContactRecord],
    ) -> usize {
        let key = TreeHandle::from(KeyData::from_ffi(handle_bits));
        let Some(tree) = self.trees.get(key) else {
            return 0;
        };
        let mut count = 0usize;
        for (link_idx, link) in tree.links.iter().enumerate() {
            if count >= out.len() {
                break;
            }
            let Some(meta) = self.collider_meta.get(&link.user_data) else {
                continue;
            };
            if !meta.drive_enabled || meta.group_id <= 0 {
                continue;
            }
            let Some(wheel_col) = self.colliders.get(link.collider_handle) else {
                continue;
            };
            let wheel_pose = *wheel_col.position();
            for pair in self.narrow_phase.contact_pairs_with(link.collider_handle) {
                if !pair.has_any_active_contact() {
                    continue;
                }
                let wheel_is_first = pair.collider1 == link.collider_handle;
                let other_col_h = if wheel_is_first {
                    pair.collider2
                } else {
                    pair.collider1
                };
                let Some(other_col) = self.colliders.get(other_col_h) else {
                    continue;
                };
                // 仅统计静态地形接触（与 SBW BeltPathTraction 一致）
                if other_col.parent().is_some() {
                    continue;
                }
                for manifold in pair.solver_manifolds() {
                    let raw_n = manifold.data.normal;
                    let ground_normal = if wheel_is_first { -raw_n } else { raw_n };
                    let face_y = other_col
                        .shape()
                        .as_trimesh()
                        .and_then(|tm| {
                            let tri_idx = if wheel_is_first {
                                manifold.subshape2
                            } else {
                                manifold.subshape1
                            };
                            if (tri_idx as usize) >= tm.num_triangles() {
                                return None;
                            }
                            tm.triangle(tri_idx)
                                .normal()
                                .map(|n| (other_col.position().rotation * n).normalize_or_zero().y)
                        })
                        .unwrap_or(ground_normal.y);
                    let supported = ground_normal.y > 0.0
                        && ground_normal.y.max(face_y) >= 0.447_113_6_f32;
                    let imp_sign = if wheel_is_first { 1.0_f64 } else { -1.0_f64 };
                    for pt in &manifold.points {
                        let normal_imp = pt.data.impulse.max(0.0) as f64;
                        if normal_imp <= 1.0e-7 {
                            continue;
                        }
                        if count >= out.len() {
                            return count;
                        }
                        let local_pt = if wheel_is_first {
                            pt.local_p1
                        } else {
                            pt.local_p2
                        };
                        let world_local = wheel_pose.translation + wheel_pose.rotation * local_pt;
                        let wp = self.origin.local_to_world(world_local);
                        let long_imp = (pt.data.tangent_impulse.x as f64) * imp_sign;
                        let lat_imp = (pt.data.tangent_impulse.y as f64) * imp_sign;
                        out[count] = WheelContactRecord {
                            link_index: link_idx as i32,
                            world_point: [wp.x, wp.y, wp.z],
                            ground_normal: [
                                ground_normal.x as f64,
                                ground_normal.y as f64,
                                ground_normal.z as f64,
                            ],
                            normal_impulse_ns: normal_imp,
                            long_impulse_ns: long_imp,
                            lat_impulse_ns: lat_imp,
                            supported,
                        };
                        count += 1;
                    }
                }
            }
        }
        count
    }

    pub fn configure_friction_group(&mut self, handle_bits: u64, cmd: &FrictionGroupCmd) {
        let sgid = if self.friction_groups.contains_key(&(handle_bits, cmd.group_id)) {
            0
        } else {
            self.alloc_solver_group_id()
        };
        let entry = self
            .friction_groups
            .entry((handle_bits, cmd.group_id))
            .or_insert_with(|| FrictionGroupRuntime::new(250_000.0, sgid));
        let passive = cmd.passive || cmd.one_way_drive;
        let drive_sign = cmd.drive_sign.clamp(-1, 1) as i8;
        let rolling_ratio = if cmd.rolling_ratio.is_finite() && cmd.rolling_ratio >= 0.0 {
            cmd.rolling_ratio.clamp(0.0, 1.0) as f32
        } else {
            0.03_f32
        };
        let changed = (entry.target_surface_speed - cmd.target_surface_speed as f32).abs() > 1e-4
            || (entry.steady_surface_speed - cmd.steady_surface_speed as f32).abs() > 1e-4
            || entry.passive != passive
            || entry.drive_sign != drive_sign;
        let wants_motion = !passive && cmd.target_surface_speed.abs() > 1e-4;
        entry.target_surface_speed = cmd.target_surface_speed as f32;
        entry.steady_surface_speed = cmd.steady_surface_speed as f32;
        entry.max_total_drive_force = cmd.max_total_drive_force_n.max(0.0) as f32;
        entry.longitudinal_friction = cmd.longitudinal_friction.clamp(0.0, 5.0) as f32;
        entry.lateral_friction = cmd.lateral_friction.clamp(0.0, 5.0) as f32;
        entry.one_way_drive = passive;
        entry.passive = passive;
        entry.drive_sign = drive_sign;
        entry.rolling_ratio = rolling_ratio;

        // 仅当多体确实处于休眠状态时才唤醒，避免每子步对已醒刚体调用 get_mut/wake_up 污染 modified_bodies 脏列表！
        if wants_motion || changed {
            let key = TreeHandle::from(KeyData::from_ffi(handle_bits));
            if let Some(tree) = self.trees.get(key) {
                let any_sleeping = self
                    .bodies
                    .get(tree.root_body)
                    .is_some_and(|rb| rb.is_sleeping())
                    || tree
                        .links
                        .iter()
                        .any(|l| self.bodies.get(l.body_handle).is_some_and(|rb| rb.is_sleeping()));
                if any_sleeping {
                    let root_body = tree.root_body;
                    let link_bodies: Vec<RigidBodyHandle> = tree
                        .links
                        .iter()
                        .filter(|l| l.joint_handle.is_some())
                        .map(|l| l.body_handle)
                        .collect();
                    if let Some(rb) = self.bodies.get_mut(root_body) {
                        rb.wake_up(true);
                    }
                    for lb in link_bodies {
                        if let Some(rb) = self.bodies.get_mut(lb) {
                            rb.wake_up(true);
                        }
                    }
                }
            }
        }
    }

    pub fn add_external_force_torque(
        &mut self,
        handle_bits: u64,
        link_index: i32,
        force: DVec3,
        torque: DVec3,
    ) {
        let key = TreeHandle::from(KeyData::from_ffi(handle_bits));
        let Some(tree) = self.trees.get(key) else {
            return;
        };
        let rb_handle = if link_index < 0 {
            tree.root_body
        } else {
            match tree.links.get(link_index as usize) {
                Some(l) => l.body_handle,
                None => return,
            }
        };
        if let Some(rb) = self.bodies.get_mut(rb_handle) {
            let mut applied = false;
            if force.is_finite() && force.length_squared() > 0.0 {
                rb.add_force(Vec3::new(force.x as f32, force.y as f32, force.z as f32), true);
                applied = true;
            }
            if torque.is_finite() && torque.length_squared() > 0.0 {
                rb.add_torque(
                    Vec3::new(torque.x as f32, torque.y as f32, torque.z as f32),
                    true,
                );
                applied = true;
            }
            if applied {
                self.dirty_force_bodies.push(rb_handle);
            }
        }
    }

    fn wake_tree_if_sleeping(&mut self, handle_bits: u64) {
        let key = TreeHandle::from(KeyData::from_ffi(handle_bits));
        let Some(tree) = self.trees.get(key) else {
            return;
        };
        let any_sleeping = self
            .bodies
            .get(tree.root_body)
            .is_some_and(|rb| rb.is_sleeping())
            || tree
                .links
                .iter()
                .any(|l| self.bodies.get(l.body_handle).is_some_and(|rb| rb.is_sleeping()));
        if !any_sleeping {
            return;
        }
        let root_body = tree.root_body;
        let link_bodies: Vec<RigidBodyHandle> = tree
            .links
            .iter()
            .filter(|l| l.joint_handle.is_some())
            .map(|l| l.body_handle)
            .collect();
        if let Some(rb) = self.bodies.get_mut(root_body) {
            rb.wake_up(true);
        }
        for lb in link_bodies {
            if let Some(rb) = self.bodies.get_mut(lb) {
                rb.wake_up(true);
            }
        }
    }

    pub fn apply_point_impulse(
        &mut self,
        handle_bits: u64,
        link_index: i32,
        impulse_world: DVec3,
        point_world: DVec3,
    ) {
        if !impulse_world.is_finite()
            || !point_world.is_finite()
            || impulse_world.length_squared() <= 1.0e-12
        {
            return;
        }
        self.wake_tree_if_sleeping(handle_bits);
        let key = TreeHandle::from(KeyData::from_ffi(handle_bits));
        let Some(tree) = self.trees.get(key) else {
            return;
        };
        let rb_handle = if link_index < 0 {
            tree.root_body
        } else {
            match tree.links.get(link_index as usize) {
                Some(l) => l.body_handle,
                None => return,
            }
        };
        let local_point = self.origin.world_to_local(point_world);
        let imp = Vec3::new(
            impulse_world.x as f32,
            impulse_world.y as f32,
            impulse_world.z as f32,
        );
        let link_pair = self
            .multibody_joints
            .rigid_body_link(rb_handle)
            .map(|l| (l.multibody, l.id));
        if let Some((mb_handle, lid)) = link_pair {
            if let Some(mb) = self.multibody_joints.get_multibody_mut(mb_handle) {
                mb.apply_point_impulse(&mut self.bodies, lid, local_point, imp);
                return;
            }
        }
        if let Some(rb) = self.bodies.get_mut(rb_handle) {
            rb.apply_impulse_at_point(imp, local_point, true);
        }
    }

    pub fn apply_joint_impulse(&mut self, handle_bits: u64, link_index: i32, impulse: f64) {
        if !impulse.is_finite() || impulse.abs() <= 1.0e-9 {
            return;
        }
        self.wake_tree_if_sleeping(handle_bits);
        let key = TreeHandle::from(KeyData::from_ffi(handle_bits));
        let Some(tree) = self.trees.get(key) else {
            return;
        };
        let Some(link) = tree.links.get(link_index as usize) else {
            return;
        };
        let link_pair = self
            .multibody_joints
            .rigid_body_link(link.body_handle)
            .map(|l| (l.multibody, l.id));
        if let Some((mb_handle, lid)) = link_pair {
            if let Some(mb) = self.multibody_joints.get_multibody_mut(mb_handle) {
                mb.apply_joint_impulse(&mut self.bodies, lid, 0, impulse as f32);
            }
        }
    }

    pub fn teleport_multibody(
        &mut self,
        handle_bits: u64,
        world_pos: DVec3,
        quat_xyzw: [f64; 4],
        clear_velocities: bool,
    ) {
        let key = TreeHandle::from(KeyData::from_ffi(handle_bits));
        let Some(tree) = self.trees.get_mut(key) else {
            return;
        };
        let root_body = tree.root_body;
        tree.quarantined = false;
        let pose = self.origin.world_pose_to_local(world_pos, quat_xyzw);
        if let Some(rb) = self.bodies.get_mut(root_body) {
            rb.set_position(pose, true);
            if clear_velocities {
                rb.set_linvel(Vec3::ZERO, true);
                rb.set_angvel(Vec3::ZERO, true);
            }
        }
        if let Some(link_id) = self.multibody_joints.rigid_body_link(root_body) {
            if let Some(mb) = self.multibody_joints.get_multibody_mut(link_id.multibody) {
                if let Some(root_link) = mb.link_mut(0) {
                    root_link.joint.set_free_pos(pose);
                }
                if clear_velocities {
                    mb.generalized_velocity_mut().fill(0.0);
                }
                mb.forward_kinematics(&self.bodies, true);
                mb.update_rigid_bodies_internal(&mut self.bodies, true, clear_velocities, false);
            }
        }
    }

    /// 步间自动 Origin Shifting：若活跃车辆重心偏离参考原点超过阈值，则无缝平移全部局部坐标。
    fn maybe_shift_origin(&mut self) {
        if self.tree_order.is_empty() {
            return;
        }
        let mut sum = DVec3::ZERO;
        let mut count = 0usize;
        for &th in &self.tree_order {
            if let Some(tree) = self.trees.get(th) {
                if let Some(rb) = self.bodies.get(tree.root_body) {
                    let wp = self.origin.local_to_world(rb.translation());
                    if wp.is_finite() {
                        sum += wp;
                        count += 1;
                    }
                }
            }
        }
        if count == 0 {
            return;
        }
        let mean_world = sum / (count as f64);
        if let Some(delta_local) = self.origin.maybe_compute_shift(mean_world) {
            for (_, rb) in self.bodies.iter_mut() {
                let mut pose = *rb.position();
                pose.translation += delta_local;
                rb.set_position(pose, false);
            }
            for (_, col) in self.colliders.iter_mut() {
                if col.parent().is_none() {
                    let mut pose = *col.position();
                    pose.translation += delta_local;
                    col.set_position(pose);
                }
            }
            for mb in self.multibody_joints.multibodies_mut() {
                if let Some(root) = mb.link_mut(0) {
                    let mut p = *root.local_to_world();
                    p.translation += delta_local;
                    root.joint.set_free_pos(p);
                }
                mb.forward_kinematics(&self.bodies, true);
            }
        }
    }

    fn sync_hull_axes_to_friction_groups(&mut self) {
        for &th in &self.tree_order {
            let tree_key = th.data().as_ffi();
            let Some(tree) = self.trees.get(th) else {
                continue;
            };
            let Some(rb) = self.bodies.get(tree.root_body) else {
                continue;
            };
            let rot = rb.rotation();
            // YWZJ / R4 坐标系约定：车头朝 +Z，右向 +X
            let forward = (rot * Vec3::Z).normalize_or_zero();
            let right = (rot * Vec3::X).normalize_or_zero();
            if let Some(hull) = self.terrain_contacts.get_mut(&tree.root_user_data) {
                let previous = hull.overturned;
                let overturned = (rot * Vec3::Y).y < if previous { 0.45 } else { 0.25 };
                if previous != overturned {
                    hull.overturned = overturned;
                    for link in &tree.links {
                        if let Some(wheel) = self.terrain_contacts.get_mut(&link.user_data) {
                            wheel.overturned = overturned;
                        }
                    }
                }
            }
            for &gid in &tree.group_ids {
                if let Some(group) = self.friction_groups.get_mut(&(tree_key, gid)) {
                    group.hull_forward_world = forward;
                    group.hull_right_world = right;
                    group.hull_up_world = rot * Vec3::Y;
                    group.base_velocity = rb.linvel();
                }
            }
        }
    }

    /// 核心热路径：单次调用内连续推进 `substeps` 个固定 60 Hz 子步，并回填平铺位姿与事件。
    pub fn step_batch(
        &mut self,
        fixed_dt_seconds: f64,
        substeps: i32,
        out_poses: &mut [LinkPoseRecord],
        out_events: &mut [StepEventRecord],
    ) -> StepBatchResult {
        let t0 = Instant::now();
        let steps = substeps.clamp(1, 12);
        self.integration.dt = fixed_dt_seconds.clamp(1.0 / 240.0, 1.0 / 20.0) as f32;

        self.maybe_shift_origin();

        let mut event_count = 0usize;
        let mut quarantined_count = 0usize;

        for _ in 0..steps {
            self.sync_hull_axes_to_friction_groups();
            {
                let hooks = SparkContactHooks {
                    terrain_owners: &self.terrain_owners,
                    terrain_contacts: &self.terrain_contacts,
                    origin: self.origin.origin,
                    collider_meta: &self.collider_meta,
                    groups: &self.friction_groups,
                };
                self.pipeline.step(
                    self.gravity,
                    &self.integration,
                    &mut self.islands,
                    &mut self.broad_phase,
                    &mut self.narrow_phase,
                    &mut self.bodies,
                    &mut self.colliders,
                    &mut self.impulse_joints,
                    &mut self.multibody_joints,
                    &mut self.soft_bodies,
                    &mut self.ccd_solver,
                    &hooks,
                    &(),
                );
            }
            for g in self.friction_groups.values_mut() {
                g.roll_substep_counter();
            }
        }

        // 清空本批次所有单步外力/外力矩（严格对齐 Bullet clearForces() 语义，不惊醒休眠体）
        if !self.dirty_force_bodies.is_empty() {
            for rb_handle in self.dirty_force_bodies.drain(..) {
                if let Some(rb) = self.bodies.get_mut(rb_handle) {
                    rb.reset_forces(false);
                    rb.reset_torques(false);
                }
            }
        }

        // 扫描 NaN / Inf 隔离并回填位姿
        let mut pose_idx = 0usize;
        for &th in &self.tree_order {
            let tree_key = th.data().as_ffi();
            let Some(tree) = self.trees.get_mut(th) else {
                continue;
            };
            let root_record = read_body_pose_record(
                &self.origin,
                &self.bodies,
                &self.narrow_phase,
                tree.root_body,
                tree.root_collider,
                0.0,
                tree.quarantined,
            );
            if !is_pose_record_finite(&root_record) {
                tree.quarantined = true;
                quarantined_count += 1;
                if let Some(rb) = self.bodies.get_mut(tree.root_body) {
                    rb.set_linvel(Vec3::ZERO, false);
                    rb.set_angvel(Vec3::ZERO, false);
                }
                if event_count < out_events.len() {
                    out_events[event_count] = StepEventRecord {
                        kind: EVENT_KIND_QUARANTINED,
                        body_a: tree_key,
                        body_b: 0,
                        link_a: -1,
                        world_pos: [0.0; 3],
                        normal: [0.0, 1.0, 0.0],
                        impulse: 0.0,
                    };
                    event_count += 1;
                }
            }
            if pose_idx < out_poses.len() {
                out_poses[pose_idx] = if tree.quarantined {
                    LinkPoseRecord {
                        flags: FLAG_QUARANTINED,
                        quat_xyzw: [0.0, 0.0, 0.0, 1.0],
                        ..Default::default()
                    }
                } else {
                    root_record
                };
            }
            pose_idx += 1;

            for link in &tree.links {
                let joint_coord = link
                    .joint_handle
                    .and_then(|jh| self.multibody_joints.get(jh))
                    .and_then(|(mb, lid)| mb.link(lid))
                    .map(|l| l.joint().coords()[link.free_axis_idx] as f64)
                    .unwrap_or(0.0);
                let rec = read_body_pose_record(
                    &self.origin,
                    &self.bodies,
                    &self.narrow_phase,
                    link.body_handle,
                    link.collider_handle,
                    joint_coord,
                    tree.quarantined,
                );
                if pose_idx < out_poses.len() {
                    out_poses[pose_idx] = rec;
                }
                pose_idx += 1;
            }
        }

        StepBatchResult {
            substeps_executed: steps,
            native_nanos: t0.elapsed().as_nanos() as u64,
            active_trees: self.tree_order.len(),
            pose_records_written: pose_idx.min(out_poses.len()),
            event_records_written: event_count,
            quarantined_count,
        }
    }

    pub fn raycast(
        &self,
        origin_world: DVec3,
        dir_world: DVec3,
        max_distance: f64,
        collision_mask: u32,
    ) -> Option<RaycastHitRecord> {
        let dir = Vec3::new(dir_world.x as f32, dir_world.y as f32, dir_world.z as f32)
            .normalize_or_zero();
        if dir.length_squared() < 1e-6 || max_distance <= 0.0 {
            return None;
        }
        let local_origin = self.origin.world_to_local(origin_world);
        let ray = Ray::new(local_origin, dir);
        let filter = QueryFilter::default().groups(InteractionGroups::new(
            rapier3d::geometry::Group::ALL,
            rapier3d::geometry::Group::from_bits_truncate(collision_mask),
            rapier3d::geometry::InteractionTestMode::And,
        ));
        let qp = self.broad_phase.as_query_pipeline(
            self.narrow_phase.query_dispatcher(),
            &self.bodies,
            &self.colliders,
            filter,
        );
        let (col_handle, hit) = qp.cast_ray_and_get_normal(&ray, max_distance as f32, true)?;
        let hit_local = ray.point_at(hit.time_of_impact);
        let hit_world = self.origin.local_to_world(hit_local);
        let ud = self
            .colliders
            .get(col_handle)
            .map(|c| c.user_data as u64)
            .unwrap_or(0);
        Some(RaycastHitRecord {
            handle: ud,
            distance: hit.time_of_impact as f64,
            point: [hit_world.x, hit_world.y, hit_world.z],
            normal: [
                hit.normal.x as f64,
                hit.normal.y as f64,
                hit.normal.z as f64,
            ],
        })
    }

    pub fn impact_threshold_ns(&self) -> f32 {
        self.impact_threshold_ns
    }
}

fn is_pose_record_finite(rec: &LinkPoseRecord) -> bool {
    rec.pos.iter().all(|v| v.is_finite())
        && rec.quat_xyzw.iter().all(|v| v.is_finite())
        && rec.lin_vel.iter().all(|v| v.is_finite())
        && rec.ang_vel.iter().all(|v| v.is_finite())
        && rec.joint_coord.is_finite()
}

fn read_body_pose_record(
    origin: &WorldOrigin,
    bodies: &RigidBodySet,
    narrow_phase: &NarrowPhase,
    rb_handle: RigidBodyHandle,
    col_handle: ColliderHandle,
    joint_coord: f64,
    quarantined: bool,
) -> LinkPoseRecord {
    let Some(rb) = bodies.get(rb_handle) else {
        return LinkPoseRecord {
            quat_xyzw: [0.0, 0.0, 0.0, 1.0],
            flags: if quarantined { FLAG_QUARANTINED } else { 0 },
            ..Default::default()
        };
    };
    let wp = origin.local_to_world(rb.translation());
    let q = rb.rotation();
    let lv = rb.linvel();
    let av = rb.angvel();
    let grounded = narrow_phase
        .contact_pairs_with(col_handle)
        .any(|pair| pair.has_any_active_contact());
    let mut flags = 0u32;
    if grounded {
        flags |= FLAG_GROUNDED;
    }
    if rb.is_sleeping() {
        flags |= FLAG_SLEEPING;
    }
    if quarantined {
        flags |= FLAG_QUARANTINED;
    }
    LinkPoseRecord {
        pos: [wp.x, wp.y, wp.z],
        quat_xyzw: [q.x as f64, q.y as f64, q.z as f64, q.w as f64],
        lin_vel: [lv.x as f64, lv.y as f64, lv.z as f64],
        ang_vel: [av.x as f64, av.y as f64, av.z as f64],
        joint_coord,
        flags,
    }
}

fn build_trimesh_collider(
    vertices: &[f32],
    indices: &[u32],
    fix_internal_edges: bool,
    pose: Pose,
    friction: f64,
) -> Option<rapier3d::geometry::Collider> {
    let mut pts = Vec::with_capacity(vertices.len() / 3);
    for chunk in vertices.chunks_exact(3) {
        pts.push(Vec3::new(chunk[0], chunk[1], chunk[2]));
    }
    let mut tris = Vec::with_capacity(indices.len() / 3);
    for chunk in indices.chunks_exact(3) {
        tris.push([chunk[0], chunk[1], chunk[2]]);
    }
    let flags = if fix_internal_edges {
        TriMeshFlags::MERGE_DUPLICATE_VERTICES | TriMeshFlags::FIX_INTERNAL_EDGES
    } else {
        TriMeshFlags::MERGE_DUPLICATE_VERTICES
    };
    let builder = ColliderBuilder::trimesh_with_flags(pts, tris, flags).ok()?;
    Some(
        builder
            .position(pose)
            .contact_skin(0.0)
            .friction(friction.clamp(0.0, 5.0) as f32)
            .restitution(0.0)
            .collision_groups(InteractionGroups::new(
                Group::GROUP_1,
                Group::ALL ^ Group::GROUP_1,
                InteractionTestMode::And,
            ))
            .active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS)
            .build(),
    )
}

/// 构造碰撞形状及其局部朝向旋转：
/// - `CylinderX` 使用解析微倒角圆柱 `round_cylinder(border = 0.004 m)`：
///   - 相比 24 边凸棱柱（48 顶点），解析圆柱在 Rapier GJK/TriMesh 窄相快 3.5× 且接触点数减半；
///   - 相比旧版 3.125 cm 大圆角，4 mm 极细倒角保留平直轮底母线接触，彻底消除狭窄 0.5 m V 字沟的法线跳变，同时保留棱角微圆滑。
fn build_shared_shape_with_local_rot(spec: &ShapeSpec) -> (SharedShape, Quat) {
    match spec {
        ShapeSpec::CylinderX { radius, half_width } => {
            let r = radius.max(1e-3) as f32;
            let hw = half_width.max(1e-3) as f32;
            let rot = Quat::from_rotation_z(std::f32::consts::FRAC_PI_2);
            let border = 0.004_f32;
            let shape = if r > border * 4.0 && hw > border * 2.0 {
                SharedShape::round_cylinder((hw - border).max(0.01), (r - border).max(0.02), border)
            } else {
                SharedShape::cylinder(hw, r)
            };
            (shape, rot)
        }
        other => (build_shared_shape(other), Quat::IDENTITY),
    }
}

fn build_shared_shape(spec: &ShapeSpec) -> SharedShape {
    match spec {
        ShapeSpec::Box { hx, hy, hz } => SharedShape::cuboid(
            hx.max(1e-3) as f32,
            hy.max(1e-3) as f32,
            hz.max(1e-3) as f32,
        ),
        ShapeSpec::Sphere { radius } => SharedShape::ball(radius.max(1e-3) as f32),
        ShapeSpec::CapsuleY {
            radius,
            half_height,
        } => SharedShape::capsule_y(half_height.max(1e-3) as f32, radius.max(1e-3) as f32),
        ShapeSpec::CylinderX { radius, half_width } => {
            let (shape, rot) = build_shared_shape_with_local_rot(&ShapeSpec::CylinderX {
                radius: *radius,
                half_width: *half_width,
            });
            SharedShape::compound(vec![(Pose::from_rotation(rot), shape)])
        }
        ShapeSpec::Compound(children) => {
            let mut list = Vec::with_capacity(children.len());
            for (pos, quat, child) in children {
                let p = Pose::from_parts(
                    Vec3::new(pos[0] as f32, pos[1] as f32, pos[2] as f32),
                    Quat::from_xyzw(
                        quat[0] as f32,
                        quat[1] as f32,
                        quat[2] as f32,
                        quat[3] as f32,
                    )
                    .normalize(),
                );
                list.push((p, build_shared_shape(child)));
            }
            if list.is_empty() {
                SharedShape::ball(0.25)
            } else {
                SharedShape::compound(list)
            }
        }
        ShapeSpec::ConvexHull(verts) => {
            let pts: Vec<Vec3> = verts
                .iter()
                .map(|v| Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32))
                .collect();
            SharedShape::convex_hull(&pts).unwrap_or_else(|| SharedShape::ball(0.25))
        }
    }
}

fn build_generic_joint(link: &LinkSpec) -> (GenericJoint, usize) {
    let a1 = Vec3::new(
        link.anchor_parent[0] as f32,
        link.anchor_parent[1] as f32,
        link.anchor_parent[2] as f32,
    );
    let a2 = Vec3::new(
        link.anchor_child[0] as f32,
        link.anchor_child[1] as f32,
        link.anchor_child[2] as f32,
    );
    let axis = Vec3::new(link.axis[0] as f32, link.axis[1] as f32, link.axis[2] as f32)
        .normalize_or_zero();
    let unit_axis = if axis.length_squared() > 1e-6 {
        axis
    } else {
        Vec3::Y
    };

    // 将目标运动轴旋转对齐到关节局部 X 轴（LinX=0 或 AngX=3），保证所有 1-DoF 关节统一读取 axis_idx
    let basis_rot = Quat::from_rotation_arc(Vec3::X, unit_axis);
    let frame1 = Pose::from_parts(a1, basis_rot);
    let frame2 = Pose::from_parts(a2, basis_rot);

    match link.joint_kind {
        JOINT_PRISMATIC => {
            // 为棱柱悬架限位配置过阻尼液压橡胶止挡（6 Hz, ζ=1.5），
            // 仅在行程触底/伸尽时生效，彻底消除 1e6 Hz 刚性铁焊止挡在高速过隔行半砖/沟坎时引发的单帧 14g 弹飞！
            let mut jb = GenericJointBuilder::new(JointAxesMask::LOCKED_PRISMATIC_AXES)
                .local_frame1(frame1)
                .local_frame2(frame2)
                .contacts_enabled(false)
                .softness(SpringCoefficients::new(6.0, 1.5));
            if link.lower_limit.is_finite()
                && link.upper_limit.is_finite()
                && link.lower_limit <= link.upper_limit
            {
                jb = jb.limits(
                    JointAxis::LinX,
                    [link.lower_limit as f32, link.upper_limit as f32],
                );
            }
            (jb.build(), JointAxis::LinX as usize)
        }
        JOINT_REVOLUTE => {
            let mut jb = GenericJointBuilder::new(JointAxesMask::LOCKED_REVOLUTE_AXES)
                .local_frame1(frame1)
                .local_frame2(frame2)
                .contacts_enabled(false);
            if link.lower_limit.is_finite()
                && link.upper_limit.is_finite()
                && link.lower_limit <= link.upper_limit
            {
                jb = jb.limits(
                    JointAxis::AngX,
                    [link.lower_limit as f32, link.upper_limit as f32],
                );
            }
            (jb.build(), JointAxis::AngX as usize)
        }
        _ => {
            let jb = GenericJointBuilder::new(JointAxesMask::LOCKED_FIXED_AXES)
                .local_frame1(frame1)
                .local_frame2(frame2)
                .contacts_enabled(false);
            (jb.build(), 0)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_test_tank(pos: [f64; 3], wheels_per_side: usize) -> MultiBodySpec {
        let mut links = Vec::new();
        for side in [-1.0_f64, 1.0_f64] {
            let gid = if side < 0.0 { 1 } else { 2 };
            for i in 0..wheels_per_side {
                let z = -2.2 + (i as f64) * (4.4 / (wheels_per_side.saturating_sub(1).max(1) as f64));
                links.push(LinkSpec {
                    parent_index: -1,
                    joint_kind: JOINT_PRISMATIC,
                    anchor_parent: [side * 1.45, -0.55, z],
                    anchor_child: [0.0, 0.0, 0.0],
                    axis: [0.0, 1.0, 0.0],
                    mass_kg: 320.0,
                    inertia_diag: Some([40.0, 40.0, 40.0]),
                    friction: 1.0,
                    restitution: 0.0,
                    lower_limit: -0.22,
                    upper_limit: 0.22,
                    spring_stiffness: 420_000.0,
                    spring_damping: 32_000.0,
                    rest_position: 0.0,
                    max_motor_force: 900_000.0,
                    armature: 15.0,
                    collision_group: 0x0002,
                    collision_mask: 0xFFFD,
                    friction_group_id: gid,
                    drive_enabled: true,
                    shape: ShapeSpec::Sphere { radius: 0.36 },
                });
            }
        }
        // 炮塔方向机 + 炮管高低机
        let turret_idx = links.len() as i32;
        links.push(LinkSpec {
            parent_index: -1,
            joint_kind: JOINT_REVOLUTE,
            anchor_parent: [0.0, 0.75, 0.0],
            anchor_child: [0.0, 0.0, 0.0],
            axis: [0.0, 1.0, 0.0],
            mass_kg: 12_000.0,
            inertia_diag: Some([8000.0, 14000.0, 8000.0]),
            friction: 0.3,
            restitution: 0.0,
            lower_limit: f64::NEG_INFINITY,
            upper_limit: f64::INFINITY,
            spring_stiffness: 0.0,
            spring_damping: 2000.0,
            rest_position: 0.0,
            max_motor_force: 180_000.0,
            armature: 120.0,
            collision_group: 0x0004,
            collision_mask: 0xFFFB,
            friction_group_id: 0,
            drive_enabled: false,
            shape: ShapeSpec::Box {
                hx: 1.2,
                hy: 0.45,
                hz: 1.5,
            },
        });
        links.push(LinkSpec {
            parent_index: turret_idx,
            joint_kind: JOINT_REVOLUTE,
            anchor_parent: [0.0, 0.15, 1.1],
            anchor_child: [0.0, 0.0, -1.8],
            axis: [1.0, 0.0, 0.0],
            mass_kg: 2_200.0,
            inertia_diag: Some([2800.0, 2800.0, 150.0]),
            friction: 0.3,
            restitution: 0.0,
            lower_limit: -0.25,
            upper_limit: 0.35,
            spring_stiffness: 0.0,
            spring_damping: 800.0,
            rest_position: 0.0,
            max_motor_force: 90_000.0,
            armature: 40.0,
            collision_group: 0x0004,
            collision_mask: 0xFFFB,
            friction_group_id: 0,
            drive_enabled: false,
            shape: ShapeSpec::Box {
                hx: 0.14,
                hy: 0.14,
                hz: 2.4,
            },
        });

        MultiBodySpec {
            pos,
            quat_xyzw: [0.0, 0.0, 0.0, 1.0],
            base_mass_kg: 42_000.0,
            base_inertia_diag: Some([55_000.0, 88_000.0, 32_000.0]),
            base_friction: 0.5,
            base_restitution: 0.0,
            linear_damping: 0.02,
            angular_damping: 0.08,
            self_contacts_enabled: false,
            base_shape: ShapeSpec::Box {
                hx: 1.7,
                hy: 0.52,
                hz: 3.4,
            },
            links,
        }
    }

    #[test]
    fn test_origin_shifting_far_coordinates_precision() {
        let mut world = SparkRapierWorld::new(WorldConfig::default());
        let far = DVec3::new(10_000_000.0, 64.0, -10_000_000.0);
        world.create_static_box(far + DVec3::new(0.0, -0.5, 0.0), DVec3::new(50.0, 0.5, 50.0), 1.0);
        let tank = world.create_multibody(&make_test_tank([far.x, far.y + 1.1, far.z], 7));
        let mut poses = vec![LinkPoseRecord::default(); 20];
        let mut events = vec![StepEventRecord::default(); 8];
        for _ in 0..40 {
            world.step_batch(1.0 / 60.0, 3, &mut poses, &mut events);
        }
        let p1 = poses[0].pos;
        world.step_batch(1.0 / 60.0, 3, &mut poses, &mut events);
        let p2 = poses[0].pos;
        let drift = ((p2[0] - p1[0]).powi(2) + (p2[1] - p1[1]).powi(2) + (p2[2] - p1[2]).powi(2)).sqrt();
        assert!(drift < 5e-3, "far origin tank should settle cleanly, drift={drift}");
        assert!(poses[0].pos[1] > far.y + 0.3 && poses[0].pos[1] < far.y + 1.6);
        let _ = tank;
    }

    #[test]
    fn test_weighted_row_closure_constraint() {
        let mut world = SparkRapierWorld::new(WorldConfig::default());
        world.create_static_box(DVec3::new(0.0, -0.5, 0.0), DVec3::new(30.0, 0.5, 30.0), 1.0);
        let tank = world.create_multibody(&make_test_tank([0.0, 1.05, 0.0], 6));
        // 约束左侧 6 轮加权和趋近 0（闭环总长守恒检验）
        world.upsert_weighted_row(
            tank,
            &WeightedRowCmd {
                row_key: 1,
                terms: (0..6).map(|i| (i as i32, 1.0)).collect(),
                target_offset: 0.0,
                min_impulse: -500_000.0,
                max_impulse: 500_000.0,
                erp: 0.4,
                cfm: 1e-6,
            },
        );
        let mut poses = vec![LinkPoseRecord::default(); 18];
        let mut events = vec![StepEventRecord::default(); 8];
        for _ in 0..30 {
            world.step_batch(1.0 / 60.0, 3, &mut poses, &mut events);
        }
        let sum_q: f64 = (1..=6).map(|i| poses[i].joint_coord).sum();
        assert!(sum_q.abs() < 0.05, "weighted row should constrain sum of wheel travels, got {sum_q}");
    }

    #[test]
    fn test_point_impulse_momentum_conservation() {
        let mut world = SparkRapierWorld::new(WorldConfig {
            gravity: DVec3::ZERO,
            ..Default::default()
        });
        let spec = make_test_tank([0.0, 5.0, 0.0], 4);
        let total_mass = spec.base_mass_kg + spec.links.iter().map(|l| l.mass_kg).sum::<f64>();
        let tank = world.create_multibody(&spec);
        let mut poses = vec![LinkPoseRecord::default(); 16];
        let mut events = vec![StepEventRecord::default(); 8];
        world.step_batch(1.0 / 60.0, 1, &mut poses, &mut events);

        // 对炮管施加典型 120mm 主炮后坐冲量（沿 -Z 方向 35,000 N·s）
        let impulse = DVec3::new(0.0, 0.0, -35_000.0);
        world.apply_point_impulse(tank, 9, impulse, DVec3::new(0.0, 5.9, 3.0));
        world.step_batch(1.0 / 60.0, 1, &mut poses, &mut events);

        // 验证底盘获得负 Z 速度与真实抬头角速度（pitch）
        let expected_vz = impulse.z / total_mass;
        let vz = poses[0].lin_vel[2];
        assert!(
            (vz - expected_vz).abs() / expected_vz.abs() < 0.25,
            "recoil linear response mismatch: vz={vz}, expected~{expected_vz}"
        );
        assert!(poses[0].ang_vel[0].abs() > 1e-4, "eccentric cannon impulse must induce realistic hull pitch");
    }

    #[test]
    fn test_shared_friction_drive_and_wall_rejection() {
        let mut world = SparkRapierWorld::new(WorldConfig::default());
        world.create_static_box(DVec3::new(0.0, -0.5, 0.0), DVec3::new(60.0, 0.5, 60.0), 1.0);
        // 在车前方放置 4 格高垂直高墙
        world.create_static_box(DVec3::new(0.0, 2.0, 8.0), DVec3::new(10.0, 2.0, 0.5), 1.0);

        let tank = world.create_multibody(&make_test_tank([0.0, 1.05, 0.0], 7));
        for gid in [1, 2] {
            world.configure_friction_group(
                tank,
                &FrictionGroupCmd {
                    group_id: gid,
                    steady_surface_speed: 0.0,
                    target_surface_speed: 12.0,
                    max_total_drive_force_n: 160_000.0,
                    longitudinal_friction: 1.0,
                    lateral_friction: 1.2,
                    one_way_drive: false,
                    drive_sign: 0,
                    rolling_ratio: 0.03,
                    passive: false,
                },
            );
        }
        let mut poses = vec![LinkPoseRecord::default(); 20];
        let mut events = vec![StepEventRecord::default(); 8];
        let mut max_z = 0.0f64;
        let mut max_y = 0.0f64;
        for _ in 0..80 {
            world.step_batch(1.0 / 60.0, 3, &mut poses, &mut events);
            max_z = max_z.max(poses[0].pos[2]);
            max_y = max_y.max(poses[0].pos[1]);
        }
        // 坦克应该向前移动撞到墙停下或反弹，绝不能靠履带摩擦翻过 4 格高墙！
        assert!(max_z > 1.5, "tank should drive forward toward the wall, max_z={max_z}");
        assert!(max_z < 7.5, "tank must not climb over 4m vertical wall, max_z={max_z}");
        assert!(max_y < 2.2, "tank must stay grounded in front of 4m wall, max_y={max_y}");
    }

    #[test]
    fn test_cylinder_x_wheels_wake_from_sleep_and_drive_and_pivot() {
        let mut world = SparkRapierWorld::new(WorldConfig::default());
        world.create_static_box(DVec3::new(0.0, -0.5, 0.0), DVec3::new(80.0, 0.5, 80.0), 1.0);
        let mut spec = make_test_tank([0.0, 1.05, 0.0], 7);
        for link in &mut spec.links {
            if link.drive_enabled {
                link.shape = ShapeSpec::CylinderX {
                    radius: 0.36,
                    half_width: 0.30,
                };
            }
        }
        let tank = world.create_multibody(&spec);
        let mut poses = vec![LinkPoseRecord::default(); 20];
        let mut events = vec![StepEventRecord::default(); 8];
        // 先静置足够长时间让刚体完全进入休眠状态
        for _ in 0..120 {
            world.step_batch(1.0 / 60.0, 3, &mut poses, &mut events);
        }
        let z0 = poses[0].pos[2];
        for gid in [1, 2] {
            world.configure_friction_group(
                tank,
                &FrictionGroupCmd {
                    group_id: gid,
                    steady_surface_speed: 14.0,
                    target_surface_speed: 12.0,
                    max_total_drive_force_n: 220_000.0,
                    longitudinal_friction: 1.15,
                    lateral_friction: 1.32,
                    one_way_drive: false,
                    drive_sign: 0,
                    rolling_ratio: 0.03,
                    passive: false,
                },
            );
        }
        for _ in 0..60 {
            world.step_batch(1.0 / 60.0, 3, &mut poses, &mut events);
        }
        assert!(
            poses[0].pos[2] - z0 > 3.0,
            "sleeping cylinder-wheel tank must wake up and drive forward, dz={}",
            poses[0].pos[2] - z0
        );

        // 原地差速转向测试
        world.configure_friction_group(
            tank,
            &FrictionGroupCmd {
                group_id: 1,
                steady_surface_speed: 5.0,
                target_surface_speed: 5.0,
                max_total_drive_force_n: 220_000.0,
                longitudinal_friction: 2.5,
                lateral_friction: 0.30,
                one_way_drive: false,
                drive_sign: 0,
                rolling_ratio: 0.03,
                passive: false,
            },
        );
        world.configure_friction_group(
            tank,
            &FrictionGroupCmd {
                group_id: 2,
                steady_surface_speed: -5.0,
                target_surface_speed: -5.0,
                max_total_drive_force_n: 220_000.0,
                longitudinal_friction: 2.5,
                lateral_friction: 0.30,
                one_way_drive: false,
                drive_sign: 0,
                rolling_ratio: 0.03,
                passive: false,
            },
        );
        for _ in 0..40 {
            world.step_batch(1.0 / 60.0, 3, &mut poses, &mut events);
        }
        let mut wcs = vec![WheelContactRecord::default(); 64];
        let nc = world.read_multibody_wheel_contacts(tank, &mut wcs);
        assert!(nc > 0, "must report active static wheel contacts for post-solve traction");
        assert!(
            poses[0].ang_vel[1].abs() > 0.05 || poses[0].quat_xyzw[1].abs() > 0.05,
            "differential drive on cylinder wheels must yaw the hull, ang_vel_y={}, qy={}",
            poses[0].ang_vel[1],
            poses[0].quat_xyzw[1]
        );
    }

    #[test]
    fn bench_100_tracked_tanks_60hz_parallel() {
        let mut world = SparkRapierWorld::new(WorldConfig {
            solver_iterations: 4,
            ..Default::default()
        });
        world.create_static_box(DVec3::new(0.0, -0.5, 0.0), DVec3::new(400.0, 0.5, 400.0), 1.0);
        let tank_count = 100usize;
        let mut handles = Vec::with_capacity(tank_count);
        for i in 0..tank_count {
            let row = (i / 10) as f64;
            let col = (i % 10) as f64;
            let h = world.create_multibody(&make_test_tank(
                [(col - 4.5) * 14.0, 1.05, (row - 4.5) * 18.0],
                7,
            ));
            for gid in [1, 2] {
                world.configure_friction_group(
                    h,
                    &FrictionGroupCmd {
                        group_id: gid,
                        steady_surface_speed: 0.0,
                        target_surface_speed: 8.0,
                        max_total_drive_force_n: 160_000.0,
                        longitudinal_friction: 1.0,
                        lateral_friction: 1.2,
                        one_way_drive: false,
                        drive_sign: 0,
                        rolling_ratio: 0.03,
                        passive: false,
                    },
                );
            }
            handles.push(h);
        }

        let mut poses = vec![LinkPoseRecord::default(); tank_count * 17];
        let mut events = vec![StepEventRecord::default(); 64];
        // 预热 10 ticks
        for _ in 0..10 {
            world.step_batch(1.0 / 60.0, 3, &mut poses, &mut events);
        }
        world.pipeline.counters.enable();
        // 测量 10 个 MC tick（30 个 60 Hz 子步）含周期齐射后坐力冲量
        let t0 = Instant::now();
        for tick in 0..10 {
            if tick % 3 == 0 {
                for &h in &handles {
                    world.apply_point_impulse(h, 15, DVec3::new(0.0, 0.0, -25_000.0), DVec3::ZERO);
                }
            }
            let stats = world.step_batch(1.0 / 60.0, 3, &mut poses, &mut events);
            assert_eq!(stats.quarantined_count, 0);
        }
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let ms_per_substep = elapsed_ms / 30.0;
        let ms_per_tick = elapsed_ms / 10.0;
        println!(
            "[BENCH 100x 16-link MBT @ 60Hz] active_bodies={}, avg_substep={:.3} ms, avg_mc_tick(3x60Hz)={:.3} ms\n{}",
            world.islands.active_bodies().count(),
            ms_per_substep,
            ms_per_tick,
            world.pipeline.counters
        );
    }

    #[test]
    fn bench_10_cylinder_tanks_trimesh_vs_box() {
        for (label, use_trimesh, tris_per_tile) in [
            ("10x CylX on Box", false, 0usize),
            ("10x CylX on TriMesh (2 tris/4x4 tile)", true, 2),
            ("10x CylX on TriMesh (32 tris/4x4 tile)", true, 32),
        ] {
            let mut world = SparkRapierWorld::new(WorldConfig {
                solver_iterations: 4,
                ..Default::default()
            });
            if !use_trimesh {
                world.create_static_box(DVec3::new(0.0, -0.5, 0.0), DVec3::new(120.0, 0.5, 120.0), 1.0);
            } else {
                for tx in -4..20 {
                    for tz in -4..12 {
                        let ox = (tx * 4) as f64;
                        let oz = (tz * 4) as f64;
                        let mut verts = Vec::new();
                        let mut idxs = Vec::new();
                        if tris_per_tile == 2 {
                            verts.extend_from_slice(&[0.0, 0.0, 0.0, 4.0, 0.0, 0.0, 4.0, 0.0, 4.0, 0.0, 0.0, 4.0]);
                            idxs.extend_from_slice(&[0, 2, 1, 0, 3, 2]);
                        } else {
                            let mut vi = 0u32;
                            for x in 0..4 {
                                for z in 0..4 {
                                    let fx = x as f32;
                                    let fz = z as f32;
                                    verts.extend_from_slice(&[
                                        fx, 0.0, fz, fx + 1.0, 0.0, fz, fx + 1.0, 0.0, fz + 1.0, fx, 0.0, fz + 1.0,
                                    ]);
                                    idxs.extend_from_slice(&[vi, vi + 2, vi + 1, vi, vi + 3, vi + 2]);
                                    vi += 4;
                                }
                            }
                        }
                        world.create_static_trimesh(&verts, &idxs, true, DVec3::new(ox, 0.0, oz), [0.0, 0.0, 0.0, 1.0], 1.0);
                    }
                }
            }
            for i in 0..10 {
                let x = (i % 5) as f64 * 14.0;
                let z = (i / 5) as f64 * 18.0;
                let mut spec = make_test_tank([x, 1.05, z], 7);
                for link in &mut spec.links {
                    if link.drive_enabled {
                        link.shape = ShapeSpec::CylinderX { radius: 0.36, half_width: 0.30 };
                    }
                }
                let h = world.create_multibody(&spec);
                for gid in [1, 2] {
                    world.configure_friction_group(
                        h,
                        &FrictionGroupCmd {
                            group_id: gid,
                            steady_surface_speed: 8.0,
                            target_surface_speed: 8.0,
                            max_total_drive_force_n: 160_000.0,
                            longitudinal_friction: 1.15,
                            lateral_friction: 1.15,
                            one_way_drive: false,
                            drive_sign: 0,
                            rolling_ratio: 0.03,
                            passive: false,
                        },
                    );
                }
            }
            let mut poses = vec![LinkPoseRecord::default(); 10 * 17];
            let mut events = vec![StepEventRecord::default(); 64];
            for _ in 0..10 {
                world.step_batch(1.0 / 60.0, 3, &mut poses, &mut events);
            }
            world.pipeline.counters.enable();
            let t0 = Instant::now();
            for _ in 0..30 {
                world.step_batch(1.0 / 60.0, 1, &mut poses, &mut events);
            }
            let ms_per_tick = (t0.elapsed().as_secs_f64() * 1000.0) / 10.0;
            println!("=== {label}: {ms_per_tick:.3} ms / MC tick (3 substeps) ===\n{}", world.pipeline.counters);
        }
    }

    #[test]
    fn set_link_shape_shrinks_wheels_and_lowers_chassis() {
        let mut world = SparkRapierWorld::new(WorldConfig::default());
        world.create_static_box(DVec3::new(0.0, -0.5, 0.0), DVec3::new(40.0, 0.5, 40.0), 1.0);
        let spec = make_test_tank([0.0, 1.05, 0.0], 6);
        let wheel_count = 12usize;
        let tank = world.create_multibody(&spec);
        let mut poses = vec![LinkPoseRecord::default(); spec.links.len() + 4];
        let mut events = vec![StepEventRecord::default(); 32];
        for _ in 0..40 {
            world.step_batch(1.0 / 60.0, 3, &mut poses, &mut events);
        }
        let y_before = poses[0].pos[1];
        println!("BEFORE: root_y={y_before:.4} sleep={} w0_y={:.4} w0_q={:.4}", poses[0].flags, poses[1].pos[1], poses[1].joint_coord);

        // 瞬间将全部轮子从 0.36m 缩小为裸轮 0.24m（减少 0.12m）
        for i in 0..wheel_count {
            world.set_link_shape(
                tank,
                i as i32,
                &ShapeSpec::CylinderX {
                    radius: 0.24,
                    half_width: 0.20,
                },
            );
        }
        for _ in 0..40 {
            world.step_batch(1.0 / 60.0, 3, &mut poses, &mut events);
        }
        let y_shrunk = poses[0].pos[1];
        println!("SHRUNK: root_y={y_shrunk:.4} sleep={} w0_y={:.4} w0_q={:.4}", poses[0].flags, poses[1].pos[1], poses[1].joint_coord);
        assert!(
            y_before - y_shrunk > 0.07 && y_before - y_shrunk < 0.20,
            "Expected chassis to settle by ~0.12m after wheel shrink, got y_before={y_before:.4}, y_shrunk={y_shrunk:.4}"
        );

        // 修复履带：瞬间恢复轮子半径为 0.36m
        for i in 0..wheel_count {
            world.set_link_shape(
                tank,
                i as i32,
                &ShapeSpec::CylinderX {
                    radius: 0.36,
                    half_width: 0.30,
                },
            );
        }
        for _ in 0..40 {
            world.step_batch(1.0 / 60.0, 3, &mut poses, &mut events);
        }
        let y_restored = poses[0].pos[1];
        println!("RESTORED: root_y={y_restored:.4} sleep={} w0_y={:.4} w0_q={:.4}", poses[0].flags, poses[1].pos[1], poses[1].joint_coord);
        assert!(
            (y_restored - y_before).abs() < 0.04,
            "Expected chassis to restore to y_before={y_before:.4}, got y_restored={y_restored:.4}"
        );
    }
}
