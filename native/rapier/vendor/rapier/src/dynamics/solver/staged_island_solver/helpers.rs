//! Staged-solver entry points on [`ContactConstraintsSet`] and
//! [`VelocitySolver`]: generic (multibody) constraint init and the
//! multibody-only halves of buffer init and position integration.

use crate::dynamics::solver::SolverVel;
use crate::dynamics::solver::VelocitySolver;
use crate::dynamics::solver::contact_constraint::{
    ContactConstraintsSet, GenericContactConstraint, GenericContactConstraintBuilder,
};
use crate::dynamics::solver::manifold_store::ManifoldStore;
use crate::dynamics::solver::solver_contact_graph::SolverContactGraph;
#[cfg(feature = "dim3")]
use crate::dynamics::solver::velocity_solver::GyroParams;
use crate::dynamics::{IntegrationParameters, MultibodyJointSet, RigidBodyHandle, RigidBodySet};
use crate::math::DVector;
use parry::math::SIMD_WIDTH;

impl ContactConstraintsSet {
    /// Builds the generic (multibody) contact constraints for the staged solver.
    pub(super) fn compute_generic_constraints(
        &mut self,
        bodies: &RigidBodySet,
        multibody_joints: &MultibodyJointSet,
        graph: &SolverContactGraph,
        store: &ManifoldStore,
        jacobian_id: &mut usize,
    ) {
        let generic = graph.generic();
        let total_num_constraints = generic.len();
        self.generic_velocity_constraints_builder.resize(
            total_num_constraints,
            GenericContactConstraintBuilder::invalid(),
        );
        self.generic_velocity_constraints
            .resize(total_num_constraints, GenericContactConstraint::invalid());

        #[cfg(feature = "parallel")]
        if total_num_constraints >= 16 {
            use crate::math::DIM;
            use rayon::prelude::*;
            let mut offsets: alloc::vec::Vec<usize> =
                alloc::vec::Vec::with_capacity(total_num_constraints);
            let mut cur_jac = *jacobian_id;
            for r in generic {
                offsets.push(cur_jac);
                let manifold = store.get(*r);
                let nd1 = manifold
                    .data
                    .rigid_body1
                    .and_then(|h| multibody_joints.rigid_body_link(h))
                    .map(|m| multibody_joints[m.multibody].ndofs())
                    .unwrap_or(0);
                let nd2 = manifold
                    .data
                    .rigid_body2
                    .and_then(|h| multibody_joints.rigid_body_link(h))
                    .map(|m| multibody_joints[m.multibody].ndofs())
                    .unwrap_or(0);
                cur_jac += manifold.data.solver_contacts.len() * (nd1 + nd2) * 2 * DIM;
            }
            if self.generic_jacobians.nrows() < cur_jac {
                self.generic_jacobians.resize_vertically_mut(cur_jac, 0.0);
            }
            *jacobian_id = cur_jac;

            let jac_ptr = &mut self.generic_jacobians as *mut DVector as usize;
            let b_ptr = self.generic_velocity_constraints_builder.as_mut_ptr() as usize;
            let c_ptr = self.generic_velocity_constraints.as_mut_ptr() as usize;

            offsets
                .par_iter()
                .enumerate()
                .for_each(|(curr_id, &start_jac)| {
                    let r = generic[curr_id];
                    let manifold = store.get(r);
                    let mut local_jac_id = start_jac;
                    // SAFETY: each `curr_id` owns a disjoint builder slot, constraint slot,
                    // and pre-sized slice `[start_jac .. next_start_jac)` inside `generic_jacobians`.
                    unsafe {
                        let jac = &mut *(jac_ptr as *mut DVector);
                        let builder =
                            &mut *(b_ptr as *mut GenericContactConstraintBuilder).add(curr_id);
                        let constraint =
                            &mut *(c_ptr as *mut GenericContactConstraint).add(curr_id);
                        GenericContactConstraintBuilder::generate(
                            r,
                            manifold,
                            bodies,
                            multibody_joints,
                            builder,
                            constraint,
                            jac,
                            &mut local_jac_id,
                        );
                    }
                });
            return;
        }

        for (curr_id, r) in generic.iter().enumerate() {
            let manifold = store.get(*r);
            GenericContactConstraintBuilder::generate(
                *r,
                manifold,
                bodies,
                multibody_joints,
                &mut self.generic_velocity_constraints_builder[curr_id],
                &mut self.generic_velocity_constraints[curr_id],
                &mut self.generic_jacobians,
                jacobian_id,
            );
        }
    }
}

impl VelocitySolver {
    /// Initializes the solver buffers and multibody solver state; the plain rigid-body
    /// initialization is excluded, the staged solver performs it in parallel in its first stage.
    pub(super) fn init_solver_buffers_and_multibodies(
        &mut self,
        params: &IntegrationParameters,
        island_bodies: &[RigidBodyHandle],
        num_awake_soft_mass_points: usize,
        bodies: &mut RigidBodySet,
        multibodies: &mut MultibodyJointSet,
    ) {
        self.multibody_roots.clear();
        self.solver_bodies.clear();

        // The island's rigid bodies, then the awake soft bodies' particles.
        let aligned_solver_bodies_len =
            (island_bodies.len() + num_awake_soft_mass_points).div_ceil(SIMD_WIDTH) * SIMD_WIDTH;
        self.solver_bodies.resize(aligned_solver_bodies_len);

        self.solver_vels_increment.clear();
        self.solver_vels_increment
            .resize(aligned_solver_bodies_len, SolverVel::zero());

        // Reset every step so multibody/padding slots (which the body-copy stage
        // skips) read as gyro-disabled.
        #[cfg(feature = "dim3")]
        {
            self.solver_gyro.clear();
            self.solver_gyro
                .resize(aligned_solver_bodies_len, GyroParams::default());
        }

        // Assign solver ids to multibodies, and collect the relevant roots.
        let mut multibody_solver_id = 0;
        for handle in island_bodies {
            if let Some(link) = multibodies.rigid_body_link(*handle).copied() {
                let multibody = multibodies
                    .get_multibody_mut_internal(link.multibody)
                    .unwrap();

                if link.id == 0 || link.id == 1 && !multibody.root_is_dynamic {
                    multibody.solver_id = multibody_solver_id;
                    multibody_solver_id += multibody.ndofs() as u32;
                    self.multibody_roots.push(link);
                }
            }
        }

        self.generic_solver_vels_increment = DVector::zeros(multibody_solver_id as usize);
        self.generic_solver_vels = DVector::zeros(multibody_solver_id as usize);

        #[cfg(feature = "parallel")]
        if self.multibody_roots.len() >= 2 {
            use rayon::prelude::*;
            let mut ptrs: alloc::vec::Vec<usize> =
                alloc::vec::Vec::with_capacity(self.multibody_roots.len());
            for link in &self.multibody_roots {
                let mb = multibodies.get_multibody_mut_internal(link.multibody).unwrap();
                mb.update_velocities(bodies);
                ptrs.push(mb as *mut crate::dynamics::Multibody as usize);
            }
            let dt = params.dt;
            let bodies_ref: &RigidBodySet = bodies;
            ptrs.par_iter().for_each(|&ptr| {
                // SAFETY: each root in `multibody_roots` refers to a distinct `Multibody`;
                // `bodies` is read-only during mass-matrix and acceleration updates.
                let mb = unsafe { &mut *(ptr as *mut crate::dynamics::Multibody) };
                mb.update_mass_matrix(dt, bodies_ref);
                mb.update_acceleration(dt, bodies_ref);
            });
            for link in &self.multibody_roots {
                let multibody = multibodies
                    .get_multibody_mut_internal(link.multibody)
                    .unwrap();
                let mut solver_vels_incr = self
                    .generic_solver_vels_increment
                    .rows_mut(multibody.solver_id as usize, multibody.ndofs());
                let mut solver_vels = self
                    .generic_solver_vels
                    .rows_mut(multibody.solver_id as usize, multibody.ndofs());
                solver_vels_incr.axpy(params.dt, &multibody.accelerations, 0.0);
                solver_vels.copy_from(&multibody.velocities);
            }
            return;
        }

        for link in &self.multibody_roots {
            let multibody = multibodies
                .get_multibody_mut_internal(link.multibody)
                .unwrap();
            multibody.update_velocities(bodies);
            multibody.update_mass_matrix(params.dt, bodies);
            multibody.update_acceleration(params.dt, bodies);

            let mut solver_vels_incr = self
                .generic_solver_vels_increment
                .rows_mut(multibody.solver_id as usize, multibody.ndofs());
            let mut solver_vels = self
                .generic_solver_vels
                .rows_mut(multibody.solver_id as usize, multibody.ndofs());

            solver_vels_incr.axpy(params.dt, &multibody.accelerations, 0.0);
            solver_vels.copy_from(&multibody.velocities);
        }
    }

    /// The multibody part of `integrate_positions`, used by the staged solver
    /// (regular solver bodies are integrated in parallel by the workers).
    pub(super) fn integrate_multibody_positions(
        &mut self,
        params: &IntegrationParameters,
        is_last_substep: bool,
        bodies: &mut RigidBodySet,
        multibodies: &mut MultibodyJointSet,
    ) {
        #[cfg(feature = "parallel")]
        if self.multibody_roots.len() >= 2 {
            use rayon::prelude::*;
            let mut ptrs: alloc::vec::Vec<usize> =
                alloc::vec::Vec::with_capacity(self.multibody_roots.len());
            for link in &self.multibody_roots {
                let multibody = multibodies
                    .get_multibody_mut_internal(link.multibody)
                    .unwrap();
                let solver_vels = self
                    .generic_solver_vels
                    .rows(multibody.solver_id as usize, multibody.ndofs());
                multibody.velocities.copy_from(&solver_vels);
                ptrs.push(multibody as *mut crate::dynamics::Multibody as usize);
            }
            let dt = params.dt;
            let bodies_ref: &RigidBodySet = bodies;
            // Stage 1 (parallel): integrate + forward_kinematics are strictly per-multibody and read-only on `bodies`.
            ptrs.par_iter().for_each(|&ptr| {
                let mb = unsafe { &mut *(ptr as *mut crate::dynamics::Multibody) };
                mb.integrate(dt);
                mb.forward_kinematics(bodies_ref, false);
            });
            // Stage 2 (serial, lightweight): write back body transforms & sync rigid-body velocities.
            for link in &self.multibody_roots {
                let multibody = multibodies
                    .get_multibody_mut_internal(link.multibody)
                    .unwrap();
                multibody.update_rigid_bodies_internal(bodies, !is_last_substep, true, false);
                if !is_last_substep {
                    multibody.update_velocities(bodies);
                }
            }
            if !is_last_substep {
                let bodies_ref2: &RigidBodySet = bodies;
                // Stage 3 (parallel): mass-matrix Cholesky/LU factorization & acceleration solve per multibody.
                ptrs.par_iter().for_each(|&ptr| {
                    let mb = unsafe { &mut *(ptr as *mut crate::dynamics::Multibody) };
                    mb.update_mass_matrix(dt, bodies_ref2);
                    mb.update_acceleration(dt, bodies_ref2);
                });
                for link in &self.multibody_roots {
                    let multibody = multibodies
                        .get_multibody_mut_internal(link.multibody)
                        .unwrap();
                    let mut solver_vels_incr = self
                        .generic_solver_vels_increment
                        .rows_mut(multibody.solver_id as usize, multibody.ndofs());
                    solver_vels_incr.axpy(params.dt, &multibody.accelerations, 0.0);
                }
            }
            return;
        }

        for link in &self.multibody_roots {
            let multibody = multibodies
                .get_multibody_mut_internal(link.multibody)
                .unwrap();
            let solver_vels = self
                .generic_solver_vels
                .rows(multibody.solver_id as usize, multibody.ndofs());
            multibody.velocities.copy_from(&solver_vels);
            multibody.integrate(params.dt);
            multibody.forward_kinematics(bodies, false);
            multibody.update_rigid_bodies_internal(bodies, !is_last_substep, true, false);

            if !is_last_substep {
                multibody.update_velocities(bodies);
                multibody.update_mass_matrix(params.dt, bodies);
                multibody.update_acceleration(params.dt, bodies);

                let mut solver_vels_incr = self
                    .generic_solver_vels_increment
                    .rows_mut(multibody.solver_id as usize, multibody.ndofs());
                solver_vels_incr.axpy(params.dt, &multibody.accelerations, 0.0);
            }
        }
    }
}
