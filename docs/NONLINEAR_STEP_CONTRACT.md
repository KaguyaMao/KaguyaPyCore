# Nonlinear step contracts and unresolved integration work

2026-11-18. Experimental work, actual 60 Hz, one committed step, at most twenty
nonlinear updates. No production integrator has been selected by these notes.

## Preserved physical and diagnostic gates

The original local planar physical gates remain 5 mm capture/penetration,
1 J global/step energy gain, and 1e-8 residual acceptance. Additional independent
work/constitutive tests retain 1e-6 J / 1e-6 N s, displacement 1e-12 m and angular
balance 1e-8 kg m^2/s. The uncompressed static-startup 1e-12 m / 1e-7 N s limits
are strict diagnostics introduced by the experimental probe, not historical
user vehicle gates. None is relaxed or silently reinterpreted.

For one finite capture, retain `K=1152000000 N/m`, `C=19200000 N s/m`,
`U=K*|xA-xB|^2/2` and its original shear-capable Kelvin–Voigt law. Let `e=xA-xB`,
`u=dxA/dt-dxB/dt` and `f=-K*e-C*u`. The continuous power identity is
`d(T+U+Ug)/dt = -C*|u|^2 + Pexternal + Pcontact`. In particular damping cannot
produce positive work. Internal linear momentum cancels exactly; finite-error
shear damping has real couple `e cross (-C*u)` which must be retained in angular
balance. Zero kinetic rank does not erase a finite elastic constitutive load.

For every accepted step independently check actual energy, impulse–velocity
work, linear impulse balance, angular impulse about one common world origin,
physical endpoint displacement, and installed collision boundaries. The full
residual is always evaluated after trial solving. Rejection changes neither
committed physical state nor previously installed impulses/geometry. Residual
norms mix linear m/s and angular rad/s in the historical oracle; they are not
dimensionally interchangeable and alone cannot prove energy or torque accuracy.
At larger masses/speeds, use direct work/impulse audits instead of claiming a
1e-8 mixed residual automatically implies the absolute energy/angular gates.

Contact requires both no forbidden penetration and compatible velocity/work;
position-only support with midpoint translation permits an alternating endpoint
velocity. Friction must be tested under the final common normal load, both
tangents and the original Coulomb disk, rather than in a separate velocity pass.
Geometry/identity changes require the same-substep ownership policy plus a
separate safe loaded shape transaction. They cannot be implemented by teleport.

## Established causes

- Central differences of `min(lambda/m,gap/h)` mix branches around a tie. Exact
  active derivatives reduce static support errors without changing equations,
  tolerances, initial conditions or iteration count. Ties choose the gap branch;
  rank is evaluated on actual matrices, not a synthetic substitution.
- Original startup Newton matrices have full rank 10. SVD conditioning is about
  1.1e6–1.6e7, with small linear-solve residuals. They do not justify replacing
  the linear solver to repair an assumed rank defect.
- The stiff linear capture mode has eigenvalue about -19139.81 /s. Midpoint
  amplification at h=1/60 is about -0.98754, explaining the measured alternating
  static support error 0.4876533788 N s after sixty steps. Active differentiation
  cannot change this temporal error.
- Backward full-step force arms do not match orbital momentum transport; its
  1.1380615e-5 kg m^2/s pulse defect remains. Midpoint endpoint damping is not
  work-conjugate to midpoint displacement and adds 28.0444 J in the pulse.
- The radial direction projector has no unique limit at coincident endpoints.
  A smooth integrator must not hide that by selecting a special test direction.
- Large initial angular rate is not a theorem of Newton rejection. In the
  endpoint-damping scene it converges with both old and active derivatives;
  its dormant assertion and failure evidence remain. Actual force-bound and
  unsupported-input rejection provide independently guaranteed rollback gates.

## Director-coordinate collocation investigation

A useful candidate derivation uses planar state `(rY,rZ,c,s,vY,vZ,omega)`, with
`c=cos(theta)`, `s=sin(theta)` and derivatives `c'=-omega*s`, `s'=omega*c`.
An attachment at local `(a,b)` is `(rY+c*a-s*b,rZ+s*a+c*b)`, linear in position
and director. Its exact velocity uses these same derivatives; angular torque is
the attachment arm crossed with the same force. For the unconstrained planar
constant-inertia system, energy is quadratic in this state and total angular
momentum is linear/quadratic. `c*c+s*s` is another quadratic invariant.

A Runge–Kutta formula satisfying `b_i*a_ij+b_j*a_ji=b_i*b_j` propagates a
quadratic invariant exactly up to the stage-equation residual. The identical
identity gives the quadrature of physical damping power with positive weights.
Gauss collocation satisfies it. Internal stages are one coupled trial, not
additional committed physical steps. This suggests simultaneous energy,
momentum and director-length checks without projecting a solved state.

This is a derivation target, not a selected method. Linear independent analysis
finds the fast-mode amplification about 0.88216/0.76852/0.63679 for 4/6/8-stage
Gauss, compared to -0.98754 for one stage. Gauss is not L-stable: arbitrary
stiffness or a larger mechanism can still have poorly damped modes. Stage count
must not be tuned to a favorable test, and its cost/conditioning must be measured.
No candidate implementation or performance claim follows from these values.

Subsequent implementation: director Gauss passes the original smooth planar
static/pulse/conservation fixtures and four actual-Bullet installation checks.
It remains an experimental candidate: stage-position contacts inject energy,
whole-step displacement contacts alternate velocity, and predictive stage
velocity contacts rebound before a zero-restitution impact should occur.
The independent contact analysis preserves these failures, rather than treating
the nonpositive contact-power identity as a complete collision law.

Constrained prismatic stages preserve position invariants but Gauss does not
carry algebraic velocity constraints to the endpoint; actual Bullet readback
differs about 1.42e-8 m/s. Stiffly accurate Radau fixes that structural issue but
fails the retained energy/momentum audits. For a single RK tableau, combining
quadratic conservation with stiff accuracy and nonzero final weight is impossible:
the last diagonal invariant condition becomes b_s^2=0. This is not a no-go theorem
for partitioned methods or reduced-coordinate energy/momentum formulations.

The isolated reduced prismatic Hamiltonian uses global COM and rotation as
symmetry coordinates and generates every velocity from the same actual joint
map. Damped/conservative/native checks and independent energy-gradient audits
pass on the preserved rotating fixture. General finite captures, contact and
deforming geometry must still share that solve; no cross-candidate completion
claim follows. Reproduction and evidence are in
`SuperbWarfare:docs/physics/records/multibody-director-reduced-2026-11-18.md`.

Before adopting it, prove contact-stage and endpoint nonpenetration/velocity
compatibility, physical work and rollback in the original scenes, then constrained
suspension, 3D/friction and actual material geometry. A stage-normalized director
or end projection would invalidate the quadratic-invariant argument. Keep the
old backward/midpoint/radial/endpoint candidates and every original assertion.

The common canonical forest prototype now covers free roots, authored sliders
and finite Kelvin-Voigt captures in one solve. Momentum-rate residuals have force
units; they are retained separately from the physical acceptance norm. For each
stage, apply dt*M(q)^-1 to the momentum-rate defect and map both that velocity
defect and the kinematic-rate defect into every body's actual linear/angular
velocity. The ceiling remains 1e-8 and independent work/angular audits remain.
The frozen startup force defect 9.33e-8 corresponds to velocity defect 1.56e-11;
the old raw-force rejection is preserved in its investigation evidence.

Real native slider/material/capture installation and bound rejection pass on
the unchanged same-point closure fixture. That topology suppresses differential
suspension travel; its original >10um displacement assertion stays failed, and
the passing physical installation slice does not establish belt independence.

The centroid/contact extension now retains predictive stage-velocity contact as
an explicit failed-impact candidate. A separate single-onset trial solves event
time, normal impulse, and continuous pre/post stages simultaneously, with one
installation and a combined twenty-update budget. The original drop and initial
touching incoming block satisfy the zero-restitution gate; gravity/static/loaded
and actual Bullet installation also pass their stated slices. Polynomial path
audits retain their own 1e-9 m boundary tolerance, full enclosures and rejection
controls. This is not a general multi-event/3D/friction method.

A falling original five-body capture assembly exposes a remaining energy error:
the converged event trial rejects without commit at work defect 9.151e-4 J,
despite impulse-work and angular identities passing. Independent reconstruction
of the very same degree-eight post-impact path gives 8-point line integral
-132.7175575233 J versus energy change -132.7166424248 J. Orders 16, 32 and 64
agree at approximately -132.7166424234 J. This proves a quadrature defect for
that trajectory, not that increasing a diagnostic quadrature repairs the method.

HBVM research (Brugnano/Iavernaro/Trigiante, arXiv:1002.4394, equations (12)-(22))
uses the polynomial trajectory's projected Hamiltonian gradient. For dissipative
forces, an energy proof additionally requires work-conjugate projected velocity
and transpose loads. Simply evaluating original physical rates at more nodes
does not establish such a proof or preserve endpoint contact velocity. Both the
pointwise constitutive meaning and endpoint/kinematic residual must be checked
before any such candidate can replace the retained Gauss implementation.

Related research: Simo & Tarnow, *The discrete energy-momentum method*,
DOI 10.1007/BF00913408; Krenk, *Global format for energy–momentum based time
integration in nonlinear dynamics*, DOI 10.1002/nme.4745; Lens et al.,
*An energy preserving/decaying scheme for nonlinearly constrained multibody
systems*, DOI 10.1007/s11044-007-9049-3. Search snippets/abstract metadata were
available; full papers could not be retrieved in this session. The identities
above are independently derived and are not claimed as implementations copied
from those papers.

A single-corner release requires a continuous nonnegative incoming prefix, a descending released row and a compressive retained row through the unique root. Position and speed enclosures refer to that same instant on the stored flow. Independent midpoint rounding loses this constraint.

The departing gap certificate propagates a constrained event state on the stored outgoing flow. An exact affine row identity establishes zero initial angular acceleration. A bound on angular jerk gives the sign through the first panel. Nonlinear defects on that same flow, per-body impulses and installed readback require independent checks.

## Force-limited prismatic suspension

For a prescribed rest coordinate, let \(x\) be extension in metres, \(v\)
the extension rate, \(k\) the stiffness, \(c\) the damping and \(F\) the
absolute total force limit. Define \(S(a)=\operatorname{clamp}(a,-F,F)\).
The row applies \(J=-hS(kx_1+cv_1)\), where \(x_1=x_0+hv_1\).
The elastic storage is the integral of \(S(kx)\) from zero to \(x\).
It is quadratic up to \(|x|=F/k\) and grows linearly beyond that point.

Monotonicity of \(S\) gives
\((S(kx_1+cv_1)-S(kx_1))v_1\ge 0\).
Convexity of the elastic storage gives
\(U(x_1)-U(x_0)\le S(kx_1)(x_1-x_0)\).
Combining both yields \(U(x_1)-U(x_0)+Jv_1\le0\).
This identity is audited against the *installed* coordinate and reported
impulse. It applies to the backward-Euler transport of this prismatic row.

The historical 1000 N fixture still runs with its original quadratic
diagnostic and fails its 1 J global gate. At 90.124 mm extension that
diagnostic counts about 812 J of stored energy. The prescribed elastic
force can do at most 90.124 J of work over the same monotone travel.
The separately diagnosed contact recovery actually increases mechanical
energy by 2.911854619 J in the original startup. Both effects must be
accounted for. The candidate with the corrected closed-face detector and
bounded-law energy audit preserves the authored forces, geometry and 1 J
limits while checking every startup step. Reproduction and observed
contacts are recorded in [TESTING.md](TESTING.md).
