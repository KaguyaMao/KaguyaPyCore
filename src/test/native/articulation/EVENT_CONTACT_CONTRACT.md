# Fixed-step contact with a velocity jump

Experimental design, 2026-11-18. One actual 1/60 s world step, no intermediate
installation, at most twenty updates of the complete nonlinear system. This
design does not establish that an event candidate already passes the gates.

The retained predictive stage-velocity method passes smooth capture, gravity,
static startup and loaded support, but the unchanged drop ends step five at
y=0.014140208986773581 m, v=0.11299260846267289 m/s. It is not an acceptable
zero-restitution impact. A nonpositive contact work is insufficient.

For one impact during a step, introduce its time fraction a in (0,1), a common
configuration q*, pre/post momenta p-/p+, normal impulse P, and continuous-force
collocation stages on both sides. The two sets of stages, event fraction,
momentum jump and continuous normal forces form ONE coupled nonlinear trial.
The intervals describe the discontinuous trial trajectory; neither interval is
independently accepted, installed, advanced through Bullet or retried as a smaller
world step. This increases unknowns and work and is not a performance result.

At the event, require

    g(q*) = 0
    q+ = q-
    p+ - p- = J(q*)^T P
    0 <= P perpendicular to J(q*) M(q*)^-1 p+ >= 0

with zero restitution. Include centroid translation/momentum in M and J. Finite
capture and suspension forces act on both intervals with the unchanged authored
K/C. They are finite forces, so they do not provide an instantaneous impulse.
All joint and material owners participate in M and J. Preserve every redundant
contact equation and check its original physical residual, even if algebraic
unknowns are expressed in an independent force basis.

At fixed q*, the impact must satisfy the independently derived identity

    T+ - T- = .5 * (u- + u+)^T P <= 0.

The full step must also satisfy the original work, angular momentum, finite
capture, nonpenetration and restitution gates. Check trajectory extrema and the
endpoint velocity, not only stage values. Reject without installing any state
if an unrepresented additional onset/separation, a physical audit failure or
an unresolved event is found. Multiple events, three-dimensional friction and
loaded variable-geometry handoffs remain explicit work, not assumed extensions.

Initial touching contact is a persistent-force problem; a separating contact
must be free to release. Initial negative normal velocity at a touching point
requires an initial momentum jump rather than force-induced early rebound.
Geometric event selection must use gaps/derivatives and preserve simultaneous
rows. It must not recognize the drop fixture or use its analytic root in the
implementation. The original analytic root remains an independent test oracle.

Sources: Acary, DOI 10.1002/zamm.201400231, equation (21) for impulse work and
equations (23)-(26) for the limits of velocity-only complementarity;
Acary/Collins-Craft, DOI 10.46298/jtcam.13480, equations (49)-(55) for frictional
impact work. Those results do not by themselves prove this nonlinear design.
