# Projected Hamiltonian gradient and dissipative ports

Experimental candidate, 2026-11-18. Source: Brugnano, Iavernaro and Trigiante,
arXiv:1002.4394v1, equations (2), (6), (12)-(22). The cited result concerns the
conservative Hamiltonian problem; the dissipative/contact extension below is
an independent derivation, not a claim that the source proves that extension.

Let the trial trajectory sigma have degree s=8 on one continuous interval.
Let Pi be the orthogonal L2 projection onto degree-seven polynomials and let
z(t)=Pi grad H(sigma(t)). Define the trial equations by

    sigma_dot = J z + Pi F(q, z_p, lambda)

where J is the constant canonical skew matrix. For the discrete implementation,
evaluate the gradient projection with 32 positive Gauss nodes and the force
projection with the eight fundamental nodes. Neither set advances a world
substep. Since sigma_dot is a degree-seven polynomial,

    integral grad H(sigma) dot sigma_dot
      = integral z dot sigma_dot
      = sum_i b_i z_i dot F_i.

The J term cancels pointwise. For a finite capture with separation e(q), point
Jacobian difference B(q), authored C, and conservative potential K|e|^2/2 in H,
choose F_p=-B^T C B z_p. Its work is -C|B z_p|^2. The spring/damper constants
and the conservative physical attachment potential do not change. Prismatic
damping similarly contributes -c*z_p[j]^2. The discrete port velocity z_p is
the derivative of the trial coordinate polynomial, not an installed velocity
projection. At committed endpoints the physical velocity remains M(q)^-1 p.

A normal force uses the same point row B and centroid translation. Its power
is lambda*(B z_p+z_P). Force complementarity must use that same discrete
velocity; otherwise nonpositive contact work does not follow. Event momentum
jumps still use the actual fixed-configuration M and J and the original
pre/post physical velocities. Finite damping cannot supply an impulse.

These identities do not guarantee endpoint contact velocity, continuous
nonpenetration, physical pointwise constitutive accuracy, force limits, energy
quadrature accuracy, or nonlinear convergence. Preserve independent endpoint,
trajectory-bound, finite-capture, actual Bullet and twenty-update gates. For
non-polynomial H the projection quadrature is approximate: compare independent
line integrals and retain the original absolute work audit before committing.

The initial implementation is explicitly isolated to an event candidate. Until
the same equations are used and verified for smooth prediction, persistent
contact, all supported joints and actual world installation, its local result
cannot establish a common-method completion claim.
