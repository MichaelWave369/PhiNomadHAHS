# R0.3 — First constrained ground-contact experiment

A rigid, planar, smooth convex shell rolls on flat stationary ground without slip until a sampled contact constraint fails. Total mass and constant central moment of inertia lump the payload and shell into one effective rolling body. This is a deliberately limited surrogate, not the R0.2 assembly. The torque is an ideal external generalized drive source, not an internally mounted motor; reaction torque, actual cabin orientation, deformation during motion, slip dynamics, impacts, terrain and bearings are unsolved.

## Geometry and units
Use SI units in this experiment. Let q increase clockwise, w = dq/dt, and let the ground support height be h(q) = R[1 + a cos(6q)]. This is a **support function**, not the R0.1 radial envelope. Strict convexity requires h + h'' > 0, hence 0 <= a < 1/35. The default a=.02 deliberately avoids nonconvex support. R0.1's 15% radial amplitude cannot be inserted here. Compare a=0 with a=.02 under identical radius, mass, inertia, drive, initial angle and damping.

For no-slip rolling, dx/dq=h, y=h, and effective generalized inertia M=I+m(h²+h'²). Derive from T=.5 M w² and V=mgh:
M dw/dt = torque - damping*w - mg h' - m h'(h+h'') w².
Horizontal acceleration is h dw/dt + h' w²; vertical acceleration is h' dw/dt + h'' w². Since applied drive is ideal pure torque, ground tangential force F=m ax and normal force N=m(g+ay). Check N>0 and |F|<=mu N. If a sampled stage fails, stop at the last accepted state and record the failed stage; no claim of slip or flight simulation.

## Evidence and numerical limits
Fixed-step RK4 with shortened final step, samples at RK stages and endpoints. Stage-based constraint checks are not continuous-event certificates. Report integrated drive work, damping loss, change of mechanical energy, residual deltaE-work+loss, peak absolute residual, distance, height ripple, min normal force, max friction ratio and accepted steps. Metrics include accepted RK stage estimates; these are not exact extrema. Default is 2 s at 1 ms, radius 1 m, mass 10 kg, inertia 5 kg m², torque 2 N m, damping .2 N m s, friction .8. Parameters illustrative, not a habitat scale prediction. Energy residual measures numerical consistency with the assumed model, not real-world efficiency.

Run node contact-demo.mjs and node --test. Compare the circle's closed-form acceleration, conservation, dissipation, gravity effects, failure cases and timestep refinement. No physical safety or occupancy evidence is established.
