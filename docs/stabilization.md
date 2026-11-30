# R0.4 — Coupled shell and cabin, first experiment

This is a planar two-degree-of-freedom constrained rolling surrogate, extending the smooth convex support geometry from R0.3 rather than the full R0.2 nested assembly. Coordinates q (shell) and b (cabin) increase clockwise; b=0 means the cabin center of mass lies directly below the central bearing. The pivot rolls without slip on flat ground, x'=h(q), y=h(q), with support h=R(1+a cos(6q)), a<1/35. Primes here denote differentiation with respect to q. Cabin center of mass is (x-l sin b, h-l cos b). The cabin is an ideal rigid body, not a collision-checked habitat.

## Lagrangian
Let w=qdot, v=bdot, m=cabin mass, M=total mass, l=offset, I=shell central inertia, J=cabin inertia about its center of mass. A=I+M(h²+h'²), B=ml(-h cos b+h' sin b), C=J+ml². Kinetic energy is .5 A w²+Bwv+.5 C v²; potential energy is Mg h-mgl cos b. The equations are:
- A qdd+B bdd = tau - .5 A_q w² - B_b v² - Mg h'
- B qdd+C bdd = -tau - B_q w² - mgl sin b
- tau=u-d(w-v), u=clamp(drive+kp sin b+kd v, +/- maxTorque) when powered, zero otherwise.

Internal torque appears with opposite signs. A single actuator is shared between locomotion and attitude control; no independently applied fictitious stabilization torque. Power=u(w-v); passive bearing loss=d(w-v)². Negative motor work is signed mechanical work, not a claim of battery regeneration. Cabin offset supplies a gravity restoring moment. Ground normal and friction are calculated from total mass acceleration using both bodies' center-of-mass accelerations, not just the pivot. Sampled invalid contact stops integration at the last accepted state. There is no slip/flight model.

## Experiments
Default units SI, 6 s, 2 ms RK4, 1 m nominal radius, .02 support amplitude, 6 kg shell, 4 kg cabin, .25 m offset, 3 and 1 kg m² inertias, 1 N m drive, .4 N m s bearing damping, 8 N m torque cap. Compare drive-only with drive-plus-feedback (kp=12 N m, kd=5 N m s); report distance, peak/RMS cabin tilt, inertial cabin COM acceleration (not occupant specific force), energy residual, contact and peak motor torque. A separate unpowered initial-disturbance case sets b=.2 rad, w=.4 rad/s. This is not an abrupt powered-to-unpowered transition. Feedback gains are illustrative, not optimized. Travel and work can differ: lower tilt does not establish superior propulsion. Peak quantities are sampled RK stages/endpoints, not continuous certified extrema. No settling threshold is asserted.

## Remaining gates
No actual individual nested joints, bearing loads, collision geometry, vertical suspension, 3D attitude, slopes, abrupt power transition, sensor error, controller delay or human safety validation. An unpowered cabin can swing. A single motor cannot independently specify both shell and cabin motion; further control allocation and mechanical design are required. Run node stabilization-demo.mjs and node --test.
