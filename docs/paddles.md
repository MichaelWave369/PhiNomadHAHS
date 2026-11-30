# R0.5.1 — Sixfold aquatic propulsion and cabin coupling

A first bridge between R0.4's internal drive reaction and R0.5's spherical hydrostatics. Reuse the latter for fixed equilibrium draft and reserve refusal. A sealed spherical shell carries six identical point-lumped tangential drag paddles on a single planar rotor. Shell angle q and cabin angle b are independent clockwise coordinates; the cabin mass center is below its pivot at b=0. No prescribed horizontal thrust or cabin orientation. No individual paddle articulation yet.

For blade i, a=q+i*pi/3, radius r, relative position (-r sin a,-r cos a), tangent (-cos a,sin a). Wet factor is clamp((draft-R+r cos a)/wetBand,0,1), a heuristic transition rather than an area integral. Tangential water-relative velocity vt=-u cos a+r*qdot. Tangential force ft=-.5*rho*Cd*area*wet*vt*abs(vt), horizontal force -cos a*ft, shell torque r*ft. Vertical component is reported per blade but constrained heave does no work. The sum satisfies F*u+Q*qdot=-sum(loss), loss=-ft*vt>=0. No CFD, lift, wake, added mass, ventilation or fluid interaction between blades. Constant empirical coefficients are illustrative only.

## Coupled equations
M=total mass; L=cabinMass*offset; C=cabin COM inertia+cabinMass*offset²; I=shell inertia+centered retained-water inertia; B=-L cos b. Let u=xdot,w=qdot,v=bdot. Internal motor m=clamp(drive+kp sin b+kd v,+/-maxTorque) when powered; tau=m-d(w-v). Then:
- M udot+B vdot = F-k*u*abs(u)-L*sin(b)*v²
- I wdot = Q+tau
- B udot+C vdot = -tau-gL sin b

The energy is .5 M u²+Buv+.5 C v²+.5 I w²-gL cos b. Motor work is signed integral of m(w-v); losses are paddle drag, hull drag k|u|³, bearing damping d(w-v)². No free propulsion from internal torque; water is the external reaction medium. A single internal actuator shares propulsion and attitude control. Negative mechanical work is not battery regeneration evidence.

Defaults: R=.5 m, shell 80 kg, cabin 100 kg, offset .12 m, inertias 8/12 kg m², paddle radius .55 m, effective area .015 m² per blade, Cd 1.2, wet band .04 m, drive 8 Nm, kp 30 Nm, kd 12 Nm s/rad, torque cap 25 Nm, 12 s at 5 ms. Fixed-step RK4 and sampled peak metrics; wet ramp is nonsmooth at its limits. Retained water is centered and fixed to shell in this surrogate. Paddle displacement is ignored. No physical scale validation.

Run node paddle-demo.mjs and node --test. Compare feedback, drive-only, no-blade control, retained water, overload; test periodicity, motor reaction, reversal, dissipation, and timestep refinement. These experiments are not a continuous land-water transition, full nested dynamics, safe flotation proof or hardware approval. Remaining R0.2–R0.5 gates stay open: 3D clearance, individual joints, irregular terrain, abrupt outage, waves, heave, slosh, real ingress, experimentally calibrated paddle thrust and actual transition. R0.6 hardware gate remains unqualified.
