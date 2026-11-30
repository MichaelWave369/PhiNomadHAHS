# ΦNomadHAHS
**Hexasymmetric Adaptive Habitat System**

A research project inspired by a sixfold-symmetry drawing: a stable central living space surrounded by moving, potentially deformable layers. The exterior is intended to become the locomotion mechanism. A level core is a design objective, not an established capability.

## R0.1 — Geometry laboratory
The original 2D six-lobed radial envelope measures conservative geometric clearance and sampled flat-ground support-height variation against a circular core.

## R0.2 — Nested independent motion
Concentric sixfold annuli have independent prescribed phases and bounded amplitudes. The model computes exact continuous radial overlap and an all-state non-intersection certificate, and demonstrates a collision missed by endpoint-only checks. See [nested-motion mathematics and limits](docs/nested-motion.md).

## R0.3 — First ground-contact dynamics experiment
A separate smooth convex support-function surrogate rolls under ideal applied torque, gravity and damping, checking sampled contact constraints and accounting for energy against a circular baseline. See [contact model](docs/contact-dynamics.md).

## R0.4 — Coupled stabilization experiment
Two dynamic coordinates for shell and offset cabin; gravity, equal-and-opposite internal motor torque, passive bearing damping, bounded attitude feedback and energy accounting. Compare drive-only, feedback and separately initialized unpowered motion. See [stabilization model and limits](docs/stabilization.md). These are planar surrogates, not full nested assembly dynamics. Uneven terrain, 3D interference, abrupt power loss and occupancy safety remain unresolved.

## R0.5 — First marine experiment
A separate sealed-sphere surrogate solves static displacement, freeboard, reserve buoyancy, gravity righting moments, and constrained surge/roll with imposed thrust and drag. Retained-water mass sensitivity includes an overload refusal. See [marine model and limits](docs/marine.md). No actual shell-driven water propulsion, flooding dynamics or nested cabin motion is established.

## R0.5.1 — Sixfold paddle coupling
Six rotating tangential-drag paddles produce modeled water forces and reaction torque, coupled to a dynamically solved eccentric cabin and internal motor. Reuses spherical flotation; fixed heave and empirical drag remain assumptions. See [paddle model and limits](docs/paddles.md). No hardware or land-water transition validated.

## R0.5.2 — Shore transition and abrupt outage
One planar trajectory combines compliant ramp contact, spherical buoyancy, six effective paddle forces, vertical motion and independently solved cabin angle. An exact scheduled motor cutoff splits integration steps. See [shore model and limits](docs/shore.md). Geometry, contact and fluid assumptions remain idealized; no physical demonstrator is qualified.

## R0.5.3 — Independent adaptive articulation
Six rate-limited radial segment footprints, mode-dependent demand mapping, exact synchronized 2D swept clearance, simulated jam/power-cut latching and a resisting-work proxy. See [articulation model and limits](docs/articulation.md). Not coupled to the shore forces; no physical fail-safe or hardware qualification.

## R0.5.4 — Coupled variable-geometry dynamics
Ten planar coordinates couple six moving radial masses with rotor, cabin and translation; individual ground and fluid forces, variable inertia and separate actuator work are solved. Stroke exits refuse rather than clipping. See [variable dynamics and limits](docs/variable-dynamics.md). Physical demonstrator remains unqualified.

## R0.5.5 — Passive load-bearing articulation
Passive radial springs and damped pre-limit bumpers, separate energy accounting and scheduled dual-drive cutoff. Original failed shore control retained. See [load-bearing model and limits](docs/load-bearing.md). No rigid lock, real brake or hardware qualification.

## R0.5.6 — Finite mechanical restraint and fault injection
Energy-accounted radial and relative rotor braking, single-servo disable and scheduled outage, measured drift and numerical negative controls. See [fault-restraint model and limits](docs/fault-restraint.md). No rigid hold or emergency arrest guarantee.

## R0.5.7 — Momentum-accounted radial locking
Ideal single radial constraint with inelastic engagement impulse, sustained reaction limits, lock drift and outage evidence. See [constraint-lock model and limits](docs/constraint-lock.md). No physical latch or emergency arrest qualification.

## R0.5.8 — Distributed locking and scheduled release
Coupled multi-constraint impulse/reaction solve, per-segment drift, load-gated release and persistent servo disable. See [distributed locking and limits](docs/distributed-lock.md). No autonomous recovery or hardware qualification.

## R0.5.9 — Sampled supervisory control
Deterministic simulated state feedback, rate-gated locks, conditional release, persistent fault isolation and latched power trips. See [supervisor model and limits](docs/supervisor.md). No physical safety qualification.

## R0.5.10 — Sensory integrity and runtime assurance
Timestamp/sequence guard, simulated watchdog and tilt disagreement, sampled low-load dwell, command interlock and deterministic in-memory replay. See [runtime assurance and limits](docs/runtime-assurance.md). No hardware qualification.

Requires Node.js 22+; no dependencies.
```sh
node --test
node demo.mjs
node nested-demo.mjs
node contact-demo.mjs
node stabilization-demo.mjs
node marine-demo.mjs
node paddle-demo.mjs
node shore-demo.mjs
node articulation-demo.mjs
node variable-demo.mjs
node load-bearing-demo.mjs
node fault-restraint-demo.mjs
node constraint-lock-demo.mjs
node distributed-lock-demo.mjs
node supervisor-demo.mjs
node runtime-assurance-demo.mjs
```

See [architecture](docs/architecture.md), [research roadmap](docs/roadmap.md) and [safety boundaries](docs/safety.md). Existing license retained.

**A stable home within a moving world.**
