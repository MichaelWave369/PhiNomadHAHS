# ΦNomadHAHS
**Hexasymmetric Adaptive Habitat System**

A research project inspired by a sixfold-symmetry drawing: a stable central living space surrounded by moving, potentially deformable layers. The exterior is intended to become the locomotion mechanism. A level core is a design objective, not an established capability.

## R0.1 — Geometry laboratory
The original 2D six-lobed radial envelope measures conservative geometric clearance and sampled flat-ground support-height variation against a circular core.

## R0.2 — Nested independent motion
Concentric sixfold annuli have independent prescribed phases and bounded amplitudes. The model computes exact continuous radial overlap and an all-state non-intersection certificate, and demonstrates a collision missed by endpoint-only checks. See [nested-motion mathematics and limits](docs/nested-motion.md).

## R0.3 — First ground-contact dynamics experiment
A separate, smooth convex sixfold support-function surrogate rolls under ideal applied torque, gravity and damping. It checks sampled friction and normal-force constraints, accounts for energy and compares against a circular baseline. See [contact model and limitations](docs/contact-dynamics.md). This is not dynamics of the nested assembly; actual cabin stabilization, internal drive reaction, irregular terrain and water remain unsolved. No human occupancy suitability is established.

Requires Node.js 22+; no dependencies.
```sh
node --test
node demo.mjs
node nested-demo.mjs
node contact-demo.mjs
```

See [architecture](docs/architecture.md), [research roadmap](docs/roadmap.md) and [safety boundaries](docs/safety.md). Existing license retained.

**A stable home within a moving world.**
