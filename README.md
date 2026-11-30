# ΦNomadHAHS
**Hexasymmetric Adaptive Habitat System**

A research project inspired by a sixfold-symmetry drawing: a stable central living space surrounded by moving, potentially deformable layers. The exterior is intended to become the locomotion mechanism. A level core is a design objective, not an established capability.

## R0.1 — Geometry laboratory
The original 2D six-lobed radial envelope measures conservative geometric clearance and sampled flat-ground support-height variation against a circular core.

## R0.2 — Nested independent motion
Concentric sixfold annuli have independent prescribed phases and bounded amplitudes. The model computes exact continuous radial overlap and an all-state non-intersection certificate, and demonstrates a collision missed by endpoint-only checks. See [nested-motion mathematics and limits](docs/nested-motion.md).

Neither model simulates rolling, traction, torque, mass, fluid flow, suspension or stabilization dynamics. Core angle is prescribed, not physically solved. No human occupancy suitability is established.

Requires Node.js 22+; no dependencies.
```sh
node --test
node demo.mjs
node nested-demo.mjs
```

See [architecture](docs/architecture.md), [research roadmap](docs/roadmap.md) and [safety boundaries](docs/safety.md). Existing license retained.

**A stable home within a moving world.**
