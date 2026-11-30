# ΦNomadHAHS
**Hexasymmetric Adaptive Habitat System**

A research project inspired by a sixfold-symmetry drawing: a stable central living space surrounded by moving, potentially deformable layers. The exterior is intended to become the locomotion mechanism. A level core is a design objective, not an established capability.

## R0.1 — Geometry laboratory
This first executable model is a 2D six-lobed radial envelope and a circular core. It measures conservative geometric clearance and sampled flat-ground support-height variation as the shell phase changes. It does **not** simulate rolling, traction, torque, mass, fluid flow, suspension or stabilization dynamics. The core angle is prescribed, not physically solved. Independent nested layers are future work.

Requires Node.js 22+; no dependencies.
```sh
node --test
node demo.mjs
```

See [architecture](docs/architecture.md), [research roadmap](docs/roadmap.md) and [safety boundaries](docs/safety.md). Existing license retained.

**A stable home within a moving world.**
