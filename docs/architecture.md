# Proposed architecture

- Habitat core: payload, floor, utilities and independent orientation reference.
- Stabilization interface: passive low center of mass, dampers and eventual active control; must manage drive reaction torque.
- Nested motion interfaces: candidate independently movable layers, inspired by NBG, not yet mechanically specified.
- HexaDrive: six repeating exterior lobes, with opposing pairs as a hypothesis for force distribution.
- Environment interface: traction on land and eventual water propulsion; no demonstrated performance.
- Supervisory controller: future PhiOS integration; safety-critical stabilization must not depend on desktop availability.

## R0.1 mathematical abstraction

r(theta, phase) = R [1 + a cos(6(theta - phase))], R > 0, 0 <= a < 1.
Units are arbitrary consistent length units; angles are radians. Sample a closed polygon at equally spaced world angles. A centered circular core has a conservative clearance bound R(1-a) cos(pi/N) - coreRadius, accounting for polygon edges. Positive clearance is necessary for this simplified geometry, not sufficient for real hardware. The sampled flat-ground support height is minus the minimum vertex y-coordinate. Sweep a 60-degree phase interval and report peak-to-peak height variation. No rolling displacement or time integration is inferred. Zero amplitude is a circular reference.

The sixfold envelope is one mathematical interpretation of the drawing, not a digitized reconstruction or a finalized mechanical design. Three-dimensional symmetry, segment joints, loads and motion paths remain unspecified.
