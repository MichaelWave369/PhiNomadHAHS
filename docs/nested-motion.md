# R0.2 — Nested independent motion

Each concentric layer is a continuous sixfold radial annulus, ordered inside to outside by nominal radius. Its exterior is R + R a cos(6(theta - phase)); its cavity is that expression minus constant radial thickness t. Each layer has independent phase and amplitude bounded by its declared maximum. The core is a centered disk with prescribed angle zero. Lengths are normalized consistent units; angles are radians.

## Exact radial overlap and full-state clearance
For an adjacent pair, the outer layer cavity minus inner layer exterior is B + C cos(6 theta) + S sin(6 theta). B is outer nominal radius minus outer thickness minus inner nominal radius; C and S are the differences of their harmonic coefficients. The exact minimum radial gap is B - hypot(C,S). Negative means radial overlap; zero means touching. This is not minimum Euclidean surface distance. A tolerance of 1e-10 times the outermost radius reserves a near-zero uncertain band.

For arbitrary independent phases and allowed amplitudes, the minimum possible gap is B minus both maximum harmonic magnitudes. Positive gap beyond tolerance at every interface certifies non-intersection across all allowed configurations of these ideal continuous concentric 2D envelopes. It is not a discrete mesh, manufacturing, nonconcentric or 3D swept-volume certificate.

A motion experiment interpolates unwrapped phase and amplitude between validated endpoints, clamps floating-point interpolation to their bounds, and reports sampled minimum gaps and first sampled nonclear state. A failed full-state certificate does not prove every path collides; absence of sampled collision is not a continuous path guarantee.

## Experiments
Run node nested-demo.mjs. The default three-layer design uses core .35, radii .55/.8/1.15, thicknesses .04/.05/.06 and amplitude limits .08/.10/.12. Counterrotation has a full-state clearance certificate. A tighter two-layer control example has clear endpoints but overlapping intermediate configurations.

## Remaining boundaries
Independent prescribed phases and global amplitude limits are implemented. Individual lobe joints, off-center excursions, bearings, support geometry, manufacturing tolerance and 3D swept volumes remain open. No forces, torque, traction, stabilization or water dynamics are claimed.
