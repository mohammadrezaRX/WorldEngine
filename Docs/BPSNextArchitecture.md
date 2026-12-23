# BPSNext — physics core and SandLab integration

Status: **Updated 2026-12-23.** The current `YourWorld` runtime separates the physical material representation from the BPS guide network. The live game uses `yw::physics::bps::BPSProbeSystem` for sparse, non-physical guide nodes; those nodes have no mass, volume, collision geometry or DEM bodies. The low-level BPSNext grain population and DEM simulation remain available as physical simulation modules, but the live continuous-heightfield SandLab does not yet run a discrete grain population.

## Current separation rule — 2026-12-23

- `BPSProbeSystem` owns only guide IDs, observed positions, activity, influence radii, motion signals and symmetric neighbor links. Its generic configuration accepts 4–10 anchors and enforces a hard maximum of 512 active guides; the current YourWorld mound starts with 10 anchors and uses a 60-guide application budget.
- `BPSProbeSystem` receives application impact and material-displacement observations. It computes normalized, distance-weighted neighborhood activity and motion; graph connectivity bridges preserve a single connected network, while distance attenuation prevents long bridges from broadcasting local impacts. Links are not springs, rigid rods or position-restoring constraints.
- Surface observations are applied as one batch per frame so the guide graph is rebuilt once. Sub-threshold per-frame movement is accumulated per guide; slow cumulative deformation eventually activates the node, while tiny sampling noise does not restart the stability dwell timer.
- Branching adds local guide nodes only. It never splits physical geometry or creates material. A significant application impact can allocate a small guide patch at the raycast location; continued local activity can allocate further branches under the guide budget.
- **Current impact-source limitation:** the live application currently creates an impact observation from the crosshair raycast and calibrated application values (1.15 N·s normal impulse, 0.30 N·s tangential impulse, 1.80 m influence radius). This is not yet a callback containing a measured dynamic DEM contact impulse.
- The material field and rendered continuous surface are independently owned by YourWorld. Surface deformation is applied through conservative material redistribution and the local angle-of-repose solver. The heightfield transfer conserves its sampled height sum (uniform cell area), not a full three-dimensional granular mass/momentum state.
- The live YourWorld scene does **not** instantiate or step `BPSDemBridge` or `BPSNext::SimulationWorld` for the mound. Those remain standalone Engine modules with independent tests; the previous static-only bridge proxy build was removed because it had no dynamic bodies and was never stepped.
- The visible mound is a continuous heightfield mesh. User interaction is currently a CPU raycast against that field followed by a conservative impact crater/deposit and local repose relaxation. The Jolt world still has the ordinary flat ground collider, but game objects do not currently collide with the sand mound itself through DEM or Jolt.
- The heightfield renderer reports upload failures and impact updates attempt to restore the previous material field/surface if an upload fails. There is currently no active physical sand-collision surface in the live scene; this is a known integration gap, not a feature claim.
- Temporary guide branches are pruned only after the material solver reports stability and guide activity remains below its threshold for the configured dwell interval. Base anchors and material geometry remain. Dust remains unimplemented; no visual-only dust mass is spawned.

**Important scope note:** the live SandLab currently uses a persistent continuous heightfield plus conservative local redistribution. The standalone `BPSNext::SimulationWorld` and `BPSGrainPopulationGenerator` provide discrete-grain DEM building blocks, but they are not yet integrated as the active material solver in this scene. This implementation therefore fixes BPS ownership and lifecycle; it does not claim that the current live mound is already a fully coupled grain-level DEM simulation.

## Historical separation rule (superseded 2026-12-23)

The earlier runtime used `BPSParticleSystem` as a hidden support network and `BPSDemBridge` to advance temporary DEM marker bodies. That arrangement is retained below as historical context only; it is not the current YourWorld BPS architecture.

## Historical active sand aggregate runtime — 2026-12-08 (superseded 2026-12-23)

**The sand itself is not a DEM particle population.** It is a single continuous heightfield mesh with a persistent committed shape. Hidden BPS particles are auxiliary DEM markers used to describe local motion and support the aggregate's branch structure. Their virtual mass and collision volume are solver parameters only; they are not added to the bulk sand mass and are never rendered.

- A new aggregate starts with five hidden markers arranged on its main axes. The runtime limit is ten markers per active mound.
- Explicit symmetric network links form the branch skeleton. Damped spring forces along those links keep the marker structure coherent; each marker also has a damped support constraint around its reference location.
- Marker motion deforms the nearby region of the continuous mesh. The heightfield is volume-normalized against the committed aggregate so marker proxy motion does not create or destroy bulk sand.
- If a local marker moves quickly, the runtime adds two nearby markers connected into the existing branch graph, up to the ten-marker cap. This increases detail only around the active region.
- When every support marker stays below 0.055 m/s for 1.25 seconds, the runtime bakes the current continuous surface into the committed heightfield, removes the temporary DEM bodies and clears the active support graph. The sand mesh remains.
- A later impact is ray-tested against that continuous mesh. It activates a new four-to-five-marker support graph, or adds local branch markers to an already moving aggregate.

The runtime intentionally does **not** call `BPSBranchingEngine` to split one marker's convex mesh into two visible sand pieces, and it does not use `BPSMergingEngine` to merge adjacent sand grains. In this model, a branch is a connection in the hidden support graph, not an instruction to create another piece of visible sand.

### Historical runtime collision and force model — 2026-12-08

The continuous render heightfield is now coupled to DEM through a bounded set of static convex triangular-prism patches. A 16×16 collision tessellation samples the current 128×128 working heightfield; each active cell is split into two closed convex prisms whose top triangles follow the sampled surface. New patches are registered before the previous set is retired, and the collision set is refreshed alongside the surface deformation. This gives DEM markers a real convex-contact surface rather than a render-only mesh.

The collision surface is a piecewise-planar approximation of the finer render heightfield, not an exact arbitrary non-convex heightfield primitive. Its resolution and contact seams still need runtime profiling and settling validation. The hidden support markers are initialized just above the generated mound surface to avoid starting deeply embedded in their own collider.

The initial mound peak is 2.40 m and the node/branch influence widths are 2.60 m / 1.05 m, with wider cross-graph spacing (0.85 m inner and 1.30 m outer offsets) to make the visible mound substantially taller and broader. Local support deformation uses a ±1.10 m vertical displacement envelope. The impact impulse is 1.20 N·s along the strike direction plus a 0.80 N·s upward component, applied at the selected proxy center to avoid accidental torque from the surface hit-point offset. The anchor spring remains 25 N/m; for a 0.12 kg proxy its ideal single-degree-of-freedom critical damping is about 3.46 N·s/m, so the runtime uses 3.2 N·s/m as a near-critical first calibration. Branch links use 16 N/m and 2.0 N·s/m, close to the reduced-mass critical-damping estimate for two equal 0.12 kg endpoints. These are calibrated starting values for this proxy network, not measured soil constitutive parameters.

The heightfield volume normalization still preserves integrated surface height, not a fully coupled 3D momentum/material solver.

### Future dust path — retained design, not implemented

Dust will use the same temporary-marker principle but with airborne support nodes: wind or impact activates a small linked branch structure, the moving nodes provide a coarse continuous dust envelope, and gravity brings that envelope down to form a new continuous aggregate. Once stable, the new geometry is committed and its temporary markers are removed. A small idle marker set (two to four) may later be used as local motion sentinels, with extra branches spawned only where motion is detected. No visual-only dust mass is to be spawned; the dust path must transfer material mass from the bulk aggregate.

## System 1 — mass properties

Implemented in:

- `Engine/include/YourWorld/Physics/BPSNext/MassProperties.hpp`
- `Engine/src/Physics/BPSNext/MassProperties.cpp`
- `Tests/Physics/BPSNextMassPropertiesTests.cpp`

The first mass model treats a representative as a homogeneous equivalent solid sphere whose volume is derived from `solidVolumeM3`. Its radius is:

`r = cbrt(3 V_s / (4 pi))`

Its isotropic inertia is:

`I = (2/5) m r^2`

The API intentionally does not accept `collisionRadius` or `representedVolume`. Those describe the bulk/collision envelope and must not silently change the material's mass distribution. All rotational quantities exposed by this subsystem (angular momentum, angular-impulse response and rotational kinetic energy) use this one inertia value.

This is a deliberately limited first model. It is not yet a full non-spherical inertia tensor. When the grain geometry is selected, the next mass-properties revision must derive its inertia from that geometry while preserving the distinction between true solid volume and the collision envelope.

## Validation

The standalone test checks the sphere inertia formula, radius/volume scaling, mass scaling, angular momentum, angular-impulse response, rotational energy and rejection of invalid input. Passing these tests validates the internal consistency of this subsystem only; it does not validate granular settling or the full BPS physics.

 
## System 2 — particle geometry

Implemented in:

- `Engine/include/YourWorld/Physics/BPSNext/ParticleGeometry.hpp`
- `Engine/src/Physics/BPSNext/ParticleGeometry.cpp`
- `Tests/Physics/BPSNextParticleGeometryTests.cpp`

`ParticleGeometry` accepts a closed, consistently wound, convex triangle mesh. It verifies edge closure and orientation, checks convex supporting planes, computes signed volume moments in double precision, recenters the mesh at its volume centroid, and stores the full symmetric inertia tensor per unit mass at unit scale.

For requested true solid volume (V_s), the uniform geometry scale is (s = (V_s/V_0)^{1/3}), where (V_0) is the reference mesh volume. The mass tensor becomes (I = m s^2 I_0), where (I_0) is the reference mesh's centroidal inertia per unit mass. This is obtained from the polyhedral volume integrals, not a sphere-radius shortcut.

The API also exposes:
- a convex support-point query in the local center-of-mass frame;
- a bounding radius derived from the actual mesh vertices;
- full tensor multiplication and inversion for angular momentum and angular impulse;
- rotational kinetic energy using the same full tensor.

A regular icosahedron factory is included as the first canonical angular-grain shape. The mesh geometry is still standalone: no broad phase, GJK/EPA, contact solver, or live BPS integration has been added in this step.

### Validation

The dedicated test checks exact unit-cube volume and inertia, scaling to a larger solid volume, off-diagonal inertia terms for a rotated asymmetric box, inverse-tensor consistency, centroid recentering, support mapping, reversed but consistent face winding, rejection of open meshes, and the 12-vertex/20-face regular icosahedron.

 
## System 3 — convex narrow phase (GJK + EPA)

Implemented in:

- `Engine/include/YourWorld/Physics/BPSNext/ConvexCollision.hpp`
- `Engine/src/Physics/BPSNext/ConvexCollision.cpp`
- `Tests/Physics/BPSNextConvexCollisionTests.cpp`

Each convex instance supplies a geometry reference, world position, orientation quaternion and true solid volume. The collision system queries each mesh's support mapping in the corresponding local direction, transforms support points to world space, and forms the Minkowski difference.

GJK reduces a simplex to the closest point to the origin and returns a converged separation distance, A/B witness points and an A-to-B normal when the shapes are separated. When the origin is enclosed (or within the configured contact tolerance), EPA expands a containing tetrahedron and returns penetration depth, normal and approximate contact witnesses.

The EPA seed uses 26 fixed support directions in addition to the GJK simplex. This is a bounded initialization search, not a proof that every degenerate/touching configuration can produce a valid EPA tetrahedron. In such cases, the result can correctly report a GJK intersection while `penetrationValid` remains false; callers must not treat a fallback normal as a calibrated contact manifold.

### Validation

The dedicated Release test checks:
- exact separation distance and witness points for two axis-aligned cubes;
- A/B pair reversal for distance and normal;
- exact 0.5 m penetration for overlapping cubes;
- EPA normal and penetration symmetry under pair reversal;
- rotated convex-box overlap;
- touching within GJK tolerance;
- rejection of a zero quaternion and invalid iteration settings.

This subsystem remains an isolated narrow phase. It does not yet include a broad phase, friction, impulse solver, CCD, or live BPS integration. The standalone contact-manifold builder is described in System 5. EPA still returns one approximate witness pair; System 5 derives a face-clipped multi-point patch from that witness and the source geometry.

 
## System 4 — AABB spatial-hash broad phase

Implemented in:

- `Engine/include/YourWorld/Physics/BPSNext/BroadPhase.hpp`
- `Engine/src/Physics/BPSNext/BroadPhase.cpp`
- `Tests/Physics/BPSNextBroadPhaseTests.cpp`

The broad phase computes a tight world-space AABB from the actual local mesh vertices, true-solid-volume scale and orientation quaternion. It does not derive collision bounds from the mass-equivalent sphere.

A uniform 3D spatial hash inserts each valid AABB into all overlapped cells. Candidate pairs are filtered by exact AABB overlap (including the configured tolerance), sorted deterministically by input index and deduplicated because two AABBs can share many cells.

Very large AABBs or coordinates outside the safe cell-index range use an overflow list rather than being inserted into an excessive number of cells. Each overflow proxy is conservatively checked against every valid proxy. This prevents missed candidates but can degrade toward quadratic work when many proxies use the overflow path; tuning cell size and maximum cell occupancy remains a profiling task.

Diagnostics expose valid/invalid proxy counts, occupied cells, insertions, overflow proxies, raw pair checks, candidate count and maximum cell occupancy.

### Validation

The Release test checks:
- tight bounds for a rotated cube;
- multi-cell pair deduplication;
- rejection of same-cell AABB false positives;
- exact face-touch candidates;
- large-proxy overflow fallback, including a nearby overlap and a distant non-overlap;
- invalid transforms and duplicate/zero IDs;
- 400 dispersed small proxies without an all-pairs scan;
- exact pair-set agreement with brute-force AABB overlap across a deterministic 180-body mixed-scale and rotated scene.

Broad Phase only generates candidate pairs. It does not declare physical collision; GJK/EPA remains the narrow-phase authority. System 8 consumes its pairs inside the standalone BPSNext SimulationWorld; the active BPS runtime remains unchanged.

## System 5 — convex contact manifold

Implemented in:

- Engine/include/YourWorld/Physics/BPSNext/ContactManifold.hpp
- Engine/src/Physics/BPSNext/ContactManifold.cpp
- Tests/Physics/BPSNextContactManifoldTests.cpp

The manifold builder consumes a valid, converged GJK/EPA penetration result and the two convex instances. It transforms the actual mesh vertices into world space, discovers supporting planes from the triangle mesh, and merges coplanar triangles into one polygonal face. The face boundary is reconstructed with a 2D convex hull, so a triangulated square face is treated as one face rather than two independent triangles.

The builder chooses a reference face and an opposing incident face using the EPA normal, clips the incident polygon against the reference polygon's side planes, and emits paired surface anchors (pointA and pointB). Each point includes its midpoint, signed separation (negative for penetration), and the source face feature IDs. The reported normal is aligned to the selected reference face and always points from A toward B. The manifold is bounded to at most four points; excess clipped points are deterministically downsampled. If a valid face pair cannot be built, the valid EPA witness is preserved as an explicitly marked one-point fallback.

### Validation

The dedicated Release test checks:
- merging the two coplanar triangles on each cube face into a four-point contact patch;
- expected opposing surface anchors and 0.5 m penetration for overlapping cubes;
- A/B pair reversal, including swapped anchors and reversed normal;
- manifold construction for rotated convex boxes;
- rejection of invalid EPA penetration and a zero collision normal.

The builder is consumed by the standalone SimulationWorld in System 8. It does not itself retain contact IDs or impulses. The feature IDs identify source faces, not a complete persistent vertex/edge contact key. EPA remains the authority for deciding overlap and penetration validity; this builder only constructs a richer contact patch from that result.
## System 6 — sequential contact impulse solver

Implemented in:

- Engine/include/YourWorld/Physics/BPSNext/ContactSolver.hpp
- Engine/src/Physics/BPSNext/ContactSolver.cpp
- Tests/Physics/BPSNextContactSolverTests.cpp

The solver consumes a validated contact manifold and two body states. Dynamic-body inverse mass and the complete local polyhedral inertia tensor come from GeometryMassProperties, which in turn is derived from ParticleGeometry and true solid volume. The inverse inertia operation is transformed from local to world space by each body's orientation. Contact-point velocity includes both linear and angular velocity.

Normal constraints use sequential projected impulses. Accumulated normal impulses are clamped non-negative, restitution uses the larger body restitution and is gated by a configurable impact-speed threshold, and penetration correction is supplied as a capped Baumgarte velocity bias. Each impulse changes both linear velocity and angular velocity through the contact lever arm. Static bodies have zero inverse mass and zero angular response.

Coulomb friction is solved after the normal constraint at each contact. Tangential impulse is accumulated as a world-space vector and bounded by the static-friction cone; when that bound is exceeded, it is projected to the dynamic-friction limit. Pair material coefficients are combined using the geometric mean. The solver reports total normal and friction impulse magnitudes and the final normal residual.

### Validation

The Release test checks:
- equal-mass head-on impact and momentum sharing;
- restitution response with coefficient 0.5;
- off-centre impact producing angular velocity using the cube's geometry-derived inertia;
- static-body immovability;
- bounded Baumgarte penetration-bias speed;
- dynamic friction clamping to the Coulomb limit;
- static friction cancelling low-speed tangential slip;
- rejection of invalid body state and zero iteration budget.

Solver scope and limitations: this module updates velocities only; position and orientation integration are provided by System 8. It does not apply rolling resistance or perform a full complementarity solve. The fixed iteration count is a first sequential-impulse implementation and must be tuned with multi-contact pile scenarios. The solver is used by the standalone BPSNext SimulationWorld, not by the active BPS runtime.
## System 7 — contact persistence and warm starting

Implemented in:

- Engine/include/YourWorld/Physics/BPSNext/ContactPersistence.hpp
- Engine/src/Physics/BPSNext/ContactPersistence.cpp
- Tests/Physics/BPSNextContactPersistenceTests.cpp

Contact pairs are cached by stable, ordered body IDs. Each cached point stores both body-local surface anchors, the two face-feature IDs, the accumulated normal impulse, and the friction impulse expressed in body A's local frame. The pair also stores the local contact normal, last active frame and previous time step.

On the next frame, matching requires the same ordered pair, compatible face features, both local anchors within tolerance, and a sufficiently aligned world-space normal reconstructed from body A's current orientation. Matching is one-to-one: a cached point cannot be consumed by multiple new points. New contacts receive no old impulse. The warm-start result is aligned to the current manifold point order and carries a per-point matched flag.

The solver applies cached normal and tangential impulses before its Sequential Impulse iterations. Cached impulses are scaled by the bounded current/previous time-step ratio, the friction impulse is projected onto the current tangent plane and clamped to the static Coulomb limit, and the regular iterations then refine the result. A matched persistent contact does not trigger restitution again; this prevents repeated bounce energy injection in resting contacts. The solver returns per-point accumulated impulses so the persistence cache can be refreshed after a successful solve.

Inactive pair entries are pruned after a configurable frame age. Pair order is significant: the IDs supplied to cache lookup/store must use the same A/B ordering as the manifold and solver.

### Validation

The Release test checks:
- first-frame contacts are classified as new and store solved normal impulses;
- local-anchor matching survives small drift and common body translation;
- matched warm-start impulses are applied and stabilized by the solver;
- persistent resting contacts do not retrigger restitution;
- changed feature IDs and excessive anchor drift do not inherit stale impulses;
- large normal changes invalidate the old manifold;
- local anchors and normal survive a common body rotation;
- cached friction impulse follows the reference body's rotation;
- unrelated pair IDs cannot access one another's cache;
- stale pairs are rejected and pruned; invalid IDs and settings are rejected.

Limitations: matching currently uses face feature IDs plus local-anchor distance; vertex/edge feature topology is not yet represented by stable feature IDs. The cache is in-memory and single-threaded. System 8 supplies stable body IDs, consistent A/B pair order, successful-solve commits and once-per-frame pruning.
## System 8 — standalone discrete SimulationWorld

Implemented in:

- Engine/include/YourWorld/Physics/BPSNext/SimulationWorld.hpp
- Engine/src/Physics/BPSNext/SimulationWorld.cpp
- Tests/Physics/BPSNextSimulationWorldTests.cpp

SimulationWorld owns stable-ID body records and contact persistence. ParticleGeometry objects remain caller-owned and must outlive the bodies that reference them. Dynamic-body creation derives full GeometryMassProperties from the supplied mass and true solid volume; static bodies carry zero inverse mass and still participate in convex collision queries.

Each step validates the time step and all body states, applies gravity to dynamic velocities, predicts body poses, and builds broad-phase proxies from those predicted poses. SpatialHashBroadPhase supplies deterministic candidate pairs. Static-static pairs are skipped; each remaining candidate is checked by GJK/EPA. Valid penetrations are converted to ContactManifolds, matched against ContactPersistence, and passed to the sequential impulse solver with warm-start impulses. Successful per-point impulses are written back to the contact cache.

After all pairs have been processed, dynamic body positions are committed using their solved velocities and orientations are advanced using their solved angular velocities. Body states and the copied contact cache are committed together only after the step remains valid. Invalid time steps or body state are rejected without advancing the frame. Contact cache entries are pruned once per simulation step. The initial implementation is discrete, accepts time steps up to 0.1 seconds, and does not provide CCD or automatic substepping.

### Validation

The dedicated Release test checks:
- static and dynamic convex body creation and invalid/duplicate body rejection;
- full broad-phase, GJK/EPA, manifold, persistence and solver pipeline for two touching cubes;
- a resting cube remaining stable over 120 fixed-size steps and warm-starting on the following frame;
- a second dynamic cube falling onto a separate static support, colliding and settling over 150 steps;
- independent angular orientation integration for a remote free body;
- rejection of a zero time step without advancing frame or body state;
- body removal clearing the contact cache and full world reset.

System 8 is a standalone simulation API and testbed layer only. It has not been connected to the active BPSWorld, SandLab, renderer, Vulkan path, camera, Jolt integration or Sandbox executable. Fast-body tunnelling, continuous collision detection, multi-substep accumulation, position-level correction and large granular-pile stability remain for the validation stage.

## System 9 — physics validation and performance audit

Implemented in:

- Tests/Physics/BPSNextPhysicsValidationTests.cpp
- SimulationWorldStepResult diagnostics in Engine/include/YourWorld/Physics/BPSNext/SimulationWorld.hpp

The standalone Release validation test covers four independent scenarios:

1. **Free-flight conservation:** two separated dynamic bodies run for 120 steps at 1/120 s with zero gravity. Linear momentum and total translational-plus-rotational kinetic energy are compared before and after; the deterministic run reports zero momentum error and unchanged energy (0.283059 J).
2. **Multi-body pile:** 39 convex cube bodies use an exact, non-jittered support layout (25-body base, 13 directly supported bodies in the middle layer, and one centered top body). The scene runs for 600 steps at 1/120 s on a static 8 x 8 m support. It checks finite states, penetration, warm-start activity, support, final speed and bottom-layer horizontal drift. All upper bodies have direct support; the former corner-balanced four-body cap was removed because it intentionally permitted the upper stack to tip and spread.
3. **Broad-phase scaling:** 400 dispersed bodies are checked in one step. The spatial hash uses 0 raw pair checks and produces 0 candidates, compared with 79,800 possible all-pairs comparisons.
4. **CCD capability diagnostic at the System 9 stage:** the initial discrete-only implementation allowed a fast body to cross a thin static wall in one 0.01 s step. System 10 below adds the continuous collision path and replaces this limitation diagnostic with direct CCD regression tests.

Two contact robustness problems were found and corrected:

- A near-touching EPA result could be expanded by face clipping into an artificial deep overlap. For one observed pair, EPA depth was approximately 6.2e-8 m while the clipped manifold claimed 2.037 m. ContactManifold now rejects clipped anchors whose depth is inconsistent with EPA and falls back to the one-point EPA witness. A dedicated regression test covers this.
- Exactly touching polyhedra could be misclassified as a volumetric EPA intersection because the origin was allowed on the seed tetrahedron boundary. EPA seed validation now requires strictly positive barycentric weights. The narrow phase also checks support distances along the center axis and actual mesh face normals before building an EPA tetrahedron; zero-depth touching pairs are classified separately as touchingPairs, not invalidNarrowPhasePairs. The tetrahedron search stops at a well-conditioned seed and has a bounded fallback check budget, avoiding the former exhaustive 30-choose-4 scan for every candidate.

The pile fixture no longer adds random positional jitter or artificial vertical gaps. The exact support layout avoids initial overlaps that caused unwanted lateral separation impulses. The test now enforces tight limits: maximum manifold depth 0.03 m, final pair depth 0.02 m, bottom-layer horizontal drift 0.03 m, and final speed 0.05 m/s.

Current deterministic Release validation snapshot:

- 39 dynamic bodies, 600 steps at 1/120 s; 141,040 narrow-phase tests.
- 0 invalid narrow-phase pairs; 117,655 zero-depth touching pairs; 93,384 warm-started contact points.
- Maximum manifold penetration 0.01025 m; maximum final pair penetration 0.00913 m.
- Maximum bottom-layer horizontal drift 1.59e-7 m; maximum final linear speed 4.14e-6 m/s.
- Free-flight kinetic energy remains 0.283059 J; linear momentum error is 0.
- Simulation loop time 1,450.17 ms for 600 steps, averaging 2.417 ms per 1/120 s step (the fixed-step budget is 8.333 ms).
- 400-body broad phase: 0 raw pair checks versus 79,800 all-pairs comparisons.

Interpretation and remaining limits: these are controlled convex-box validation scenes, not proof of arbitrary granular-material accuracy. The 39-body fixture is a stable solver regression, not a realistic mound of irregular grains. It does not validate shape-diverse grains, high-friction heaps, dense thousands-body throughput or statistical angle-of-repose behavior. System 10 adds CCD for high-motion convex pairs; it does not yet provide large-scale granular-material validation, long-run heap relaxation, rolling resistance or irregular-grain pile behaviour.

System 9 modifies only BPSNext, its tests, CMake test registration and this architecture note. It does not activate or alter the frozen BPS Baseline, active Sandbox, renderer, Vulkan, camera or Jolt integration.


## System 10 — Continuous Collision Detection

Implemented in:

- Engine/include/YourWorld/Physics/BPSNext/SimulationWorld.hpp
- Engine/src/Physics/BPSNext/SimulationWorld.cpp
- Engine/include/YourWorld/Physics/BPSNext/BroadPhase.hpp
- Engine/src/Physics/BPSNext/BroadPhase.cpp
- Tests/Physics/BPSNextCcdTests.cpp
- Tests/Physics/BPSNextPhysicsValidationTests.cpp

The discrete SimulationWorld::step() now has an optional, enabled-by-default CCD path for pairs whose relative linear/angular travel exceeds the configurable motion threshold.

1. **Swept broad phase:** each moving body's start/end world AABBs are unioned. A conservative rotational expansion based on angular travel and the geometry bounding radius covers intermediate orientations. BroadPhaseProxy::sweptBounds lets the existing spatial hash generate candidates from these bounds without changing the discrete proxy path.
2. **Conservative advancement:** candidate pairs are evaluated with GJK distance. The relative linear-speed bound plus angular-speed-times-radius bound provides a conservative closing-speed estimate. The TOI loop advances toward the configured target distance, accounting for rotation, and returns the earliest impact in the remaining step.
3. **Impact response:** all bodies advance to the earliest TOI. The impact is re-evaluated, a contact point/manifold is built, and the existing sequential impulse solver applies normal impulse, restitution and friction. Contact persistence is used for warm-starting. The event loop repeats, so multiple impacts can be resolved during one fixed step.
4. **Fail-closed behaviour:** invalid GJK/TOI data, exhausted iteration budget or exhausted impact-event budget aborts the step transactionally. Body transforms, velocities, frame index and contact cache are not committed when CCD cannot establish a safe result. CcdFailureReason, detail, GJK iteration and distance diagnostics expose the failure rather than silently permitting a possible tunnel.

Default controls:

- CCD enabled; target separation 0.00025 m, plus a 0.000001 m numerical convergence allowance.
- Conservative advancement safety factor 0.8; maximum 32 TOI iterations per pair.
- Maximum 8 impact events per fixed step.
- CCD motion threshold 0.1 of the smaller body's diameter.
- TOI time tolerance 1 microsecond.

Dedicated Release regressions cover:

- A body moving at 1,000 m/s stopping at the near side of a 0.2 m-thick wall: final center x = -0.22525 m and final x velocity = 0 m/s.
- Two successive wall impacts and restitution within one 0.01 s step: two impact events are resolved and the body rebounds from the second wall.
- A head-on dynamic/dynamic sweep: two bodies rebound without crossing.
- A fast near miss: no false contact is generated and free-flight displacement is preserved.
- Deliberately insufficient TOI iteration budget: the step is rejected and world state remains unchanged.

The full BPSNext Release CTest group now passes 10/10 tests, including the dedicated CCD target and the 600-step 39-body stability/performance validation. The latter remains approximately 1.4–1.5 s for 600 steps on this machine, so the high-speed CCD path is not adding noticeable work to the tested low-speed pile fixture.

Known limits: CCD is selective rather than unconditional; slow-motion pairs continue through the discrete pipeline. A fixed-step update that exceeds the configured per-pair iteration or per-step impact budget is rejected rather than subdivided automatically. This is a conservative convex-body CCD implementation, not a full guarantee for every degenerate mesh, extreme rotational configuration or large dense granular scene. Broad-scale shape-diverse grain validation, automatic outer substepping and high-impact-count stress tests remain future work.

System 10 changes only BPSNext, its dedicated tests, validation tests, CMake registration and this architecture note. It does not activate or alter the frozen legacy BPS baseline, the old Sandbox implementation, renderer, Vulkan, camera or Jolt integration.


## Standalone visual testbed

A separate `YourWorldBPSNextSandbox` executable is defined by `Game/Sandbox/BPSNextSandbox.cpp`. It creates the existing SDL window and Renderer3D directly, then advances the BPSNext SimulationWorld; it does not call `Engine::initialize()`, so it does not create the legacy BPS scene or initialize the legacy Jolt world. It uses the same exact-touching, directly supported 39-cube + static-support layout as System 9 (25 base + 13 supported middle + 1 top).

Controls: left-click selects the nearest grain under the cursor and applies a 5 N*s world-space impulse at the picked point; Space pauses/resumes, R resets the scene, right-mouse drag orbits the camera, mouse wheel zooms, and Escape quits. The picked grain is highlighted. The executable is built separately from `YourWorldSandbox` at `Build/bin/Release/YourWorldBPSNextSandbox.exe`. It is compiled but intentionally not launched during automated validation; the user performs the interactive visual test.

### External impulse API

`SimulationWorld::applyImpulseAtPoint(id, impulseNs, worldPoint)` applies an external impulse to a dynamic body without exposing mutable body pointers to the sandbox. Linear velocity changes by `J / m`; angular velocity changes by the world-space inverse inertia tensor applied to `(worldPoint - centerOfMass) x J`, using the body's full geometry-derived local inertia tensor and orientation. Unknown IDs, static bodies, non-finite inputs and non-finite results are rejected without partially changing the body. The simulation-world unit test checks linear response, off-center angular response and rejection cases.

The sandbox cursor ray is transformed into each body's local frame and intersected with its geometry-derived oriented bounds to choose the nearest grain. The current 5 N*s impulse is a deliberately visible interaction stimulus, not a calibrated model of a human punch. Only the picked grain receives the external impulse; subsequent propagation to neighbors comes from BPSNext contact solving. The 39 unit cubes remain temporary test particles for inspecting contact response, not the final irregular, size-distributed sand grain population.


## System 11 — spatial particle network and split lineage

Implemented in:

- Engine/include/YourWorld/Physics/BPSNext/ParticleNetwork.hpp
- Engine/src/Physics/BPSNext/ParticleNetwork.cpp
- Engine/include/YourWorld/Physics/BPSNext/ParticleLineage.hpp
- Engine/src/Physics/BPSNext/ParticleLineage.cpp
- Engine/include/YourWorld/Physics/BPSNext/ParticleSystem.hpp
- Engine/src/Physics/BPSNext/ParticleSystem.cpp
- Tests/Physics/BPSNextParticleNetworkTests.cpp

The active BPS representation is now a spatial network, not a physical tree. Every live particle is an independent network member with a stable ID and its own position, orientation, linear velocity, angular momentum, mass and represented solid volume. The active network contains no parent ID, child list, root/leaf status or hierarchy depth.

Neighbor links are symmetric and spatial. The first implementation derives each particle's neighborhood radius from its represented solid volume using an equivalent-sphere radius. A pair receives a proximity link when its center distance is within the configured scale of the two radii plus a small skin distance. A uniform 3D spatial hash examines the surrounding 27 cells, then checks the exact pair distance before adding a link. The graph therefore supports neighbors in every 3D direction rather than a fixed six-direction lattice. updateState() rebuilds the spatial relation from the new particle position; particle removal clears reciprocal links. Initial populations can be inserted in one batch through addInitialParticles(), avoiding a full neighborhood rebuild for every initial grain. This first uniform grid uses a cell size based on the largest interaction reach, so extremely broad particle-size distributions may increase cell occupancy; a multi-level spatial index remains a later optimization to benchmark.

These links describe local spatial neighborhood, not confirmed physical contact. DEM's broad/narrow phase remains responsible for confirming geometry contact and computing forces. Explicit connect/disconnect APIs are available to external interaction systems, while a spatial rebuild replaces adjacency with the current proximity graph.

Split history is separate. BPSParticleLineage records initial particle IDs and parent-to-child provenance for each successful split. It does not store physical state, choose active particles or participate in neighbor queries. BPSParticleSystem coordinates the active network and this metadata as two independent structures.

### Validation

The Release test checks:
- spatial links in multiple 3D directions and rejection of distant pairs;
- reciprocal neighbor links and deterministic particle-ID enumeration;
- neighbor updates after particle movement;
- explicit link creation/removal and cleanup after particle removal;
- rejection of zero/duplicate IDs and invalid mass/volume/orientation;
- fail-closed handling of spatial-hash coordinates outside the safe integer range;
- independent active-network and lineage membership, plus clean reset.

System 11 replaces the previous tree-as-active-particle model. The old hierarchy implementation and its dedicated test have been removed from the active BPSNext build. It does not yet connect this graph to SimulationWorld, implement adaptive resolution, choose branching triggers, or modify the legacy BPS baseline, renderer, Vulkan, camera, Jolt or Sandbox.


## System 12 — conservative branching into the particle network

Implemented in:

- Engine/include/YourWorld/Physics/BPSNext/BranchingEngine.hpp
- Engine/src/Physics/BPSNext/BranchingEngine.cpp
- Tests/Physics/BPSNextBranchingEngineTests.cpp

BPSBranchingEngine::branch() now operates on BPSParticleSystem. It splits one currently active convex particle into two new particles. The parent is removed from the active spatial network, both children are inserted as independent active particles, and the spatial links are rebuilt using their new positions and represented volumes. Separately, BPSParticleLineage records that the two child IDs came from the parent ID. The lineage is historical metadata only; it is not used to determine neighborhood or activity.

The caller supplies two stable child IDs, a split-plane normal in the parent's local geometry frame, and a normalized offset fraction across the parent's projected extent. The parent mesh is uniformly scaled from its true represented solid volume, then every source triangle is clipped against both half-spaces. The two clipped boundaries receive a shared planar section. The section is triangulated from an interior center to preserve every perimeter edge, including collinear points introduced by triangulation diagonals; this prevents T-junctions and keeps each child mesh closed. Each result is passed through ParticleGeometry::buildConvex, which revalidates closure, consistent winding and convexity, and recenters it at its own volume centroid.

Child state is initialized as a partition of the parent's rigid velocity field:

- child solid volume is computed from its clipped physical mesh;
- child mass is proportional to its represented volume, retaining the parent's uniform density;
- child center position is the clipped solid's volume centroid transformed into world space;
- child linear velocity is parent linear velocity plus angular velocity crossed with the child-center offset;
- child spin angular momentum is computed from the child's full geometry-derived inertia tensor at the inherited angular velocity.

Before committing, the engine verifies total child volume, mass, linear momentum, angular momentum about the parent center of mass, and total translational-plus-rotational kinetic energy against the parent. Invalid geometry, degenerate or too-small splits, conservation errors and particle-system rejection leave both the active network and lineage unchanged. The successful result returns the two independently owned ParticleGeometry objects to the caller.

The API currently supports one plane and two convex children per call. More children are created by splitting an active child again. Geometry ownership remains with the caller and must be retained for later SimulationWorld integration. This system does not yet select where or when splitting should occur, perform merging, or connect network particles to the DEM simulation.

### Validation

The Release test checks:
- a side-2 cube split into equal half-volume children (8 m3 -> 4 + 4 m3);
- mass proportionality (12 kg -> 6 + 6 kg);
- preservation of linear momentum, angular momentum and kinetic energy with a rotated parent and nonzero angular velocity;
- parent removal from the active network and child activation;
- immediate symmetric spatial links between nearby children;
- separate split-lineage tracking and nested splitting;
- oblique plane clipping into two valid non-box convex meshes;
- a non-box regular icosahedral grain split at an oblique plane;
- support for globally reversed but consistent source mesh winding;
- rejection of unknown/retired parents, duplicate IDs, zero normals, invalid fractions and child volume below the configured minimum;
- transactional rejection without changing active particles or lineage.

System 12 updates the branching engine and its tests to the network architecture. It still does not automate adaptive branching, merge particles, synchronize geometries into SimulationWorld, modify the legacy BPS baseline, or change the Sandbox/renderer/Vulkan/Jolt paths.

 
## Remaining core roadmap — Systems 13–20

The current core plan contains 20 systems. Systems 1–12 are implemented; the following eight remain:

13. **BPS–DEM integration bridge** — retain particle geometries and synchronize active network particles with SimulationWorld bodies and DEM contacts.
14. **Grain population generator** — create initial grain populations with configurable size and shape distributions.
15. **Adaptive resolution controller** — select where and when to split particles using local motion, contact, impact and distance/detail signals.
16. **Particle merging engine** — merge compatible low-detail particles while checking mass, volume, momentum and energy behaviour.
17. **Granular contact model** — add granular-specific effects such as rolling resistance and calibrated friction behaviour beyond the current general convex contact solver.
18. **Particle lifecycle and budget manager** — manage IDs, geometry ownership, active counts, memory limits and safe resolution budgets.
19. **Sand-world integration** — connect the BPS/DEM material system to static terrain, obstacles and rigid environment bodies without coupling it to the renderer internals.
20. **BPS validation and benchmark suite** — validate heap formation, impact response, settling, conservation, size distributions and scaling under increasing particle counts.

Dust remains a separate later subsystem and is not included in this 20-system BPS core plan.

## System 13 — BPS–DEM integration bridge

Implemented in:

- Engine/include/YourWorld/Physics/BPSNext/BPSDemBridge.hpp
- Engine/src/Physics/BPSNext/BPSDemBridge.cpp
- Tests/Physics/BPSNextDemBridgeTests.cpp

BPSDemBridge owns copies of the convex geometry for every active particle that it registers. SimulationWorld body records point only to this owned geometry storage; the member destruction order ensures the simulation world is destroyed before those meshes. Initial particles register their geometry explicitly, and a successful BPSBranchResult can be adopted after the bridge verifies the child IDs are active and their lineage points to the reported parent.

synchronize() validates the full active network and lineage, checks that every active particle has valid geometry and mass properties, creates missing dynamic DEM bodies, and only then removes bodies whose particle IDs have retired. If creating a replacement body fails, newly added bodies are rolled back and existing bodies remain. Retired geometry is released only after its DEM body is removed. Existing bodies keep their live DEM state and contact persistence during topology-only synchronization.

step() synchronizes topology, runs one SimulationWorld step, converts every resulting body's transform and velocity back into BPSParticleState, reconstructs world-space angular momentum from the geometry's full inertia tensor, and updates all active network states in one batch. The network then rebuilds spatial adjacency from the new positions. The DEM solver is authoritative for motion during a simulation step; BPS owns the active particle graph and spatial neighborhood.

The bridge also forwards external point impulses to active DEM bodies. Material coefficients are currently bridge-level defaults because BPSParticleState does not yet include per-particle material data. Static terrain and environment bodies are not part of this bridge; they belong to the later Sand World integration system.

### Validation

The Release test checks:
- one-to-one creation of DEM bodies from active BPS particles;
- geometry lifetime and rejection of duplicate/inactive geometry registration;
- DEM gravity stepping and transfer of position/velocity back into BPS;
- world/local angular momentum conversion through the full inertia tensor;
- forwarding of external impulses and rejection of unknown particle IDs;
- successful branching, adoption of child geometries, parent-body retirement and child-body creation;
- continued network/lineage validity after a post-branch DEM step;
- rejection of a time step without falsely reporting a successful bridge step;
- missing-geometry detection before partial body creation;
- cleanup of owned geometries and DEM state.

Release validation result: Systems 1–13 pass 13/13 BPSNext tests. The BPSNext Sandbox target compiles but is not launched.

System 13 connects the standalone BPS network, conservative Branching Engine and DEM SimulationWorld. It does not yet implement particle population distributions, adaptive split decisions, merging, granular rolling resistance or environment integration.
## System 14 — grain population generator

Implemented in:

- Engine/include/YourWorld/Physics/BPSNext/GrainPopulation.hpp
- Engine/src/Physics/BPSNext/GrainPopulation.cpp
- Tests/Physics/BPSNextGrainPopulationTests.cpp

BPSGrainPopulationGenerator creates a deterministic initial set of convex grains. Each grain receives a stable sequential ID, an equivalent-volume diameter sampled from a clamped log-normal distribution, a shape selected using configurable weights (currently box or icosahedron), a uniformly sampled 3D orientation, and mass derived from material density times represented solid volume. The equivalent diameter defines the represented sphere volume; the selected convex mesh determines the grain's actual inertia tensor and bounding radius.

Placement is restricted to a user-specified axis-aligned region. A spatial hash accelerates rejection checks, while conservative bounding-sphere separation ensures that generated convex grains begin without geometric overlap. This is intentionally conservative: it may reject valid placements between irregular grains and is not intended as a dense-packing algorithm. If a placement budget is exhausted, generation fails as a whole and does not return a partial population.

The result includes total mass and volume, diameter range/mean, shape tags, geometry and particle states. makeParticleSeeds() converts the generated states into a single batch for BPSParticleSystem; the geometry objects can then be individually registered with BPSDemBridge. A fixed random seed reproduces the same population.

### Validation

The Release test checks:
- generation of a mixed-size population containing both configured convex shapes;
- mass = density × represented volume, valid geometry-derived inertia and normalized random orientations;
- diameter bounds, placement-region bounds and conservative non-overlap of every generated bounding-sphere pair;
- deterministic output for a repeated random seed;
- batch insertion into BPSParticleSystem and geometry registration/synchronization into BPSDemBridge;
- rejection of invalid settings, particle-ID overflow and an impossible placement region.

Known scope: this system generates a sparse non-overlapping initial population, not a fully settled granular heap. It uses two prototype grain families, log-normal size sampling and conservative sphere-based placement. More grain shapes, dense packing, settling and statistically calibrated aggregate distributions remain future refinements.

System 14 adds a repeatable, testable path from population settings to active BPS particles and DEM bodies. It does not choose adaptive refinement locations or simulate compaction.
## System 15 — adaptive resolution controller

Implemented in:

- Engine/include/YourWorld/Physics/BPSNext/AdaptiveResolution.hpp
- Engine/src/Physics/BPSNext/AdaptiveResolution.cpp
- Tests/Physics/BPSNextAdaptiveResolutionTests.cpp

BPSAdaptiveResolutionController evaluates every active particle and returns a ranked split plan; it does not perform geometry subdivision itself. The score combines a spatial impact field, contact count/normal impulse, tangential impulse, acceleration and relative-velocity shear against current spatial neighbors. Impact sources use a Gaussian distance falloff, so refinement pressure is strongest near an impact and decays with distance. Local shear is derived from the maximum neighboring relative speed divided by center separation.

Scores are normalized to [0,1] and combined with configurable weights. Each decision reports current and target equivalent diameter, impact influence, local shear, score, whether a split was accepted, and the reason it was rejected or deferred. A minimum score threshold prevents quiet regions from being refined; target diameter stays unchanged below that threshold. The controller applies a per-evaluation split budget, a global active-particle cap, a minimum resolution limit and per-particle cooldown after the caller notifies it that a split was committed.

Accepted IDs are sorted by descending score with stable-ID tie breaking. The caller passes these IDs to BPSBranchingEngine, then calls notifyBranched() after a successful branch. This explicit handoff keeps the controller from changing the particle network before geometry construction and conservation checks have succeeded.

### Validation

The Release test checks:
- impact hotspot score and split priority;
- distance falloff: remote particles remain below threshold and keep their current target diameter;
- local motion shear and contact/impulse signals;
- deterministic ranking and bounded scores/diameter targets;
- cooldown after a committed split;
- global active-particle capacity and per-evaluation split limits;
- quiet regions with no impact/observation signals remain coarse;
- rejection of duplicate/unknown observations and invalid settings.

System 15 implements decision-making for adaptive local detail. Its observations are caller-supplied; a later runtime orchestration step must gather per-particle impulses/contact metrics from the DEM contact pipeline and feed impact events into this controller. It does not merge particles or directly invoke BranchingEngine.
## System 16 — conservative particle merging

Implemented in:

- Engine/include/YourWorld/Physics/BPSNext/MergingEngine.hpp
- Engine/src/Physics/BPSNext/MergingEngine.cpp
- Tests/Physics/BPSNextMergingEngineTests.cpp

BPSMergingEngine discovers merge candidates only among spatial neighbors. Eligibility checks relative speed, relative density difference, center separation, recent normal impulse, acceleration and contact count. Candidate priority favors the quietest, most compatible pairs. Caller-provided per-particle observations represent recent activity; missing observations are treated as zero activity, so runtime integration should supply them whenever available.

A successful pair merge creates an equivalent-volume convex box whose aspect ratio is derived from the transformed source-geometry bounds around the combined center of mass. The box is scaled to exactly the sum of the source solid volumes. Mass and center-of-mass velocity are calculated from the source masses and linear momenta. Total angular momentum includes both source spin angular momenta and the orbital terms around the new center of mass. The merged angular state is retained as world-space angular momentum and later converted to angular velocity through the new full inertia tensor.

Rigid-body merging can dissipate kinetic energy because internal relative motion is removed. The engine reports energy before/after and the dissipated amount, and rejects a merge if the resulting rigid body would require more kinetic energy than the sources had (within tolerance). The active network atomically removes both sources, inserts the merged particle and rebuilds spatial links. BPSParticleLineage now records two parents for a merged particle, extending its provenance graph from a tree into a directed acyclic graph. BPSDemBridge adopts the new geometry and replaces the two source DEM bodies.

### Validation

The Release test checks:
- spatial-neighbor candidate discovery and rejection of recently active pairs;
- density compatibility and rejection of distant/non-neighbor merges;
- mass, volume, linear momentum and angular momentum conservation;
- non-increasing kinetic energy and explicit dissipated-energy reporting;
- two-parent lineage records and DAG integrity after merging;
- active-network replacement and DEM body/geometry replacement;
- rejection of inactive source IDs and invalid merge settings.

Known scope: the first merged shape is a volume-preserving convex box approximation aligned to world axes. It is not the exact geometric union or a general convex hull of arbitrary grains; this keeps the first merge path robust and bounded. A later shape-fitting refinement can improve aggregate envelopes without changing conservation semantics.

System 16 provides the inverse resolution operation to Branching at the particle-network level. It does not yet automate lifecycle scheduling or enforce a global particle budget across split and merge decisions.
## System 17 — granular rolling and torsional contact resistance

Implemented in:

- Engine/include/YourWorld/Physics/BPSNext/GranularContactModel.hpp
- Engine/src/Physics/BPSNext/GranularContactModel.cpp
- Tests/Physics/BPSNextGranularContactTests.cpp

GranularContactModel wraps the existing sequential normal/friction impulse solver. After the ordinary contact impulse is solved, it decomposes relative angular velocity into a component parallel to the contact normal (torsional spin) and a component perpendicular to the normal (rolling). Each enabled resistance mode applies an equal-and-opposite world-space angular impulse pair, limited by coefficient × effective contact radius × solved normal impulse. Static bodies remain immovable; a single dynamic body can still receive resistance against a static support.

The wrapper works on local body copies and commits their updated velocities only after all calculations pass finite-value and energy checks. It reports rolling/torsional angular impulse magnitudes and rotational kinetic energy dissipated. The model is configurable at SimulationWorld level and is used by both the discrete contact path and the CCD impact-event path. Default coefficients are zero and both modes are disabled, preserving the previous solver behaviour unless explicitly enabled.

### Validation

The Release test checks:
- direct contact activation of rolling and torsional resistance;
- reduction of relative spin with conservation of total dynamic angular momentum;
- non-increasing rotational kinetic energy and dissipated-energy accounting;
- disabled-mode equivalence with the base contact solver;
- response against a static support without imparting motion to the static body;
- rejection of invalid coefficients without partially changing solver bodies;
- integration into SimulationWorld contact solving and per-step resistance diagnostics.

Known scope: this is a bounded Coulomb-like resistance impulse model, not yet a calibrated soil/grain constitutive law. Coefficients are global SimulationWorld settings rather than per-material/per-grain properties, and rolling/torsional response is an approximation that will need calibration against granular benchmarks.

System 17 extends the DEM contact mechanics for granular material while keeping the existing contact solver as its baseline. It does not yet tune material-specific coefficients or automatically derive them from grain shape.
## System 18 — particle lifecycle and resource budgets

Implemented in:

- Engine/include/YourWorld/Physics/BPSNext/ParticleLifecycle.hpp
- Engine/src/Physics/BPSNext/ParticleLifecycle.cpp
- Tests/Physics/BPSNextParticleLifecycleTests.cpp

BPSParticleLifecycleManager tracks the active particle ID set separately from the BPS network and split/merge lineage. Initialization imports all known lineage IDs and requires an exact geometry-footprint record for every active network particle. The manager keeps cumulative geometry vertex/triangle counts and estimated mesh bytes, plus per-frame split and merge counters.

Particle IDs are allocated monotonically from a configurable starting point. The allocator skips every ID already known from lineage and fails transactionally at uint64 exhaustion. Reserved IDs may be consumed by successful branch/merge commits; unused reservations can be abandoned, but abandoned IDs are permanently retired rather than recycled.

Before a branch, canCommitBranch() checks parent membership, child IDs, fanout, split quota, active-particle cap and post-replacement geometry budgets. commitBranch() atomically replaces the parent's footprint with its children in the lifecycle accounting. Merge uses the corresponding two-source/one-result preflight and commit methods. beginFrame() resets per-frame quotas only when frame indices advance and rejects time reversal. validateAgainst() checks that manager active membership exactly matches the current BPSParticleSystem network and its lineage remains valid.

Geometry bytes are an estimate based on vertex and triangle storage unless the caller supplies an explicit larger footprint. The manager controls budgets and accounting; actual ParticleGeometry ownership remains in BPSDemBridge. Runtime orchestration must call lifecycle preflight before Branching/Merging and commit lifecycle changes only after the physical operation succeeds.

### Validation

The Release test checks:
- initialization against a live BPSParticleSystem and geometry footprints;
- monotonic ID allocation, retired/reserved-ID tracking and uint64 exhaustion;
- branch preflight/commit against active-count and geometry budgets;
- merge preflight/commit and two-source retirement accounting;
- per-frame split/merge quotas and quota reset on frame advance;
- geometry-vertex budget rejection and particle-budget rejection;
- consistency between lifecycle active IDs and the real BPS network after branch and merge;
- cancellation of reservations without ID reuse and complete manager reset.

System 18 adds bounded particle lifecycle accounting. It does not itself execute Branching or Merging and does not own actual mesh memory; those operations remain in their physics and bridge systems, coordinated by the caller.
## System 19 — sand-world static environment integration

Implemented in:

- Engine/include/YourWorld/Physics/BPSNext/SandWorld.hpp
- Engine/src/Physics/BPSNext/SandWorld.cpp
- Tests/Physics/BPSNextSandWorldTests.cpp

BPSDemBridge now supports bridge-owned static convex bodies in addition to dynamic BPS particle bodies. Static mesh copies are stored separately from dynamic particle geometry and remain alive for the lifetime of their SimulationWorld body. Static bodies survive BPS network synchronization and stepping, are not inserted into the BPS particle network, and can be removed independently. Dynamic and static geometry IDs are checked for collisions; bridge clear removes the simulation bodies before releasing either geometry store.

BPSSandWorld provides box-obstacle and arbitrary convex-obstacle registration, individual obstacle removal, ID enumeration and transactional construction of a rectangular arena. The arena consists of one floor slab and four walls, with explicit dimensions, wall height, floor height and a reserved static-body ID range. If any ID conflicts, the arena is rejected before creating any of its bodies; if a later body creation fails, previously created arena components are rolled back.

Static bodies use the material coefficients configured on BPSDemBridge. SimulationWorld gravity and the discrete/CCD contact pipeline act on dynamic BPS particles against these static boundaries. Environment objects remain separate from particle count, branching, merging and spatial-neighbor membership.

### Validation

The Release test checks:
- creation and ownership of a floor and four static arena walls;
- one-to-one dynamic particle synchronization while preserving all static environment bodies;
- rejection of dynamic-ID conflicts, duplicate obstacle IDs and invalid box dimensions;
- registration and removal of a custom convex static obstacle;
- actual gravity-driven grain settling on the floor through BPSDemBridge::step();
- BPS state synchronization without adding static environment bodies to the particle network;
- independent floor removal and the resulting change in the grain trajectory;
- clearing the environment while preserving dynamic particles and their geometry;
- preflight rejection of a static-ID collision without partially creating an arena.

Known scope: this is the physics/environment boundary layer, not a terrain heightfield, rendering integration or a complete terrain material model. The first arena uses convex box primitives and static rigid contact; deformable terrain and fluid/water coupling are outside the 20-system BPS core.

System 19 connects BPS/DEM particles to a static sand-world environment while keeping renderer and Vulkan paths unchanged.
## System 20 — end-to-end validation and spatial-network benchmark

Implemented in:

- Tests/Physics/BPSNextValidationBenchmarkTests.cpp

The final validation executable drives the current systems together without launching the interactive Sandbox. It generates a deterministic 16-grain mixed-shape population, registers each mesh with BPSDemBridge, adds a static ground obstacle through BPSSandWorld, initializes lifecycle accounting and advances the BPS–DEM bridge through a settling sequence. It verifies that physical contacts are solved, the active network and lifecycle manager remain consistent, and total mass and represented solid volume remain unchanged by DEM settling.

The test then supplies a localized impact observation and Gaussian impact source to BPSAdaptiveResolutionController, verifies that the intended grain is selected, reserves child IDs and preflights geometry budgets through BPSParticleLifecycleManager, performs an actual conservative Branching operation, commits the resulting footprints, adopts child geometries into BPSDemBridge and synchronizes the replacement DEM bodies. A post-branch step verifies network, lineage and lifecycle consistency again.

The settling benchmark explicitly disables CCD because this scenario is a low-speed granular settling validation, not a high-speed tunneling test. CCD remains separately covered by the dedicated conservative-advancement tests from System 10, including fast wall impacts, multiple impacts in one step, near misses, dynamic-body collisions and fail-closed budget exhaustion. The benchmark does not weaken or remove those CCD tests.

### Benchmark snapshot

Release run on the current development machine:

- 512 particles: 0.419 ms network insertion and spatial-link rebuild; 0 links in this sparse random distribution.
- 2,048 particles: 1.654 ms; 6 links.
- 8,192 particles: 6.517 ms; 48 links.

These are observational measurements from one run, not hardware-independent performance guarantees. The current uniform spatial hash chooses its cell size from the maximum interaction reach; extreme grain-size distributions and dense piles still need dedicated profiling and potentially a multi-level spatial index.

### End-to-end Release validation

The test generated 16 grains, completed 1,630 confirmed/solved contact pairs through the settling sequence, checked mass (1.58611 kg) and represented volume (0.000991322 m3), then adaptively split particle ID 14 and verified 17 active particles after the split. The test executable reported PASS.

System 20 completes the 20-system BPSNext core roadmap. This is a validated development core, not a claim of production-calibrated sand physics. Remaining known refinements include material-specific rolling/torsional calibration, richer irregular grain shapes and dense-packing generation, automatic DEM observation/event gathering for adaptive control, runtime orchestration of lifecycle preflight/commit, multi-level spatial indexing for extreme size ratios, better merge shape fitting, and dedicated scale benchmarks on representative workloads. Dust remains a separate future subsystem.

## Runtime sand refinement update — 2026-12-09

The interactive aggregate support budget is now separated conceptually into a coarse mound support and a local impact-detail budget:

- Up to 10 coarse support markers are used for the resting mound (the initial graph starts with 10).
- A local impact patch targets up to 50 additional hidden helpers.
- The total active helper ceiling for one mound is 60; this is a resource ceiling, not a fixed particle count.
- Local helpers are placed in a compact 2D golden-angle spiral around the impact instead of a line, and use a smaller 0.55 m influence radius. Coarse mound helpers use a 2.90 m influence radius.
- The visible mound peak target was raised to 3.00 m and the initial envelope sigma to 2.90 m.
- The render heightfield resolution was increased from 128x128 to 256x256 so the local impact patch can be represented with more spatial detail. The DEM collision approximation remains a separate coarser 16x16 cell tessellation.
- Local deformation now uses a narrow positive/negative transfer kernel pair (the broader ring is scaled by 1/2.25) to redistribute height near the moving support marker instead of globally rescaling the entire mound. This is an approximate heightfield material-transfer model, with small losses possible where the field clips at the ground.
- Support helpers are retained for a 3.50 s quiet interval before consolidation, rather than the previous 1.25 s.

This update improves local detail allocation and the surface response path, but it is not yet a calibrated granular constitutive model. Visual behavior, breakup resistance, settling quality and the coarse DEM collision approximation still require interactive validation. Dust remains deferred.


## Sand surface GPU capacity correction — 2026-12-09

A renderer capacity mismatch was found after increasing the engine heightfield from 128x128 to 256x256. The CPU mesh generator could emit more than the renderer's old 128x128x6 vertex limit, and the GPU vertex buffer was also allocated only for that old limit. In that case `updateSandSurface` rejected the generated mesh before upload, leaving the continuous mound invisible even though the BPS support graph and CPU heightfield had been created.

Both the GPU surface-buffer allocation and the upload-side vertex limit now reserve `256x256x6` vertices. This matches the maximum grid emission bound and fixes the concrete CPU-to-GPU capacity mismatch. Release builds of `YourWorldSandbox` and `YourWorldBPSNextSandbox` completed successfully. Runtime visual verification is still pending. The focused tests passed for DEM bridge, adaptive resolution, particle lifecycle and SandLab migration; `YourWorldBPSNextSandWorld` still fails its existing floor-removal trajectory assertion and needs separate physics investigation.


## Granular response and live BPS debug pass — 2026-12-09

The previous interactive aggregate was mechanically spring-tethered: each proxy was pulled toward its spawn position (25 N/m with 3.2 Ns/m damping), and graph branches applied Hooke-style pair forces (16 N/m with 2 Ns/m damping). Those forces made the support network behave like an elastic gel. The branch-force routine is now intentionally non-elastic: BPS links remain topology/debug data, while gravity, convex DEM contacts, friction and rolling/torsional resistance govern proxy motion. Linear/angular damping was reduced to 0.35/0.75 per second. Surface feedback gain was reduced below one to avoid a proxy chasing a receding collision surface.

A hit now performs a local heightfield excavation and deposits the removed height into a normalized surrounding rim, followed by a conservative local avalanche pass using a 34-degree repose threshold. The avalanche solver transfers height between neighboring cells only where the local slope exceeds the repose threshold; it is bounded to the impact region and does not globally blur the mound. The response remains a heightfield granular approximation, not a fully resolved grain-by-grain pile.

A lifecycle correction distinguishes first-time mound construction from impact after consolidation: when the support network is empty but a mound already exists, new helpers use the local impact spiral and local influence radius instead of recreating the initial broad mound envelope.

F1 now toggles a live 3D debug overlay: orange spheres show current DEM proxy positions and cyan links show the current BPS network adjacency. These are diagnostic helpers, not visible sand grains. Runtime visual/physical validation is still required. The collision surface remains a coarse 16x16 convex tessellation and is a known limit for sub-meter impact detail.


## Persistent granular avalanche pass — 2026-12-09

- Fixed a state-persistence defect in the local repose solver: each render-surface rebuild previously started from `sandCommittedHeightField`, relaxed a temporary copy, and discarded the solver's material-transfer result. The next rebuild therefore repeated the same short relaxation rather than continuing the avalanche.
- `rebuildSandSurface` now records the pre-relaxation heightfield, runs the local conservative solver, and commits only the solver-produced height delta into `sandCommittedHeightField`. DEM support-probe feedback itself is not baked a second time.
- The active flow neighborhood now spans at least 3.0 m around the impact so the upper slope can feed the impact hollow; the settling window is 4.5 s. The immediate impact solve uses 16 iterations, followed by 8 iterations per 100 ms surface rebuild while flow remains active.
- The repose threshold is set to 30 degrees (`tan(30°)`) as a loose-dry-sand starting calibration. Material moves only across neighboring height samples whose height difference exceeds the threshold for their spacing; pairwise transfers remain conservative except for ground clamping.
- Transfer rate and per-edge cap are numerical relaxation parameters for this heightfield approximation, not a claim that the current surface is a full grain-resolved DEM pile.
- Numerical model check on a 256×256 sample mound: repeated impact/settling passes preserved the discrete height sum to floating-point tolerance and changed 2,957 cells in the tested setup. This is a solver-level check, not an in-engine visual/runtime test.
- Known architectural limitation remains: the visible sand mass is a continuous heightfield; the BPS DEM particles are auxiliary support probes, not individual physical sand grains. Collision tessellation is still 16×16, so the next major fidelity step is a locally refined collision surface and/or a true local grain-resolved BPS patch.

## Local convex-grain patch — 2026-12-09

The impact path now attempts to activate a real, temporary convex-grain DEM population instead of allocating the previous 50 invisible support markers.

- Up to 256 local grains are generated with the existing BPSGrainPopulationGenerator.
- Mean equivalent diameter is 35 mm (bounded 25–45 mm), with a 16% diameter coefficient of variation and 1600 kg/m^3 material density.
- Grain shapes use convex boxes and icosahedra. Each particle has physical mass, solid volume, orientation, linear/angular state, and geometry-derived inertia.
- The existing BPSNext SimulationWorld advances the grains at the sand fixed step (120 Hz), with gravity, convex grain-grain and grain-terrain contacts, static/dynamic friction, rolling resistance, and torsional resistance.
- Before activation, the same total solid volume is removed from the local continuous heightfield. While grains move, their individual solid volumes are reconstructed into normalized Gaussian footprints on the continuous render surface; the discrete heightfield volume contribution is normalized per grain.
- The underlying collision surface is held fixed during the active grain patch. This avoids feeding the grain-derived render skin back as a collider against the grains themselves. Once the network settles and is consolidated, the final continuous surface is committed and collision is refreshed.
- The original small support set remains as auxiliary probes. The old 50-marker local-detail allocation is used only if real grain-patch activation fails.

Current limits:
- This is a mesoscopic local grain patch, not literal micron-scale sand. A 25–45 mm proxy-grain diameter is intentionally chosen to keep the current CPU convex solver bounded.
- The terrain collision tessellation is still 16×16. A separate adaptive local high-resolution collision patch is the next required step; it has not been implemented in this pass.
- The build and targeted regression tests pass, but the sandbox has not been launched for visual/runtime validation.

## Adaptive local collision refinement — 2026-12-09

The active grain patch now replaces a 2×2 block of the coarse 16×16 terrain collision grid with a 32×32 convex-prism patch. The patch is snapped to coarse-cell boundaries, so the coarse cells it replaces are omitted and the local cells meet the surrounding coarse grid without overlapping static terrain colliders. This yields approximately 7.8 cm local collision cells over the 2.5 m × 2.5 m refined region, versus 1.25 m coarse cells elsewhere.

The refined collision patch is built from the excavated base heightfield before the grains are activated. It remains fixed while the grains move, preventing the particles from colliding against a surface reconstructed from their own mass. When the grain population settles and is consolidated into the continuous heightfield, the temporary local refinement is retired and the normal coarse collision grid is rebuilt.

The sandbox has been rebuilt and the targeted nine-test regression set passes. It has not been launched; visual and live performance validation remain pending.

## Stable dense grain pile and impact revision — 2026-12-10

This pass replaces the sparse random impact cloud and synthetic crater response.

- Impact patch population increased to 384 convex grains (mean equivalent diameter 35 mm, bounded 32–38 mm, CV 5.5%, density 1600 kg/m^3).
- The generator supplies geometry and mass properties; positions are assigned to a compact 12×8×4 staggered close-packed pile above the sampled terrain.
- Placement checks every candidate against earlier grain bounding spheres and lifts it only enough to avoid initial overlaps when terrain height changes across the sloping mound.
- The artificial crater excavation is no longer called before grain motion. The existing surface gives up only the exact total solid volume assigned to the physical grain population, distributed with normalized local weights.
- Auxiliary support markers are removed from the DEM immediately after grain-patch activation. The impact impulse is applied only to physical grains, with a distributed normal impulse, a smaller radial spreading component, and an off-center application point for angular response.
- The grain-only continuous surface reconstruction uses a wider normalized footprint (at least 0.8 render-grid cells) to avoid sub-grid spikes while preserving each particle's represented solid volume.
- The local 30-degree repose solver now remains active while the grain patch is moving; its per-edge transfer rate/cap and per-rebuild iterations are reduced to prevent rapid flattening of the whole mound.
- DEM calibration adjusted to linear/angular damping 0.18/0.45 s^-1, static/dynamic friction 0.70/0.54, rolling resistance 0.04, and torsional resistance 0.015.
- F1 debug title now reports real grain count and auxiliary helper count separately.

The existing adaptive terrain collision patch remains 32×32 over the local 2.5 m × 2.5 m region, replacing the corresponding 2×2 block of the coarse 16×16 grid.

Build verification: both sandbox targets built successfully. Targeted regression verification: 9/9 tests passed (physics regression, world integration, contact solver, simulation world, particle network, adaptive resolution, granular contact, particle lifecycle, and SandLab migration).

Runtime visuals and frame-time under the 384-grain load are not yet validated; the sandbox was not launched in this pass.

## BPS.txt is the architecture source of truth — 2026-12-10

**Mandatory change rule:** before modifying any sand/BPS code, read `E:\World Engine\BPS.txt` first. That file is the canonical architecture specification. This implementation log is secondary and must not override it.

The previous sections titled **Local convex-grain patch**, **Adaptive local collision refinement**, and **Stable dense grain pile and impact revision** describe an experimental grain-as-sand implementation. They are **superseded and invalid for the current design**. Do not revive their 256/384-grain impact population or remove the BPS anchors during impact.

### Current implementation after the BPS architecture rewrite

- Sand is an independent continuous heightfield with its own persistent geometry and volume. Initial mound geometry is generated directly into the heightfield; it is not reconstructed from BPS nodes or their connection graph.
- The resting BPS network starts with 10 invisible anchor probes. Their horizontal principal axes and footprint are derived from the actual heightfield using a height-weighted covariance calculation; the positions are not random and are not a fixed world-space cross.
- BPS nodes are auxiliary probes, not grains. A probe carries reference position, observed velocity and a local influence radius. The rendered sand remains one continuous surface.
- Monitoring observes probe speed, acceleration (velocity change), displacement from reference, and relative horizontal motion across connected neighbors as a local shear signal.
- An impact first updates the independent continuous sand field and its local repose response. It reactivates the anchor axes, allocates up to 50 temporary BPS branch probes around the affected region, connects them to the live network, and applies a spatially weighted impulse to the local probes.
- Motion-triggered refinement can add local groups of up to 8 probes while the affected region remains active. The active BPS budget is 10 anchors plus at most 50 temporary branch probes (60 total), not hundreds of sand-sized DEM bodies.
- After 3.5 seconds of quiet, the current sand surface is committed, temporary branch probes and their links are removed, the 10 anchors are retained and rebased to the new stable configuration, and the coarse collision surface is restored.
- The BPS monitoring probes use the DEM bridge as a motion/impulse integration mechanism. They do not represent physical sand mass. DEM/heightfield material response and BPS network topology remain separate responsibilities.

### Current limitations and validation

This is an architectural rewrite, not a claim that the final granular response is fully calibrated. The impact material response still uses a continuous heightfield excavation/rim redistribution plus a local repose solver. Probe acceleration and relative horizontal velocity are practical activity/shear indicators, not a full continuum stress tensor or a calibrated Mohr-Coulomb model. The first live runtime pass is still required to calibrate thresholds, marker clearance, impact response and visible slumping. The sandbox was not launched during this build/test pass.

Verification for this rewrite: `YourWorldSandbox` and `YourWorldBPSNextSandbox` Release targets built successfully; the 10 targeted regression tests passed, including `YourWorldBPSNextRestingHeapDiagnostic` (70.56 s). The desktop sandbox copy SHA-256 matched the build output: `C44DAD60F7A328277DF7BB76DA72539B4D224B6FFA16931CC3F588B783BFAAF2`.
## BPS surface-probe and frame-time correction � 2026-12-10

- BPS probes are surface markers, not sand grains. Their DEM integration world now has zero gravity; gravity was previously pulling the lightweight probes downward until they appeared embedded in the visible heightfield.
- Probe spawn positions are sampled from the actual render heightfield and offset along the local surface normal, rather than using a fixed world-Y offset. Impact impulses now include a bounded compressive component; the current local DEM surface collider stops probes from being treated as free-falling sand grains. The continuous heightfield remains the sand geometry.
- Probe damping is calibrated to 1.10 s^-1 linear and 2.00 s^-1 angular so impact-driven marker motion settles instead of drifting for a long time. DEM velocity solver iterations are reduced from 40 to 16 because the sparse BPS probes are not a dense grain pile.
- The frame loop no longer reconstructs hundreds of convex terrain colliders every 100 ms. Collision is rebuilt at initialization, impact activation and once after settling; while the local BPS network is active, only the visible surface is rebuilt when probes or the local avalanche actually change it.
- This is a probe-motion and update-scheduling correction, not a full soil constitutive model. Runtime visuals and frame time still require an authorized interactive run; the sandbox was not launched in this pass.

## BPS collective neighborhood response — 2026-12-10

- Removed the distance-restoring spring/band force. A link now expresses neighborhood membership and transfers momentum by weighted velocity consensus between connected probes; it does not pull nodes toward their original spacing.
- Edge exchanges are accumulated as equal-and-opposite impulses and normalized by each node's total incident link weight. This gives connected probes a local averaged response while limiting dependence on graph degree and edge iteration order.
- Surface deformation now uses a per-sample weighted mean of overlapping probe responses rather than summing every node's contribution. A single probe retains its local response; several overlapping probes do not multiply the deformation by their count.
- Impact now sends a bounded compressive impulse in addition to lateral shear. The heightfield impact bowl was widened and made shallower, with displaced material still redistributed to its rim and passed through the local repose solver.
- BPS probes still have zero background gravity and are not sand grains. Their downward movement is driven only by the bounded impact load and constrained by the current local terrain collider.
- Release build of YourWorldSandbox and YourWorldBPSNextSandbox succeeded; all 10 targeted regression tests passed, including YourWorldBPSNextRestingHeapDiagnostic (71.03 s). Runtime visuals have not been verified because the sandbox was not launched.

## BPS heightfield lift and incomplete settling correction — 2026-12-10

- Removed direct heightfield deformation from BPS probe displacement. Probe rebound/jitter is not sand mass and can no longer introduce artificial surface uplift.
- Widened the impact material deposition annulus to reduce a sharp raised rim while retaining conservative height-sum transfer.
- Repose angle is now 25 degrees. Pairwise downslope transfer uses a sub-half correction factor, bounded edge transfer and source availability cap to avoid oscillatory overshoot.
- The solver now reports residual over-angle slopes. Initial and periodic relaxation continue while residual slopes remain, rather than stopping at a fixed 4.5-second timer.
- Release targets built successfully and all 10 targeted regression tests passed in this validation run. Visual runtime still requires a user-authorized Sandbox launch; it was not launched.