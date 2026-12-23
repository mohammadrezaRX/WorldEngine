# BPSNext — isolated physics-core development

Status: BPSNext physics systems 1–10 are implemented and covered by automated tests, including a standalone SimulationWorld, CCD and a multi-body physics validation audit. System 11 adds the tested BPS particle hierarchy, and System 12 adds tested conservative binary branching. BPSNext remains separate from the active BPS runtime.

## Separation rule

The current `yw::physics::bps::BPSWorld` remains the frozen comparison baseline. New physics work is developed under `yw::physics::bpsnext` in separate source and include paths. The Engine core, Jolt integration, SandLab input, renderer, Vulkan resources, camera and surface-upload path are outside this rewrite.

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


## System 11 — BPS particle hierarchy

Implemented in:

- Engine/include/YourWorld/Physics/BPSNext/ParticleHierarchy.hpp
- Engine/src/Physics/BPSNext/ParticleHierarchy.cpp
- Tests/Physics/BPSNextParticleHierarchyTests.cpp

BPSParticleHierarchy stores a forest of stable-ID particle trees. A node stores its parent ID, child IDs and physical state: position, orientation, linear velocity, angular momentum, mass and true solid volume. Density and linear momentum are derived from mass/volume and mass/velocity so those values cannot silently disagree with their source quantities.

A root is an independent particle representation. addChildren() registers at least two new child nodes under an existing leaf. The parent remains in the hierarchy as an inactive branch node; descendants that have no children are leaves and are the active-particle candidates. A parent cannot be branched twice, IDs are unique/nonzero, and child registration validates the complete input set before changing the topology.

The hierarchy supports multiple roots, nested branching levels, root/leaf enumeration, parent/depth lookup, node lookup, clearing and structural inspection. Inspection checks the ID index, root membership, parent/child reciprocity, duplicate child references, reachability, and cycles/multiple-parent paths. Traversal is iterative so deeply nested hierarchies do not consume the C++ call stack.

Scope boundary: System 11 is the topology and per-node state container only. It does not choose branching criteria, generate child meshes or positions, transfer mass/momentum from a parent, enforce conservation, merge particles, or synchronize active leaves into SimulationWorld. Those responsibilities remain separate systems. In particular, addChildren() accepts already-constructed child states; the upcoming Branching Engine must produce and validate them with conservation constraints before registering them here.

### Validation

The Release test checks:
- valid roots and a multi-root forest;
- derived density and linear momentum;
- rejection of zero/duplicate IDs, invalid mass/volume and invalid orientation;
- parent-to-child registration and reciprocal links;
- nested branching topology and correct leaf/branch/root counts;
- rejection of missing parents, non-leaf parents, fewer than two children, duplicate/existing IDs and invalid child states;
- atomic behaviour for rejected child registration;
- depth queries and clean reset.

System 11 adds only the BPSNext hierarchy data structure, its unit test, CMake registration and this architecture note. It does not modify the legacy BPS baseline, SimulationWorld behaviour, renderer, Vulkan, camera, Jolt or the interactive Sandbox.


## System 12 — conservative convex particle branching

Implemented in:

- Engine/include/YourWorld/Physics/BPSNext/BranchingEngine.hpp
- Engine/src/Physics/BPSNext/BranchingEngine.cpp
- Tests/Physics/BPSNextBranchingEngineTests.cpp

BPSBranchingEngine performs an explicit binary split of an existing leaf in BPSParticleHierarchy. The caller supplies two stable child IDs, a split-plane normal in the parent's local geometry frame, and a normalized offset fraction across the parent's projected extent. Repeated binary splits can create deeper and wider trees; one call creates exactly two children.

The parent mesh is uniformly scaled from its true represented solid volume, then every source triangle is clipped against both half-spaces. The two clipped boundaries receive a shared planar section. The section is triangulated from an interior center to preserve every perimeter edge, including collinear points introduced by triangulation diagonals; this prevents T-junctions and keeps each child mesh closed. Each result is passed through ParticleGeometry::buildConvex, which revalidates closure, consistent winding and convexity, and recenters it at its own volume centroid.

Child state is initialized as a partition of the parent's rigid velocity field:

- child solid volume is computed from its clipped physical mesh;
- child mass is proportional to its represented volume, retaining the parent's uniform density;
- child center position is the clipped solid's volume centroid transformed into world space;
- child linear velocity is parent linear velocity plus angular velocity crossed with the child-center offset;
- child spin angular momentum is computed from the child's full geometry-derived inertia tensor at the inherited angular velocity.

Before committing anything to the hierarchy, the engine verifies total child volume, mass, linear momentum, angular momentum about the parent center of mass, and total translational-plus-rotational kinetic energy against the parent. Invalid geometry, degenerate or too-small splits, conservation errors and hierarchy rejection leave the tree unchanged. Successful results register both child states in the hierarchy and return their independently owned ParticleGeometry objects to the caller.

The API currently supports one plane and two convex children per call. More children are created by recursively splitting returned child geometry. Geometry ownership remains with the caller; BPSParticleHierarchy stores topology and physical state, not mesh ownership. A later hierarchy-to-SimulationWorld bridge must retain the returned geometries and create/remove active bodies from the current leaf set.

### Validation

The Release test checks:
- a side-2 cube split into equal half-volume children (8 m3 -> 4 + 4 m3);
- mass proportionality (12 kg -> 6 + 6 kg);
- preservation of linear momentum, angular momentum and kinetic energy with a rotated parent and nonzero angular velocity;
- oblique plane clipping into two valid non-box convex meshes;
- nested branching of a previously generated child;
- a non-box regular icosahedral grain split at an oblique plane;
- support for globally reversed but consistent source mesh winding;
- rejection of unknown/already-branched parents, duplicate IDs, zero normals, invalid fractions and child volume below the configured minimum;
- transactional rejection without changing the hierarchy.

System 12 adds the standalone binary branching engine, its dedicated tests, CMake test registration and this architecture note. It does not choose when adaptive branching should occur, perform merging, synchronize leaves into SimulationWorld, modify the legacy BPS baseline, or change the Sandbox/renderer/Vulkan/Jolt paths.
