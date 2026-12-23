# Your World Engine — Runtime Architecture

## Runtime path

The default application starts an SDL3 window with Vulkan surface support. SDL GPU creates a GPU device using the explicit Vulkan backend. SPIR-V shaders are compiled by Vulkan SDK glslc.

Frame flow:

1. SDL3 polls platform events.
2. Engine advances the independent BPS fixed-step simulation.
3. BPS exposes active-leaf surface samples and airborne dust state.
4. SandLab reconstructs a continuous render mesh from the BPS surface samples.
5. Renderer3D uploads the surface mesh and dust instances.
6. SDL GPU acquires a Vulkan swapchain texture and begins a color/depth render pass.
7. SandRenderer draws the PBR ground, continuous sand surface and dust billboards.
8. Ordinary world objects and the camera HUD are drawn through the standard 3D pipeline.
9. SDL GPU submits and presents the frame.

BPS has no dependency on Renderer3D. The renderer never draws BPS physics particles directly.

SDL GPU is the portability/dispatch abstraction. The engine requests and verifies the Vulkan driver; it does not yet expose raw VkDevice/VkQueue handles or a custom Vulkan memory allocator.

## Scene and 3D math

- Vec3 provides vector operations, dot and cross products.
- Mat4 stores column-major transforms and builds view and perspective matrices.
- Perspective uses a 0..1 depth range. The SDL_GPU backend owns API-specific coordinate conversion; projection does not add a manual Vulkan Y flip.
- Transform3D composes translation, Euler rotation and scale.
- Camera3D contains eye, target, up, vertical FOV, aspect and clip planes.
- Mesh3D generators provide cube, plane and UV sphere meshes.
- World3D owns ordinary GameObject3D instances, mesh handles, transforms, materials and physics components.

## BPS — Branching Particle Simulation

BPS is an independent granular-material physics subsystem under YourWorld/Physics/BPS. It is not a second renderer and does not use a fixed-resolution voxel/volume grid as its source of physical truth.

Its first implementation contains:

- BPSWorld: fixed-step simulation owner, hierarchy, environment and diagnostics.
- Particle: one representative of a defined quantity of material, with ID, parent/children, level, kinematics, mass, represented/solid volume, bulk density, contact radius, material and internal state.
- Material: true density, bulk density, static/dynamic friction, restitution-derived damping, normal stiffness, rolling resistance, cohesion (not yet active) and a small level-dependent friction adjustment.
- ParticleState: active physical leaf or inactive hierarchy manager; the current DEM keeps granular leaves active so their weight remains in the force network.
- A particle ID index plus a 3D spatial hash for neighbor candidates.
- Sphere-envelope narrow-phase contacts with a linear soft-sphere DEM normal spring/dashpot.
- Persistent tangential spring/dashpot history with static/dynamic Coulomb friction and rolling-resistance torque.
- Explicit force accumulation for gravity, pair contacts and static-plane contacts, integrated with semi-implicit Euler.
- Radius-scaled, timestep-capped contact stiffness for mixed representative sizes.
- Adaptive branching and energy-checked family merging.
- A separate dust mass-transfer collection and finite-volume material removal.
- Diagnostics and direct physics-invariant tests.

### Hierarchy and active representation

The first branching rule creates eight children. A parent with children becomes inactive and is not included in physical contact or mass totals; only its active leaf descendants represent that material. The parent remains as a hierarchy record for later merging.

The child records receive one eighth of the parent mass, represented volume and solid volume. Their placement and orbital velocity offsets are chosen for the current spherical representative model so that an unforced split preserves center of mass, linear momentum, angular momentum and kinetic energy. The parent collision radius and the material-represented volume are separate concepts: the collision sphere is a contact envelope, not a claim that the represented bulk volume is a solid sphere.

Merging is attempted only for a complete sibling family. The current policy checks stability time, velocity, angular activity, deformation, strain and family spread. A merge that would increase kinetic energy is rejected. Any kinetic energy removed by a valid merge is retained as parent internal energy rather than silently discarded.

### Contacts and adaptive resolution

The broad phase uses a 3D spatial hash. The narrow phase uses spherical contact envelopes. The current contact law is a linear soft-sphere DEM: normal compression and dashpot damping produce forces even at zero relative normal speed, while a persistent contact history drives tangential spring/dashpot friction and a phenomenological rolling-resistance torque. Gravity and contact forces are summed before semi-implicit integration. Environment contact currently supports static planes.

Contact stiffness scales with representative radius and is capped against reduced mass and fixed timestep. A branch request requires a sufficiently energetic closing event as well as overlap; static load-bearing compression alone does not refine the heap. Physical leaves remain dynamically active so their weight is never removed from the contact network.

The solver is not Hertz-Mindlin and is not physically calibrated. Representatives are smooth spheres, so grain angularity and geometric interlocking are absent. Cohesion and irreversible compaction are not yet active.

### Dust and mass accounting

Dust emission transfers mass and represented volume out of the source particle. Recoil is applied to preserve total linear momentum, and source spin is adjusted for the dust spawn offset to preserve angular momentum at emission. Dust experiences gravity and a drag approximation. When dust reaches the ground plane, its mass is transferred back into a BPS particle.

Dust drag and ground impacts exchange energy with the modeled environment; the first implementation does not claim closed-system energy conservation for those dissipative processes. Branching and merging have dedicated mass, momentum, angular-momentum and kinetic/internal-energy tests.

## SandLab and surface rendering

SandLab owns the user interaction and visualization path, not a second material solver. Its current left-mouse action raycasts the BPS sphere envelope and applies a localized impulse.

The current surface extractor:
- samples the upper envelopes of active BPS leaves;
- rasterizes them inside dynamic world-space bounds;
- uses a 96 × 96 to 128 × 128 render-only heightfield within the GPU buffer budget;
- applies a separable blur to hide the coarse representative-sphere envelope;
- uploads triangles through Renderer3D::updateSandSurface.

The render bounds follow the current material samples instead of the former fixed [-7,+7] metre square. An empty sample set clears the prior surface mesh.

This mesh is a visualization product only. It never writes back to BPS positions, mass, collision radii, forces or contact geometry. The current heightfield cannot represent caves, overhangs or multiple surface layers; a general 3D surface reconstruction is a later rendering milestone. The initial test mound uses about 970 non-overlapping bulk representatives at 0.21 m collision radius.

SandRenderer retains the existing PBR ground/sand textures, sky, surface mesh pipeline and dust billboard pipeline. The instanced grain pipeline remains in the renderer for compatibility but is not called by the BPS SandLab path.

## Jolt PhysicsWorld3D

Jolt Physics 5.7.0 remains the engine's general rigid-body system. Public APIs expose engine-owned types, not Jolt types. It provides Box/Sphere colliders, static/dynamic/kinematic bodies, broadphase filtering, gravity, friction, restitution and transform/velocity synchronization.

The initial BPS world currently uses its own static plane representation for granular contacts. Two-way contact coupling between BPS material and moving Jolt rigid bodies or arbitrary triangle meshes is not implemented yet.

## Legacy 2D

Renderer2D, World2D, Box2D and MaterialSimulation2D remain isolated for compatibility. Their regression tests continue to run.

## Resource ownership

- SDL3 owns the window and event queue.
- SDL GPU owns the selected Vulkan backend and command submission.
- Renderer3D owns standard and sand pipelines, vertex/instance buffers, textures, sampler and depth texture.
- GPU resources are released before releasing the window and destroying the GPU device.
- PhysicsWorld3D owns its Jolt allocator, job system, PhysicsSystem and BodyID map.
- BPSWorld owns granular hierarchy, dust, spatial/contact scratch state and its own fixed-step accumulator.
- Engine shuts down Jolt and GPU resources before destroying the window.

## Validation

Release CTest covers the legacy 2D regressions, 3D math, Jolt 3D contacts and BPS invariants. BPS tests check hierarchy conservation, local impulse response, production-setting mixed-resolution refinement stability, 30 seconds of gravity-driven heap settling with a load-bearing contact network, finite flank excavation and mass removal, local slump against an unexcavated control heap, limited far-field change, falling/ground contact, dust transfer and dynamic surface bounds.

The updated SandLab Vulkan executable has been launched and its runtime frame inspected. This is not a substitute for a longer user-driven interaction test or calibrating physical parameters against experiment.
