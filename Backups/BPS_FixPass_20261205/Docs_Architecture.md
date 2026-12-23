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
- Material: true density, bulk density, static/dynamic friction, restitution, normal stiffness, damping, cohesion and a small level-dependent friction adjustment.
- ParticleState: active, sleeping or inactive hierarchy manager.
- A particle ID index plus a 3D spatial hash for neighbor candidates.
- Sphere-based narrow-phase contacts, iterative normal impulses, positional correction, angular contact velocity and Coulomb-limited friction impulses.
- Static collision planes for the initial environment integration.
- Adaptive branching and family merging.
- A separate dust mass-transfer collection.
- Diagnostics and direct physics-invariant tests.

### Hierarchy and active representation

The first branching rule creates eight children. A parent with children becomes inactive and is not included in physical contact or mass totals; only its active leaf descendants represent that material. The parent remains as a hierarchy record for later merging.

The child records receive one eighth of the parent mass, represented volume and solid volume. Their placement and orbital velocity offsets are chosen for the current spherical representative model so that an unforced split preserves center of mass, linear momentum, angular momentum and kinetic energy. The parent collision radius and the material-represented volume are separate concepts: the collision sphere is a contact envelope, not a claim that the represented bulk volume is a solid sphere.

Merging is attempted only for a complete sibling family. The current policy checks stability time, velocity, angular activity, deformation, strain and family spread. A merge that would increase kinetic energy is rejected. Any kinetic energy removed by a valid merge is retained as parent internal energy rather than silently discarded.

### Contacts and adaptive resolution

The broad phase uses a 3D spatial hash. The current narrow phase uses spherical contact envelopes. The iterative solver applies collision impulses, angular contact-point velocity and static/dynamic Coulomb friction limits. Environment contact currently supports static planes.

A branch can be requested by sufficiently energetic local impulses or excessive normalized contact overlap. The active-particle budget and maximum hierarchy level limit refinement. Sleeping leaves remain part of the material representation and can be reactivated by impulses or contact response.

This is an initial impulse-based contact solver, not a calibrated Hertz-Mindlin or full deformable-grain solver. Normal stiffness currently contributes to contact-stress/strain estimates and adaptive-resolution decisions; cohesion is stored in the material definition but is not yet a calibrated cohesive-force model. Rolling resistance and persistent tangential contact history are also future work.

### Dust and mass accounting

Dust emission transfers mass and represented volume out of the source particle. Recoil is applied to preserve total linear momentum, and source spin is adjusted for the dust spawn offset to preserve angular momentum at emission. Dust experiences gravity and a drag approximation. When dust reaches the ground plane, its mass is transferred back into a BPS particle.

Dust drag and ground impacts exchange energy with the modeled environment; the first implementation does not claim closed-system energy conservation for those dissipative processes. Branching and merging have dedicated mass, momentum, angular-momentum and kinetic/internal-energy tests.

## SandLab and surface rendering

SandLab owns the user interaction and visualization path, not a second material solver. Its current left-mouse action raycasts the BPS sphere envelope and applies a localized impulse.

The current surface extractor:
- samples the upper envelopes of active BPS leaves;
- builds a 96 × 96 render-only heightfield;
- smooths the sampled surface for presentation;
- uploads triangles through Renderer3D::updateSandSurface.

This mesh is a visualization product only. It never writes back to BPS positions, mass, collision radii, forces or contact geometry. The current heightfield cannot represent caves, overhangs or multiple surface layers; a general 3D surface reconstruction is a later rendering milestone.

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

Release CTest covers the legacy 2D regressions, 3D math, Jolt 3D contacts and BPS invariants. BPS tests check hierarchy representation, branching/merging conservation of mass and both volume measures, local impulse response, adaptive branching, falling/ground contact, dust transfer and surface sample export.

A successful build/test is not a substitute for inspecting a captured real frame or calibrating physical parameters against experiment. The game has not been launched as part of this implementation pass.
