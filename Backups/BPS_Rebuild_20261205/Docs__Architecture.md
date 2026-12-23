# Your World Engine — Runtime Architecture

## Runtime path

The default application starts an SDL3 window with Vulkan surface support. SDL GPU creates a GPU device using the explicit `vulkan` backend. SPIR-V shaders are compiled by Vulkan SDK `glslc`.

Frame flow:

1. SDL3 polls platform events.
2. Engine advances the custom SandWorld DEM simulation unless paused.
3. SandWorld emits visual grain transforms from physical particles.
4. Renderer3D uploads the per-frame instance data.
5. SDL GPU acquires a Vulkan swapchain texture and begins a color/depth render pass.
6. SandRenderer draws the textured ground and all visual grains with instancing.
7. Tool meshes are drawn through the standard 3D material pipeline.
8. SDL GPU submits and presents the frame.

SDL GPU is the portability/dispatch abstraction. The engine requests and verifies the Vulkan driver; it does not yet expose raw VkDevice/VkQueue handles or a custom Vulkan memory allocator.

## Scene and 3D math

- Vec3 provides vector operations, dot and cross products.
- Mat4 stores column-major transforms and builds view and perspective matrices.
- Perspective uses a 0..1 depth range. The SDL_GPU backend owns API-specific coordinate conversion; projection does not add a manual Vulkan Y flip.
- Transform3D composes translation, Euler rotation and scale.
- Camera3D contains eye, target, up, vertical FOV, aspect and clip planes.
- Mesh3D generators provide cube, plane and UV sphere meshes.
- World3D owns ordinary GameObject3D instances, mesh handles, transforms, materials and physics components.

## Renderer3D and SandRenderer

Renderer3D owns the SDL_GPUDevice, swapchain render path, default mesh pipeline, depth target and all GPU resource lifetimes.

The standard pipeline uses SPIR-V shaders, flattened indexed geometry, per-object uniforms, depth testing and direct GGX/Smith/Schlick lighting.

SandRenderer adds:
- one shared low-poly grain mesh derived from a UV sphere, with irregular radial variation and faceted normals
- per-instance scale and deterministic rotation so grains are visibly non-spherical
- a per-instance vertex stream (position/rotation seed, scale/texture tiling, tint)
- one GPU instance buffer updated per frame
- a textured ground plane rendered with one instance
- Sand and Ground Albedo, NormalGL and Roughness textures
- mipmaps, linear filtering and anisotropy 8x
- tangent-frame normal mapping and direct PBR lighting

The source textures are from Poly Haven DenseSand and ambientCG Ground061 under CC0 1.0. The source JPG maps are 8K. To fit the RTX 3050 Ti Laptop GPU's 4 GB budget, runtime Albedo/Normal maps are box-filtered to a maximum 4K dimension; Roughness maps are reduced to 2K. The 8K source files remain unchanged.

IBL, shadow maps, AO/height/displacement, tessellation, advanced culling and GPU-driven simulation are not implemented yet.

## SandWorld — custom granular simulation

SandWorld is independent from Jolt. It owns computational particles and a separate list of render-only visual particles.

Each initial coarse DEM sphere represents eight fine-grain volumes. When an interaction tool enters a region, a coarse particle is replaced by eight fine children:
- child radius = half parent radius
- child mass = one eighth parent mass
- family ID is retained for later merging
- mass, mass-weighted center and linear momentum are conserved
- child angular velocity and velocity offsets are chosen to approximately conserve angular momentum

Quiet compact families can be merged back after stability checks. This version has two physical resolution levels plus independent visual particles; far-field continuum/chunk aggregation and camera-distance LOD are future work.

The DEM solver uses:
- a 3D spatial hash with neighboring-cell contact search
- nonlinear Hertz normal contact with restitution-derived damping
- Mindlin-inspired tangential spring history and static/dynamic Coulomb friction
- contact-point velocity including angular motion, with friction torques
- rolling resistance torque
- Hertz-Mindlin-inspired floor contact
- gravity, ground/boundary contacts and bounded integration using eight substeps per outer update

SandMaterial provides tunable Young's modulus, Poisson ratio, restitution, static/dynamic friction, rolling friction, damping and wind drag. Wind is an approximate exposed-surface drag field with time-varying gusts, not CFD. Tools apply localized impulses and swept forces directly to SandWorld; the tool meshes are visual objects rather than Jolt rigid bodies in this prototype.

The DEM is Hertz-Mindlin-inspired, not a fully calibrated or experimentally validated sand solver. Physical DEM particles are still equivalent spheres; the irregular grain shape currently belongs to the render layer. Angle-of-repose, bulk density, settling, impact and energy behavior need calibration against reference experiments.

## Jolt PhysicsWorld3D

Jolt Physics 5.7.0 remains the engine's general rigid-body system. Public APIs expose engine-owned types, not Jolt types. It provides Box/Sphere colliders, static/dynamic/kinematic bodies, broadphase filtering, gravity, friction, restitution and transform/velocity synchronization.

SandWorld currently uses its own ground plane and boundaries. Full two-way coupling between DEM particles and moving Jolt rigid bodies is a future task.

## Legacy 2D

Renderer2D, World2D, Box2D and MaterialSimulation2D remain isolated for compatibility. Their regression tests continue to run.

## Resource ownership

- SDL3 owns the window and event queue.
- SDL GPU owns the selected Vulkan backend and command submission.
- Renderer3D owns standard and sand pipelines, vertex/instance buffers, textures, sampler and depth texture.
- GPU resources are released before releasing the window and destroying the GPU device.
- PhysicsWorld3D owns its Jolt allocator, job system, PhysicsSystem and BodyID map.
- Engine shuts down Jolt and GPU resources before destroying the window.

## Validation

Release CTest contains six suites: three legacy 2D regressions, 3D math, Jolt 3D contacts and SandWorld DEM/LOD/wind invariants. The SandWorld test also checks off-center impulse response and angular-momentum transfer during refinement.

A successful test/build is not a substitute for inspecting a captured real frame or calibrating physical parameters against experiment.
