# Your World Engine — Roadmap

## 1.0 — Vulkan 3D and rigid-body foundation

- [x] SDL3 Vulkan-capable window and event layer
- [x] SDL GPU device explicitly requests and verifies Vulkan driver
- [x] SPIR-V shader compilation through Vulkan SDK glslc
- [x] Vulkan swapchain presentation, render pass and depth texture
- [x] GPU mesh buffers and per-object uniforms
- [x] Vec3, Mat4, Camera3D and Transform3D
- [x] Mesh3D cube, plane and UV sphere primitives
- [x] World3D and GameObject3D
- [x] GGX/Smith/Schlick direct-lighting shader
- [x] Jolt Physics 5.7.0 integration
- [x] 3D box/sphere colliders and dynamic/static/kinematic bodies
- [x] Legacy 2D suites remain separately buildable and testable

## 1.1 — Sand Lab interactive prototype

- [x] Dedicated SandWorld and SandMaterial modules, separate from Jolt
- [x] 3D spatial hash and neighboring-cell contact search
- [x] Hertz normal contact with restitution-derived damping
- [x] Mindlin-inspired tangential contact history and Coulomb friction limits
- [x] Contact-point angular velocity, friction torque and rolling resistance
- [x] Hertz-Mindlin-inspired ground contact
- [x] Eight internal substeps per outer simulation update
- [x] Linear and angular momentum transfer tests for off-center impulses/refinement
- [x] Gravity, ground/boundary contacts and exposed-surface wind drag
- [x] Adaptive 8:1 coarse-to-fine refinement near tool interactions
- [x] Quiet-family coarsening with mass-weighted center, momentum and angular momentum
- [x] Tool hit and swept interaction (shovel / tamper)
- [x] Wind toggle, speed control and direction control
- [x] SandRenderer GPU instancing and instance buffer updates
- [x] Irregular faceted render grains with per-instance shape and rotation variation
- [x] 8K source PBR maps with box-filtered 4K Albedo/Normal and 2K Roughness runtime maps
- [x] Mipmaps, anisotropic filtering and direct PBR normal mapping
- [x] 34x34 textured ground and small conical sand mound
- [x] SandWorld mass, refinement, momentum, stability and wind tests

## Next — granular-model fidelity and performance

- [ ] Calibrate angle of repose, bulk density, settling and impact against reference experiments
- [ ] Use non-spherical collision geometry or calibrated clumped-particle shapes in the physical DEM (render grains are already irregular)
- [ ] Implement a more complete rolling/sliding contact model and verify energy behavior
- [ ] Two-way coupling between SandWorld and moving Jolt rigid bodies
- [ ] Far-field chunk aggregation / continuum approximation
- [ ] Three-level physical LOD including camera-distance refinement
- [ ] Sleeping/wake-up and persistent neighbor lists
- [ ] GPU timestamps, CPU profiling, VRAM and frame-time benchmark on RTX 3050 Ti

## Next — airborne dust and renderer quality

- [ ] 3D air velocity field and airflow around the dune
- [ ] Particle lift-off, suspension, settling and wind transport
- [ ] Volumetric airborne dust rendering with density-dependent blending
- [ ] Image-based lighting and environment maps
- [ ] Shadow maps and more light types
- [ ] AO/height/displacement detail and asset import
- [ ] Frustum/occlusion culling and indirect draws
- [ ] Persistent staging/instance buffers and upload batching
- [ ] Sand Lab GUI, direct DEM parameter controls and scene serialization

## Full 3D material simulation

- [ ] 3D fluid solver and solid/fluid coupling
- [ ] 3D air velocity/temperature field
- [ ] Thermal transport and material chemistry
- [ ] Volumetric smoke and dust rendering

## Validation gate

Before declaring a rendering/physics milestone complete:
- Build all configured targets.
- Run all CTest suites.
- Run the default sandbox only with explicit user authorization.
- Confirm SDL GPU reports Vulkan on the actual machine.
- Inspect a captured real frame; successful compilation alone is not visual validation.
- Profile frame time, VRAM and system memory on the target laptop GPU.
