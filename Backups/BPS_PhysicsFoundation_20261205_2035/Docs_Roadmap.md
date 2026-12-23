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

## 1.1 — SandLab / BPS first integrated milestone

- [x] Independent BPSWorld module under Physics/BPS
- [x] Hierarchical particle identity, parent/child links and leaf-only representation
- [x] Eight-way branching with mass, bulk/solid volume, COM, linear/angular momentum and energy tests
- [x] Sibling-family merging with stability checks and energy-safe rejection
- [x] Fixed 120 Hz simulation accumulator
- [x] 3D spatial hash broad phase
- [x] Sphere-envelope narrow phase with linear soft-sphere DEM normal spring/dashpot forces
- [x] Persistent tangential contact history with static/dynamic Coulomb friction
- [x] Rolling-resistance torque and tangential contact torques
- [x] Gravity and pair/environment contact-force accumulation with semi-implicit integration
- [x] Radius-scaled, timestep-capped contact stiffness for refined representatives
- [x] Static-plane environment contact
- [x] Dynamic closing-event refinement and energy-aware family merging
- [x] Production-setting mixed-resolution impact test after local branching
- [x] Granular leaves remain dynamically active so settled material continues to carry its weight
- [x] Finite-volume material removal with ancestor mass/volume accounting
- [x] 30-second gravity-driven settling with a persistent load-bearing contact network
- [x] Dust mass transfer with source recoil and mass return on settling
- [x] SandLab initialized from a denser ~1,000-representative BPS bulk mound
- [x] Initial render-only heightfield extracted from BPS leaf samples (overhangs/caves not supported yet)
- [x] Surface render bounds follow material extents instead of a fixed world square
- [x] The seeded heap starts active and settles under gravity instead of being hand-frozen
- [x] Flank excavation induces local slump while the opposite side stays close to an unexcavated control
- [x] Existing PBR ground, sand surface and dust renderer retained
- [x] Renderer does not draw internal BPS particles
- [x] Dedicated BPS conservation, gravity-load, excavation/slump and material-accounting tests integrated into CTest

## Next — BPS physics fidelity

- [ ] Calibrate DEM contact stiffness/damping, rolling resistance, repose angle, bulk density, impact and settling against reference experiments
- [ ] Replace the current linear soft-sphere normal law with a validated nonlinear contact/constitutive model where appropriate
- [ ] Implement a complete scale-dependent constitutive model for representative particles
- [ ] Use calibrated non-spherical/clumped collision representatives to model angularity and interlocking
- [ ] Implement cohesion, compaction and irreversible bulk deformation
- [ ] Improve multi-scale contact accuracy and neighbor caching
- [ ] Expand merging criteria to include internal stress/shape compatibility and all conserved state
- [ ] Test long-run mass, energy and momentum drift under large mixed-resolution scenes

## Next — environment and SandLab tools

- [ ] Couple BPS to moving Jolt rigid bodies
- [ ] Add collision queries against arbitrary triangle meshes and complex static geometry
- [ ] Add shovel scoop/transfer, tamper compaction and swept tool interaction
- [ ] Add tool-to-particle impulse/volume transfer validation
- [ ] Replace the current heightfield surface with overhang-capable 3D surface reconstruction
- [ ] Add BPS debug overlays for hierarchy level, contacts, stress and stability time (never as default grain rendering)

## Next — dust, wind and rendering quality

- [ ] 3D air velocity field and airflow around the dune
- [ ] Calibrated dust lift-off, suspension, settling and wind transport
- [ ] Validate dust mass/momentum transfer under drag and deposition
- [ ] Volumetric airborne dust rendering with density-dependent blending
- [ ] Image-based lighting and environment maps
- [ ] Shadow maps and more light types
- [ ] AO/height/displacement detail and asset import
- [ ] Frustum/occlusion culling and indirect draws
- [ ] Persistent staging/instance buffers and upload batching
- [ ] SandLab GUI, material controls and scene serialization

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
- Do not claim physical validation until parameters have been calibrated against reference experiments.
