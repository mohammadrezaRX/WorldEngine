# Your World Engine — Development Roadmap

## 0.9 — 3D core foundation

- [x] OpenGL 3.3 Core context through SDL3
- [x] Runtime-loaded OpenGL entry points
- [x] GPU mesh buffers and indexed triangle draws
- [x] Depth testing and perspective projection
- [x] Vec3, Mat4, Camera3D and Transform3D
- [x] Mesh3D cube, plane and UV sphere primitives
- [x] World3D and GameObject3D
- [x] Starter directional material shader
- [x] Interactive orbit / zoom / camera movement
- [x] Dedicated 3D math, mesh and world regression test source

## Next — Visual quality and resources

- [ ] GPU texture objects and resource lifetime management
- [ ] Load Albedo, Normal, Roughness, Height and AO maps
- [ ] Mipmaps, anisotropic filtering and correct color-space handling
- [ ] Tangent-space normal mapping
- [ ] Physically based material BRDF and environment lighting
- [ ] Shadow mapping and multiple light sources
- [ ] Model import and asset registry

## Next — 3D world physics

- [ ] Select and integrate a 3D rigid-body backend
- [ ] 3D shape types, broad phase, narrow phase and contact solver
- [ ] RigidBody3D and Collider3D components
- [ ] Physics/world synchronization and regression scenarios

## Next — 3D granular materials

- [ ] Define world-unit and grain-size conventions
- [ ] Build 3D grain geometry and 3D contact neighborhoods
- [ ] Implement 3D DEM contact and friction response
- [ ] Extend the multiscale cluster model to 3D with conservation tests
- [ ] Couple granular bodies to 3D rigid bodies
- [ ] Add camera-distance-dependent grain/cluster rendering LOD
- [ ] Validate pile angle, density, settling, impact, shear and mass conservation

## Legacy systems

The 2D renderer, Box2D adapter and 2D MaterialSimulation remain in the codebase. They are not yet 3D and should only be removed or retired after their 3D replacements are validated.

## Validation gate

Before declaring a milestone complete:
- Build all configured targets.
- Run all CTest suites.
- Run the default sandbox only with explicit user authorization.
- Verify OpenGL context creation, shader compilation, resizing, depth ordering and resource cleanup on the target GPU.
- Capture a real frame and inspect it; process/window existence alone is not visual validation.
- Profile frame time and memory use on the target machine.
