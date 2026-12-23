# Your World Engine - Development Roadmap

## Implemented foundation
- C++20, CMake, MSVC and SDL3
- Engine-owned renderer, World2D, GameObject2D and Box2D 3.2.0 adapter
- Interactive rigid-body sandbox and editor-facing property controls

## Material simulation foundation
- Sand, soil, water, fire and wind
- PBF water and low-resolution air velocity/temperature field
- Granular mass, density, friction, cohesion and thermal coupling
- Material painting, erasing and momentum injection

## Hierarchical Batch DEM - first integrated implementation
- Stable connected sand/soil grains become bounded GranularBatch representatives
- Batch state contains mass, material volume, density, center of mass, momentum and inertia
- Batch formation preserves center of mass, linear momentum and angular momentum
- Each batch owns a sparse internal contact/bond graph rather than all-pairs DEM
- Internal bonds support elastic deformation, damping, yielding, damage and fracture
- Differential air loading produces internal shear instead of rigid-body-only motion
- Wind, heat, water, impacts, active contacts and boundary events trigger local batch wake
- Wake reconstructs world-space member velocities including local deformation
- New diagnostics expose batch count, member count, bond count, active DEM count, total mass, volume and momentum
- Regression source covers batch ownership and conservation invariants

## Remaining validation and refinement
- Build Release and run all test suites when explicitly authorized
- Calibrate sparse bond stiffness, damping, yield and break thresholds against repeatable sand-pile scenes
- Split a fractured batch into multiple child batches instead of waking the whole bounded batch
- Replace the current particle-array member storage with a compact paged batch-owned grain store if profiling justifies it
- Add camera pan/zoom and camera-dependent near/medium/far material rendering LOD
- Validate physical grain-size distribution, angle of repose, density and water saturation
- Improve two-way water/granular momentum transfer and wet-soil constitutive behavior

## Future engine work
- Scene save/load and resource management
- 2D camera and editor foundation
- 3D vector/matrix, camera, mesh/material and renderer backend
- 3D granular material simulation

Audio remains outside the initial milestones.