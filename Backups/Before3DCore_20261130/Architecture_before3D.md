# Your World Engine - Architecture

## Project Goal
A modular C++20 engine for 2D and 3D rendering, world management and physical simulation.

## Public Engine API
Public headers live under Engine/include/YourWorld. Game code uses these interfaces and does not depend on SDL or Box2D types.

## Simulation
MaterialSimulation2D is independent of Box2D and combines four representations:

- **Hierarchical Batch DEM:** A GranularBatch is a coarse physical particle that owns a bounded group of visible member grains. It stores total mass, 2D material volume, density, center of mass, linear momentum, angular momentum/inertia, friction, pressure, shear stress and damage.
- **Sparse internal contact fabric:** Each batch builds a bounded graph of nearby internal contacts. Only these bonds are solved inside a quiet batch; no all-pairs DEM contact search runs among its member grains. Bond forces are equal and opposite, with damping, yield strain, cumulative damage and a break threshold. Batch-local offsets and velocities allow deformation, so a batch is not a rigid clump.
- **Adaptive refinement and fracture:** Strong wind shear, vertical loads, heat, water contact, active external grain contact, high angular speed, boundary contact or sufficient internal bond damage wakes the affected batch into detailed grain-level DEM. The first implementation refines one bounded batch (up to 96 members); it does not yet split a damaged batch into multiple child batches.
- **Visual microstructure:** Member grains retain their identity, local shape and render position while batched. The current Material Lab still uses a fixed 1:1 pixel view; camera-driven near/medium/far rendering LOD remains pending because the editor camera/zoom system is not present.

## Conservation Contract
Batch formation preserves total granular mass and 2D material volume, mass-weighted center of mass, linear momentum and angular momentum. Residual member velocity and spin are stored in batch-local coordinates. Batch wake reconstructs world-space member positions and velocities from the batch transform plus internal local motion. External impulses are distributed by mass-weighted radial falloff. Diagnostic APIs expose total mass, volume and momentum.

## Other Material Solvers
- **PBF/SPH liquid:** Water is represented by fluid particles. SPH kernels estimate local density; iterative Position-Based Fluid density constraints correct predicted positions. XSPH-style smoothing approximates viscosity. Solid/fluid contacts transfer momentum and use density-based buoyancy approximation.
- **Air field:** A low-resolution velocity/temperature field is advected semi-Lagrangianly and pressure-projected. Mouse wind strokes inject momentum; air drag and thermal buoyancy influence particles.
- **Thermal/fire:** Fire is a heat source and collection of visual flame particles, not a solid particle type. Water quenches nearby flames. Combustion and fuel chemistry remain future work.

Painting semantics are explicit: Sand/Soil brushes replace only existing granular solids; Water creates liquid particles without deleting solids; Fire injects heat/flames; Wind applies force; Eraser removes all phases.

## Units
The material viewport uses pixels and seconds. Granular and water parameters are currently tuned in pixel-space rather than being a calibrated SI engineering solver. The air field uses a coarser 16-pixel grid.

## Renderer and Editor
The SDL3 backend remains private to the renderer module. Material Lab rasterizes particles and fields into a full-resolution RGBA buffer and uploads one texture per frame. Camera pan/zoom and camera-dependent grain LOD are future editor work.

## Tests
Material simulation regression coverage includes granular gravity and conservation, batch formation, sparse internal bonds, impact-driven batch wake, mass/volume/momentum diagnostics, soil behavior, PBF water, material painting semantics, fire and wind. Existing Box2D and world/physics integration suites remain separate.

## Development Rules
1. Engine modules remain independent.
2. Platform-specific code belongs in Platform.
3. Rendering does not depend on Game logic.
4. Physics does not depend on SDL rendering.
5. Box2D remains isolated behind the Your World physics facade.
6. Game/Sandbox is a test client of the Engine.