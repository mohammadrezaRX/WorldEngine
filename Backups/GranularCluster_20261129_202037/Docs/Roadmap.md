# Your World Engine - Development Roadmap

## Milestone 0.1 - Bootstrap
- C++20, CMake and MSVC
- SDL3 dependency
- Initial application window and main loop

## Milestone 0.2 - Renderer
- Frame lifecycle
- Lines, rectangles, circles
- 2D grid and rotated rectangle drawing
- Debug text overlay

## Milestone 0.3 - World and Objects
- World2D and GameObject2D
- Object identity, Transform, Collider and RigidBody data
- Runtime object creation and removal

## Milestone 0.4 - Physics Integration
- Box2D 3.2.0 adapter
- Pixel/metre unit conversion
- Circle and box shapes
- Static/dynamic/kinematic definitions
- Gravity, mass, damping, friction and restitution
- Linear and angular velocity
- World-to-physics synchronization
- Regression and integration tests

## Milestone 0.5 - Interactive Sandbox (implemented; initial verification passed)
- Select objects with the mouse
- Drag dynamic objects
- Create circles and boxes
- Delete selected objects or right-click an object
- Inspector overlay for mass, friction and restitution
- Pause and single-step simulation
- Reset and gravity toggle
- Debug AABB display
- Integration tests for runtime property edits and body cleanup

## Milestone 0.6 - Cellular Material Prototype (superseded)
- Initial sand, water, soil, fire and wind experiment
- Procedural texture and material brush controls
- Three automated test suites

## Milestone 0.7 - Hybrid Material Simulation (implemented; prototype tests passed)
- Granular DEM particles for sand and soil
- Per-particle mass, density, radius, friction and cohesion parameters
- PBF/SPH water particles with iterative density constraints and XSPH viscosity
- Initial water/granular collision and momentum coupling
- Low-resolution air velocity field with advection and pressure projection
- Air drag and temperature-driven buoyancy
- Fire as heat/flame effects; no destructive replacement of solid grains
- Explicit Replace rules for granular solids, liquid injection, wind and eraser tools
- Full-resolution procedural rendering for particles, liquid and flames
- Automated regression tests for granular gravity, dynamic soil, fluid particle conservation/rest-density range, Replace rules and wind

## Next - Material Solver Refinement
- Calibrate sand angle of repose and granular contact stiffness
- Improve static/kinetic friction, rolling resistance and soil cohesion
- Validate water hydrostatic pressure, volume stability and free-surface shape
- Improve two-way sand/water momentum transfer and wet-soil behavior
- Tune air pressure projection, obstacle interaction and wind drag
- Add per-particle size distributions and alternate grain presets
- Add thermal diffusion, fuel, oxygen, smoke and chemistry after material physics is stable

## Future - Editor Foundation
- Camera pan and zoom
- Mouse-joint based drag tool
- Scene save/load
- Object hierarchy and persistent object names
- Better selection handles and transform gizmos
- Resource management

## Milestone 0.8 - 2D Foundation
- Sprite and texture resources
- Scene serialization
- More collider shapes and query tools
- Performance profiling and spatial queries

## Milestone 0.9 - Material Solver Validation
- Compare granular pile slopes against target angle-of-repose ranges
- Tune DEM contact stiffness and friction with repeatable test scenes
- Validate SPH hydrostatic pressure and water volume drift
- Improve fluid/solid boundary coupling and buoyancy
- Extend material descriptors for particle-size distributions and grain presets
- Add wet-soil moisture and cohesion controls

## Future - 3D Engine
- Vector3 and Matrix
- Mesh and Material
- 3D Camera
- Renderer backend using a modern graphics API
- 3D rigid-body physics and DEM

Audio is intentionally excluded from the initial milestones.
