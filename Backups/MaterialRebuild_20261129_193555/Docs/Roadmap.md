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

## Milestone 0.6 - Material Lab 2D (implemented; automated tests passed)
- Independent cellular material simulation
- Sand gravity and granular displacement of water
- Water falling and lateral flow
- Static soil material
- Rising, finite-lifetime fire particles and water quenching
- Local wind strokes and decaying velocity field
- Procedural RGBA texture and nearest-neighbor rendering
- Material brush tools, eraser, pause, single-step and clear
- Automated material simulation tests

## Future - Editor Foundation
- Camera pan and zoom
- Mouse-joint based drag tool
- Scene save/load
- Object hierarchy and persistent object names
- Better selection handles and transform gizmos
- Resource management

## Milestone 0.7 - 2D Foundation
- Sprite and texture resources
- Scene serialization
- More collider shapes and query tools
- Performance profiling and spatial queries

## Milestone 0.8 - DEM Foundation
- Particle-specific simulation
- Contact models
- Normal and tangential forces
- Friction and particle material properties

## Future - 3D Engine
- Vector3 and Matrix
- Mesh and Material
- 3D Camera
- Renderer backend using a modern graphics API
- 3D rigid-body physics and DEM

Audio is intentionally excluded from the initial milestones.
