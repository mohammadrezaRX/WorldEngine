# Your World Engine - Architecture

## Project Goal

A modular C++20 game engine for 2D and 3D rendering, world management and physical simulation.

## Public Engine API

Public headers live under `Engine/include/YourWorld`. Game code uses these interfaces and does not depend on SDL or Box2D types.

### Core
Application lifecycle, fixed-step scheduling and coordination of engine systems.

### Platform
Window creation and input/event translation. SDL3 types remain private to Platform.

Input events currently include keyboard, mouse-button down/up and mouse motion.

### Renderer
Engine-owned API for lines, circles, axis-aligned rectangles, rotated rectangles, debug text and RGBA pixel buffers. The current SDL3 renderer remains a private backend. Material Lab rasterizes particles and fields into a full-resolution RGBA buffer and uploads one texture per frame.

### World
`World2D`, `GameObject2D`, `Transform2D`, `Collider2D` and `RigidBody2D`.

World owns game objects; it does not own SDL or Box2D resources.

### Physics
`PhysicsWorld2D` is the engine-facing facade. It synchronizes object IDs with native bodies, advances the simulation and copies solved state back into GameObjects.

The private `Box2DWorld2D` adapter wraps Box2D 3.2.0. The facade exposes engine-level operations for:
- Transform and velocity editing
- Force application
- Runtime mass and material updates
- Body removal and world reset

### Simulation
`MaterialSimulation2D` is independent of Box2D and currently combines four representations:

- **Adaptive granular DEM + composite clusters:** Every sand/soil grain remains an individually stored and rendered particle with continuous position, velocity, mass, density, radius, static/dynamic friction, rolling resistance and cohesion. Connected low-energy grains can be grouped into bounded (4-32 grain) composite proxies carrying center of mass, total mass, inertia, mean velocity, angular state and averaged friction. The grains retain local transforms and are still rendered one by one. Nearly uniform horizontal air loading can move a proxy; strong shear, vertical flow, fluid contact, active-grain contact or an explicit radial impulse wakes the group and restores per-grain DEM. The solver periodically rebuilds groups only from grains that have remained stable and in contact.
- **PBF/SPH liquid:** Water is represented by fluid particles. SPH kernels estimate local density; iterative Position-Based Fluid density constraints correct predicted particle positions to reduce compression. XSPH-style smoothing approximates viscosity. Solid/fluid contacts transfer momentum and use density-based buoyancy approximation.
- **Air field:** A low-resolution velocity/temperature field is advected semi-Lagrangianly and pressure-projected. Mouse wind strokes inject momentum; air drag and thermal buoyancy influence particles.
- **Thermal/fire:** Fire is a heat source and a collection of visual flame particles, not a solid particle type. Water quenches nearby flames. Solid materials are not replaced by the fire brush. Combustion and fuel chemistry remain future work.

Painting semantics are explicit: Sand/Soil brushes replace only existing granular solids; Water creates liquid particles without deleting solids; Fire injects heat/flames; Wind applies force; Eraser removes all phases. The public `applyImpulseCircle` API distributes a requested impulse across grains by radial weight, wakes any touched composite proxy first, and preserves the total linear impulse. Moving composite proxies also scan nearby grain contacts; when two proxies touch, both groups wake and their grain-level DEM contacts are solved. This provides a common gameplay entry point for impacts and other localized forces. This prevents the former cell-swap behavior where displaced water could appear above falling sand.

### Units
The material viewport uses pixels and seconds. Granular and water particles store their own mass/density parameters; their numerical solver is currently tuned in pixel-space rather than being a fully calibrated SI engineering solver. Box2D continues to use metres, kilograms and seconds with 100 pixels per metre. The air field uses a coarser 16-pixel grid.

## Sandbox

`Game/Sandbox` is a client of the engine. It starts in Material Lab mode and switches to rigid-body physics with Tab.

Material Lab provides:
- Homogeneous sand grains and cohesive soil particles
- SPH water particles with density/pressure/viscosity estimates
- A coupled air velocity and temperature field
- Fire as a heat/flame effect, not a replacement material
- Granular-only Replace semantics, water injection, wind and all-phase erasing
- Pause, single-step and clear
- Procedural full-resolution particle textures

Rigid-body mode provides:
- Mouse selection and drag editing
- Circle and box spawning and deletion
- Inspector values for mass, friction and restitution
- Pause, single-step, reset and gravity toggle
- Optional AABB debug visualization

During editor drag, a selected dynamic body temporarily switches to Kinematic so gravity cannot pull it away from the pointer. On release it returns to Dynamic and resumes normal simulation. This is direct editor manipulation rather than a force-based mouse joint.

## Tests

- Direct Box2D regression test
- World-to-Physics integration test
- Runtime edits to transform, velocity and material values
- Body cleanup after object deletion

## External Dependencies

- SDL3 3.4.20: window, events, current 2D rendering backend
- Box2D 3.2.0: private 2D rigid-body solver

Both are pinned in CMake FetchContent under the build directory.

## Development Rules

1. Engine modules remain independent.
2. Platform-specific code belongs in Platform.
3. Rendering does not depend on Game logic.
4. Physics does not depend on SDL rendering.
5. Box2D remains isolated behind the Your World physics facade.
6. Game/Sandbox is a test client of the Engine.
7. New modules must be tested before integration.
