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
Engine-owned API for lines, circles, axis-aligned rectangles, rotated rectangles, debug text and RGBA pixel buffers. The current SDL3 renderer remains a private backend. Material Lab uploads its complete CPU-generated cell texture once per frame and displays it with nearest-neighbor scaling.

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
`MaterialSimulation2D` is independent of Box2D. It owns a 320×180 cellular grid with Empty, Sand, Water, Soil and Fire cell types plus a local wind vector field. Sand falls and can displace water; water falls and spreads laterally; soil is static; fire rises, ages and is quenched by nearby water. Wind strokes inject a decaying local velocity field that biases material motion. Rendering colors are generated procedurally into an RGBA buffer.

### Units
Game positions and dimensions use pixels. Physics uses metres, kilograms and seconds. The current conversion scale is 100 pixels per metre. Gravity at the engine facade is expressed in pixels per second squared and converted internally. Material simulation is grid-based and uses cell coordinates rather than rigid-body units.

## Sandbox

`Game/Sandbox` is a client of the engine. It starts in Material Lab mode and switches to rigid-body physics with Tab.

Material Lab provides:
- Sand, water, soil, fire and eraser brushes
- A local wind brush that pushes loose materials
- Pause, single-step and clear
- A procedural pixel texture for cell rendering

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
