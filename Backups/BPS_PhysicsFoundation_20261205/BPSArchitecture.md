# BPS — Branching Particle Simulation

Project: Your World Engine / SandLab  
Status: first integrated implementation; not yet physically calibrated

## 1. Role in the engine

BPS is the source of truth for granular material. SandLab supplies user input and visual presentation. Renderer3D receives a continuous surface mesh and dust instances; it does not receive or draw the internal BPS particle hierarchy.

The public C++ module is:

- Engine/include/YourWorld/Physics/BPS/BPSWorld.hpp
- Engine/src/Physics/BPS/BPSWorld.cpp

BPSWorld::removeMaterialInSphere removes a finite quantity from a region, updates each affected ancestor's mass and volume accounting, and invalidates contact histories involving removed representatives. It is the initial material-removal primitive for excavation tests; it is not yet a swept shovel or shape-exact scoop.

Namespace: yw::physics::bps

## 2. Particle representation

A Particle represents a material quantity at a resolution level. It is not necessarily a physical sand grain.

The record stores:
- unique ID, parent ID, child IDs and hierarchy level;
- position, linear velocity, acceleration, Euler orientation and angular velocity;
- mass, represented bulk volume, solid volume, bulk density and collision radius;
- material properties;
- contact stress, strain, deformation, stability time and energy state;
- active, sleeping or inactive state.

Only leaf particles are physical representatives of their material. An inactive parent with children is a hierarchy manager and is excluded from active contacts and mass totals.

Mass density and bulk density are separate. The collision radius is also separate from represented bulk volume because the spherical collision envelope is an approximation to the representative's contact geometry.

## 3. Branching

The current branch factor is eight.

For a parent with mass M, represented volume V and solid volume Vs, each child receives M/8, V/8 and Vs/8.

For the current spherical inertia approximation, the eight child centers are placed at the corners of a symmetric arrangement. Their offset and collision radius use parentRadius / sqrt(6). Child velocities include the parent translational velocity plus omega cross offset; child angular velocity inherits the parent angular velocity.

For an unforced split in this spherical model, automated tests verify:
- mass, represented-volume and solid-volume conservation;
- center of mass preservation;
- linear momentum preservation;
- angular momentum preservation;
- kinetic/internal energy preservation.

The parent is made inactive only after all child records have been created and indexed.

## 4. Merging

Only the parent's complete direct-child family is eligible. Stable merging checks:
- a minimum stable duration;
- low linear and angular speed;
- low deformation and strain;
- acceptable spatial spread;
- no missing or inactive child.

Merged position is the children mass-weighted center. Linear velocity follows total linear momentum. Angular velocity follows total angular momentum using the parent sphere inertia. A merge is rejected if the merged kinetic energy would exceed available child kinetic plus internal energy. Any energy difference is stored as parent internal energy.

The current implementation merges one hierarchy level at a time. Multi-level parent families can therefore collapse progressively.

## 5. Interaction and solver

The current contact stage is a coarse-grained soft-sphere DEM with a linear spring-dashpot normal law:

1. fixed-step gravity is accumulated as a force on every physical leaf;
2. a 3D spatial hash builds sphere-envelope contact candidates;
3. overlapping pairs receive a compression force, including static load at zero relative normal speed;
4. normal dashpot damping is derived from the material damping ratio and coefficient of restitution;
5. tangential contact displacement is integrated and retained by a persistent particle-pair contact key;
6. a tangential spring/dashpot force is limited by static and dynamic Coulomb friction;
7. contact forces and tangential/rolling torques are accumulated, then integrated using semi-implicit Euler;
8. static collision planes use the same force-based contact and tangential-history model;
9. adaptive refinement and family merging run after physical integration.

Default fixed timestep is 1/120 s. The frame accumulator limits catch-up work to 12 internal steps. Contact stiffness scales approximately with representative radius cubed and is capped using reduced mass and timestep so the explicit integrator can resolve the contact frequency.

The broad phase indexes all physical leaf representatives. Its cell size is at least the largest active collision diameter so the neighboring-cell search covers possible sphere contacts.

Granular leaves remain dynamically active: their weight must continue to enter the force balance even when their measured speed is small. The Sleeping enum remains for state/API compatibility, but the DEM heap is not frozen by putting its representatives to sleep. Stability is measured diagnostically rather than used to remove gravity from a settled heap.

This is a linear soft-sphere DEM, not a Hertz-Mindlin contact law. Tangential displacement history and a phenomenological rolling-resistance couple are present, but grain angularity, shape interlocking, cohesion, compaction plasticity and experimentally calibrated material response are not yet implemented.

## 6. Adaptive resolution and lifecycle

A leaf can request branching due to:
- high localized impulse per mass;
- excessive normalized overlap during a sufficiently energetic closing contact.

Static compression from the weight of an equilibrated heap is not, by itself, a refinement trigger.

The solver respects maximumLevel and maximumActiveParticles. A contact overlap alone does not trigger refinement; the current branch request also requires a sufficiently energetic closing event, avoiding refinement from static load-bearing compression. Families merge only after the stable-state checks pass.

The initial SandLab heap is seeded as active material at a small initial packing overlap. It contains approximately 1,000 coarse bulk representatives at a 0.21 m collision radius. Representative mass is computed from true density and solid proxy volume, while represented bulk volume is tracked separately through bulk density. The heap must establish its support network under gravity and DEM contact forces; it is not initialized in a hand-authored Sleeping state.

Current defaults:
- branch factor: 8;
- maximum level: 5;
- active particle budget: 16,000;
- fixed timestep: 1/120 s;
- spatial hash cell size floor: 0.55 m, automatically raised to the largest particle diameter;
- base representative normal stiffness: 180,000 N/m, radius-scaled and timestep-capped;
- heap rolling-resistance coefficient: 0.28 (initial, uncalibrated).

These are initial engineering defaults, not experimentally calibrated material constants.

## 7. Dust

Dust is a separate collection but remains part of total BPS material accounting.

Emission:
1. removes a small mass/volume fraction from the source leaf;
2. creates a dust record with the transferred mass and volume;
3. applies source recoil to preserve linear momentum;
4. adjusts source spin for the dust spawn offset to preserve angular momentum.

Dust is updated by gravity and approximate aerodynamic drag. When it reaches the ground plane, its record is converted back into a BPS particle with the same mass and linear momentum. Drag/ground dissipation means total mechanical energy is not expected to remain constant in this subsystem.

## 8. Environment

The initial environment interface supports static collision planes. SandLab currently provides the y=0 ground plane. The BPS subsystem is independent from Renderer3D and Jolt, but coupling to moving Jolt bodies, triangle meshes, and arbitrary colliders is not implemented in this first pass.

## 9. Surface reconstruction

BPS exports SurfaceSample values from active leaves. SandLab rasterizes their upper envelopes into a heightfield whose world-space bounds follow the current sample extents. Resolution varies from 96 × 96 up to 128 × 128 within the renderer's fixed GPU buffer budget. A separable render-only blur reconstructs a smoother bulk surface before triangles are uploaded with Renderer3D::updateSandSurface. Material outside the old fixed [-7,+7] metre square is no longer clipped from the render mesh.

Important constraints:
- these samples are not physical simulation particles sent to the renderer;
- the smoothing does not modify BPS state;
- the current heightfield cannot display overhangs, caves or multiple layers;
- general 3D isosurface/implicit reconstruction is a future task.

The old instanced grain renderer is not called by the BPS SandLab path.

## 10. Tests

Tests/Physics/BPSTests.cpp verifies:
- one-parent/eight-child hierarchy semantics;
- branching and merging conservation of mass, represented/solid volume, linear momentum, angular momentum and kinetic/internal energy;
- localized impulse and local adaptive branching;
- 30 seconds of gravity-driven heap settling with a persistent load-bearing contact network, bounded speed and small ground penetration (base-contact test isolates refinement);
- production-setting mixed-resolution impact/refinement followed by two seconds of finite-state, mass, volume and hierarchy checks;
- finite side-volume excavation with mass/volume removal and hierarchy accounting;
- local slump beside the excavation compared against an identical unexcavated control heap;
- limited induced motion on the opposite side of the control heap;
- falling/ground contact and dust mass/volume/momentum transfer;
- initial mound surface-sample export outside the old fixed renderer square and dense bulk coverage.

Build and test commands from the project root:

    cmake -S . -B Build -DCMAKE_BUILD_TYPE=Release
    cmake --build Build --config Release --parallel 4
    ctest --test-dir Build --output-on-failure -C Release

## 11. Next physics milestones

1. Calibrate the linear normal/tangential contact law, rolling resistance, repose angle and settling response against measured references.
2. Replace sphere-only contact envelopes with non-spherical/clumped representatives so angularity and geometric interlocking emerge from shape.
3. Implement calibrated cohesion, compaction and irreversible bulk deformation.
4. Improve adaptive refinement/merging while preserving force histories and constitutive state.
5. Add moving-rigid-body and triangle-mesh environment coupling.
6. Add full tool workflows: shovel volume transfer, tamper compaction and swept tool interaction.
7. Replace heightfield-only surface reconstruction with an overhang-capable 3D surface method.
8. Profile active-particle budgets and test larger heaps on the target machine.
9. Calibrate and add wind/dust suspension in a later milestone.

Do not mark BPS physically validated based on compilation or unit tests alone. A visual run and experimental calibration are still required.
