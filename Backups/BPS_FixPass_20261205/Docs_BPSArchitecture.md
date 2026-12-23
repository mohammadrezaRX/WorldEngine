# BPS — Branching Particle Simulation

Project: Your World Engine / SandLab  
Status: first integrated implementation; not yet physically calibrated

## 1. Role in the engine

BPS is the source of truth for granular material. SandLab supplies user input and visual presentation. Renderer3D receives a continuous surface mesh and dust instances; it does not receive or draw the internal BPS particle hierarchy.

The public C++ module is:

- Engine/include/YourWorld/Physics/BPS/BPSWorld.hpp
- Engine/src/Physics/BPS/BPSWorld.cpp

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

The first solver stage consists of:

1. fixed-step gravity and integration;
2. a 3D spatial hash broad phase;
3. sphere-envelope narrow-phase contacts;
4. penetration correction;
5. iterative normal impulse solve;
6. angular contact-point velocity and impulse torque;
7. static/dynamic Coulomb friction limits;
8. static-plane environment contacts;
9. state, sleep and adaptive-resolution evaluation.

Default fixed timestep is 1/120 s. The frame accumulator limits catch-up work to 12 internal steps.

The broad phase currently indexes active leaves. Its cell size is at least the largest active collision diameter so that the neighboring-cell search covers all possible sphere contacts.

The normal contact solver is impulse-based. normalStiffness is presently used to estimate contact stress/strain and drive refinement; it is not yet a calibrated compliant Hertz force. Material cohesion is present in the data model but no calibrated cohesive attraction is active. Persistent Mindlin tangential history and rolling resistance are not yet implemented.

## 6. Adaptive resolution and lifecycle

A leaf can request branching due to:
- high localized impulse per mass;
- excessive normalized contact overlap.

The solver respects maximumLevel and maximumActiveParticles. Sleeping leaves are retained in the hierarchy and can be reactivated. Families merge only after the stable-state checks pass, reducing resolution oscillation.

Current defaults:
- branch factor: 8;
- maximum level: 5;
- active particle budget: 16,000;
- fixed timestep: 1/120 s;
- solver iterations: 6.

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

BPS exports SurfaceSample values from active leaves. SandLab rasterizes the upper sphere envelopes into a 96 × 96 heightfield, applies render-only smoothing, builds triangles and uploads them with Renderer3D::updateSandSurface.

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
- localized impulse, local adaptive branching and a far-field no-global-collapse check;
- gravity and ground contact;
- dust mass/volume transfer and linear/angular recoil momentum;
- initial mound surface-sample export.

Build and test commands from the project root:

    cmake -S . -B Build -DCMAKE_BUILD_TYPE=Release
    cmake --build Build --config Release --parallel 4
    ctest --test-dir Build --output-on-failure -C Release

## 11. Next physics milestones

1. Calibrate contact response and repose/settling behavior against measured references.
2. Replace the sphere-only contact shape with robust non-spherical or clumped representatives.
3. Add persistent tangential contact history and rolling resistance.
4. Implement a true scale-dependent constitutive/material model, including cohesion and bulk compaction.
5. Add moving-rigid-body and triangle-mesh environment coupling.
6. Add full tool workflows: shovel volume transfer, tamper compaction and swept tool interaction.
7. Replace heightfield-only surface reconstruction with an overhang-capable 3D surface method.
8. Profile active-particle budgets and test larger heaps on the target machine.
9. Calibrate and add wind/dust suspension in a later milestone.

Do not mark BPS physically validated based on compilation or unit tests alone. A visual run and experimental calibration are still required.
