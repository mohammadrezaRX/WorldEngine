#pragma once

namespace yw::sand {

struct SandMaterial final {
    // A coarse aggregate contains six hidden directional mass nodes; two 8-way DEM refinements resolve it into 64 finest-grain volumes.
    float coarseParticleRadius = 0.105f;
    float coarseParticleMass = 0.22f;

    // Hertz-Mindlin contact parameters (SI-like units in the simulation's meter scale).
    float youngModulus = 180000.0f;
    float poissonRatio = 0.25f;
    float restitutionCoefficient = 0.34f;
    float frictionCoefficient = 0.62f;
    float staticFrictionCoefficient = 0.78f;
    float rollingFrictionCoefficient = 0.035f;
    float tangentialDampingRatio = 0.24f;

    // Aerodynamic surface drag and small numerical dissipation.
    float windDragCoefficient = 1.55f;
    float linearDamping = 0.006f;
    float angularDamping = 0.035f;
};

} // namespace yw::sand
