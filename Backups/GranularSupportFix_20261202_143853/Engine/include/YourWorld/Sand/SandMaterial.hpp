#pragma once

namespace yw::sand {

struct SandMaterial final {
    // Three adaptive 8-way refinements resolve each coarse aggregate into up to 512 fine-grain volumes.
    float coarseParticleRadius = 0.105f;
    float coarseParticleMass = 0.22f;

    // Hertz-Mindlin contact parameters (SI-like units in the simulation's meter scale).
    float youngModulus = 180000.0f;
    float poissonRatio = 0.25f;
    float restitutionCoefficient = 0.14f;
    float frictionCoefficient = 0.65f;
    float staticFrictionCoefficient = 0.82f;
    float rollingFrictionCoefficient = 0.10f;
    float tangentialDampingRatio = 0.30f;

    // Aerodynamic surface drag and small numerical dissipation.
    float windDragCoefficient = 1.55f;
    float linearDamping = 0.006f;
    float angularDamping = 0.035f;
};

} // namespace yw::sand
