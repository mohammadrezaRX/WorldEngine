#pragma once

namespace yw::sand {

struct SandMaterial final {
    // Three adaptive 8-way refinements resolve each coarse aggregate into up to 512 fine-grain volumes.
    float coarseParticleRadius = 0.105f;
    float coarseParticleMass = 0.22f;

    // Hertz-Mindlin contact parameters (SI-like units in the simulation's meter scale).
    float youngModulus = 180000.0f;
    float poissonRatio = 0.25f;
    float restitutionCoefficient = 0.07f;
    float frictionCoefficient = 0.88f;
    float staticFrictionCoefficient = 1.05f;
    float rollingFrictionCoefficient = 0.18f;
    float tangentialDampingRatio = 0.38f;

    // Aerodynamic surface drag and small numerical dissipation.
    float windDragCoefficient = 1.55f;
    float linearDamping = 0.006f;
    float angularDamping = 0.035f;
};

} // namespace yw::sand
