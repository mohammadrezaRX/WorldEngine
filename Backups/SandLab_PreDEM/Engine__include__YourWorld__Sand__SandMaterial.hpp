#pragma once

namespace yw::sand {

struct SandMaterial final {
    // One coarse DEM unit represents the volume of eight fine spherical grains.
    float coarseParticleRadius = 0.105f;
    float coarseParticleMass = 0.22f;

    // Linear spring-damper contact approximation and Coulomb-like tangential friction.
    float normalStiffness = 1450.0f;
    float normalDamping = 18.0f;
    float frictionCoefficient = 0.72f;
    float tangentialDamping = 26.0f;

    // Aerodynamic surface drag and numerical dissipation.
    float windDragCoefficient = 1.55f;
    float linearDamping = 0.018f;
    float angularDamping = 0.45f;
};

} // namespace yw::sand
