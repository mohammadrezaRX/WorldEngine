#pragma once

#include "YourWorld/Math/Vec3.hpp"
#include "YourWorld/Sand/SandMaterial.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace yw::sand {

struct SandOrientation final {
    // Unit quaternion rotating the particle's local ellipsoid axes into world space.
    float w = 1.0f;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

// Hidden mass-carrying DEM grains inside one aggregate particle.
// Their local offsets define front/back/left/right/top/bottom branches.
struct SandInternalGrain final {
    Vec3 localPosition{};
    float mass = 0.0f;
    float radius = 0.0f;
};

struct SandParticle final {
    std::array<SandInternalGrain, 6> internalGrains{};
    std::uint32_t id = 0;
    std::uint32_t familyId = 0;
    std::uint32_t parentId = 0;
    Vec3 position{};
    Vec3 velocity{};
    Vec3 angularVelocity{};
    Vec3 shapeScale{1.0f, 1.0f, 1.0f};
    SandOrientation orientation{};
    float radius = 0.1f;
    float mass = 0.1f;
    std::uint8_t lodLevel = 0;
};

struct SandVisualParticle final {
    Vec3 position{};
    float radius = 0.02f;
    Vec3 tint{1.0f, 1.0f, 1.0f};
    Vec3 shapeScale{1.0f, 0.72f, 0.84f};
    float rotationSeed = 0.0f;
};

struct SandWind final {
    bool enabled = true;
    Vec3 direction{1.0f, 0.0f, 0.18f};
    float speed = 1.25f;
    float gustStrength = 0.35f;
};

struct SandToolState final {
    // Tool position is the contact point on the world ground plane (y = 0).
    Vec3 position{0.0f, 0.0f, 0.0f};
    Vec3 previousPosition{0.0f, 0.0f, 0.0f};
    float radius = 0.55f;
    float strength = 3.8f;
    bool active = false;
};

class SandWorld final {
public:
    struct StepDiagnostics final {
        double physicsMilliseconds = 0.0;
        std::uint64_t candidatePairs = 0;
        std::uint64_t contactPairs = 0;
        std::uint32_t substeps = 0;
    };

    [[nodiscard]] const StepDiagnostics& diagnostics() const noexcept { return diagnostics_; }
    void createTestMound();

    void setMaterial(const SandMaterial& material) noexcept;
    [[nodiscard]] const SandMaterial& material() const noexcept { return material_; }
    void step(float deltaTime);
    void strike(const Vec3& point, const Vec3& impulseDirection,
                float radius, float impulseStrength);
    [[nodiscard]] float extractMassAtPoint(
        const Vec3& point, float radius, float requestedMass) noexcept;
    void depositMassAtPoint(const Vec3& point, float mass) noexcept;
    void sweepTool(const Vec3& from, const Vec3& to, float radius,
                   float strength);
    void applyImpulseAtPoint(std::uint32_t particleId, const Vec3& worldPoint,
                             const Vec3& impulse) noexcept;

    void setWindEnabled(bool enabled) noexcept { wind_.enabled = enabled; }
    void toggleWind() noexcept { wind_.enabled = !wind_.enabled; }
    void setWindSpeed(float speed) noexcept;
    void rotateWind(float radians) noexcept;
    [[nodiscard]] const SandWind& wind() const noexcept { return wind_; }

    void buildVisualParticles(std::vector<SandVisualParticle>& output) const;

    [[nodiscard]] const std::vector<SandParticle>& particles() const noexcept {
        return particles_;
    }
    [[nodiscard]] std::size_t particleCount() const noexcept { return particles_.size(); }
    [[nodiscard]] std::size_t refinedParticleCount() const noexcept;
    [[nodiscard]] float totalMass() const noexcept;
    [[nodiscard]] Vec3 angularMomentum() const noexcept;
    [[nodiscard]] float kineticEnergy() const noexcept;
    [[nodiscard]] Vec3 boundsMin() const noexcept { return boundsMin_; }
    [[nodiscard]] Vec3 boundsMax() const noexcept { return boundsMax_; }

private:
    void refineNear(const Vec3& point, float radius);
    void coarsenQuietFamilies();
    void stepSubstep(float dt);
    [[nodiscard]] float surfaceExposure(const SandParticle& particle,
                                        float localTop) const noexcept;
    [[nodiscard]] static std::uint64_t contactKey(std::uint32_t a,
                                                  std::uint32_t b) noexcept;

    std::vector<SandParticle> particles_;
    SandMaterial material_{};
    SandWind wind_{};
    // Tangential spring displacement per persistent particle-particle / particle-floor contact.
    std::unordered_map<std::uint64_t, Vec3> tangentialContactHistory_;
    Vec3 boundsMin_{-14.0f, 0.0f, -14.0f};
    Vec3 boundsMax_{14.0f, 9.0f, 14.0f};
    Vec3 lastToolPosition_{1000.0f, 1000.0f, 1000.0f};
    std::uint32_t nextParticleId_ = 1;
    float elapsedTime_ = 0.0f;
    float coarsenTimer_ = 0.0f;
    StepDiagnostics diagnostics_{};
};

} // namespace yw::sand
