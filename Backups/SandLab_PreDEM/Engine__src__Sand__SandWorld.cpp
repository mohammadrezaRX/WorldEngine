#include "YourWorld/Sand/SandWorld.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace yw::sand {
namespace {
constexpr float pi = 3.14159265358979323846f;
constexpr float particleSpacing = 0.195f;
constexpr float gridCellSize = 0.225f;

struct Cell final {
    int x = 0;
    int y = 0;
    int z = 0;
    [[nodiscard]] bool operator==(const Cell& other) const noexcept {
        return x == other.x && y == other.y && z == other.z;
    }
};
struct CellHash final {
    [[nodiscard]] std::size_t operator()(const Cell& c) const noexcept {
        std::uint64_t h = static_cast<std::uint32_t>(c.x + 8192);
        h = (h * 0x9E3779B185EBCA87ULL) ^ static_cast<std::uint32_t>(c.y + 8192);
        h = (h * 0xC2B2AE3D27D4EB4FULL) ^ static_cast<std::uint32_t>(c.z + 8192);
        return static_cast<std::size_t>(h ^ (h >> 32));
    }
};
[[nodiscard]] Cell cellOf(const Vec3& p) noexcept {
    return {static_cast<int>(std::floor(p.x / gridCellSize)),
            static_cast<int>(std::floor(p.y / gridCellSize)),
            static_cast<int>(std::floor(p.z / gridCellSize))};
}
[[nodiscard]] float clampMagnitude(Vec3& value, float maximum) noexcept {
    const float length = value.length();
    if (length > maximum && length > 1.0e-6f) value *= maximum / length;
    return value.length();
}
[[nodiscard]] std::uint32_t hash32(std::uint32_t x) noexcept {
    x ^= x >> 16; x *= 0x7FEB352DU; x ^= x >> 15;
    x *= 0x846CA68BU; x ^= x >> 16; return x;
}
[[nodiscard]] float random01(std::uint32_t seed) noexcept {
    return static_cast<float>(hash32(seed) & 0x00FFFFFFU) / 16777215.0f;
}
[[nodiscard]] Vec3 closestPointOnSegment(
    const Vec3& point, const Vec3& a, const Vec3& b) noexcept {
    const Vec3 ab = b - a;
    const float denominator = ab.lengthSquared();
    if (denominator < 1.0e-8f) return a;
    const float t = std::clamp(dot(point - a, ab) / denominator, 0.0f, 1.0f);
    return a + ab * t;
}
} // namespace

void SandWorld::setMaterial(const SandMaterial& material) noexcept {
    material_.coarseParticleRadius = std::clamp(material.coarseParticleRadius, 0.025f, 0.25f);
    material_.coarseParticleMass = std::clamp(material.coarseParticleMass, 0.001f, 10.0f);
    material_.normalStiffness = std::clamp(material.normalStiffness, 100.0f, 100000.0f);
    material_.normalDamping = std::clamp(material.normalDamping, 0.0f, 500.0f);
    material_.frictionCoefficient = std::clamp(material.frictionCoefficient, 0.0f, 2.0f);
    material_.tangentialDamping = std::clamp(material.tangentialDamping, 0.0f, 500.0f);
    material_.windDragCoefficient = std::clamp(material.windDragCoefficient, 0.0f, 20.0f);
    material_.linearDamping = std::clamp(material.linearDamping, 0.0f, 5.0f);
    material_.angularDamping = std::clamp(material.angularDamping, 0.0f, 5.0f);
}

void SandWorld::createTestMound() {
    particles_.clear();
    nextParticleId_ = 1;
    elapsedTime_ = coarsenTimer_ = 0.0f;
    lastToolPosition_ = {1000.0f, 1000.0f, 1000.0f};
    wind_ = {};
    wind_.enabled = true;
    wind_.speed = 1.25f;
    wind_.direction = Vec3{1.0f, 0.0f, 0.18f}.normalized();

    // A compact conical test dune. Each coarse DEM sphere represents eight fine-grain volumes.
    constexpr int layers = 7;
    constexpr float verticalSpacing = 0.178f;
    particles_.reserve(320);
    for (int layer = 0; layer < layers; ++layer) {
        const float radialLimit = 1.20f - static_cast<float>(layer) * 0.155f;
        const float offset = (layer % 2 == 0) ? 0.0f : particleSpacing * 0.5f;
        for (int iz = -7; iz <= 7; ++iz) {
            for (int ix = -7; ix <= 7; ++ix) {
                const float x = static_cast<float>(ix) * particleSpacing + offset;
                const float z = static_cast<float>(iz) * particleSpacing;
                if (x * x + z * z > radialLimit * radialLimit) continue;
                SandParticle p;
                p.id = nextParticleId_++;
                p.familyId = p.id;
                p.position = {x, material_.coarseParticleRadius + static_cast<float>(layer) * verticalSpacing, z};
                p.radius = material_.coarseParticleRadius;
                p.mass = material_.coarseParticleMass;
                particles_.push_back(p);
            }
        }
    }
}

void SandWorld::setWindSpeed(float speed) noexcept {
    wind_.speed = std::clamp(speed, 0.0f, 8.0f);
}
void SandWorld::rotateWind(float radians) noexcept {
    const float angle = std::atan2(wind_.direction.z, wind_.direction.x) + radians;
    wind_.direction = {std::cos(angle), 0.0f, std::sin(angle)};
}
void SandWorld::step(float deltaTime) {
    if (particles_.empty() || deltaTime <= 0.0f) return;
    const float safeDelta = std::clamp(deltaTime, 0.0f, 1.0f / 30.0f);
    constexpr int substeps = 3;
    const float dt = safeDelta / static_cast<float>(substeps);
    for (int i = 0; i < substeps; ++i) stepSubstep(dt);
    elapsedTime_ += safeDelta;
    coarsenTimer_ += safeDelta;
    if (coarsenTimer_ >= 0.8f) {
        coarsenQuietFamilies();
        coarsenTimer_ = 0.0f;
    }
}
float SandWorld::surfaceExposure(const SandParticle& p, float localTop) const noexcept {
    return std::clamp((p.position.y - (localTop - 0.22f)) / 0.22f, 0.0f, 1.0f);
}

void SandWorld::stepSubstep(float dt) {
    if (dt <= 0.0f || particles_.empty()) return;
    const std::size_t count = particles_.size();
    std::vector<Vec3> forces(count);
    std::vector<Vec3> torques(count);
    for (std::size_t i = 0; i < count; ++i) {
        forces[i].y = -9.81f * particles_[i].mass;
    }
    std::unordered_map<Cell, std::vector<std::size_t>, CellHash> grid;
    std::unordered_map<std::uint64_t, float> localTops;
    grid.reserve(count * 2);
    localTops.reserve(count);
    const auto xzKey = [](int x, int z) -> std::uint64_t {
        return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(x + 8192)) << 32) |
               static_cast<std::uint32_t>(z + 8192);
    };

    for (std::size_t i = 0; i < count; ++i) {
        const Cell cell = cellOf(particles_[i].position);
        grid[cell].push_back(i);
        const auto key = xzKey(cell.x, cell.z);
        auto [it, inserted] = localTops.emplace(key, particles_[i].position.y);
        if (!inserted) it->second = std::max(it->second, particles_[i].position.y);
    }

    const float gust = 1.0f + wind_.gustStrength *
        std::sin(elapsedTime_ * 1.7f + std::sin(elapsedTime_ * 0.43f));
    const Vec3 windVelocity = wind_.enabled
        ? wind_.direction.normalized() * (wind_.speed * gust) : Vec3{};

    for (std::size_t i = 0; i < count; ++i) {
        SandParticle& p = particles_[i];
        const Cell cell = cellOf(p.position);
        const auto topIt = localTops.find(xzKey(cell.x, cell.z));
        const float top = topIt != localTops.end() ? topIt->second : p.position.y;
        const float exposure = surfaceExposure(p, top);
        if (wind_.enabled && exposure > 0.0f) {
            forces[i] += (windVelocity - p.velocity) *
                         (pi * p.radius * p.radius * material_.windDragCoefficient * exposure);
        }

        for (int dz = -1; dz <= 1; ++dz) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    const auto found = grid.find({cell.x + dx, cell.y + dy, cell.z + dz});
                    if (found == grid.end()) continue;
                    for (const std::size_t j : found->second) {
                        if (j <= i) continue;
                        SandParticle& q = particles_[j];
                        const Vec3 delta = q.position - p.position;
                        const float distanceSquared = delta.lengthSquared();
                        const float radiusSum = p.radius + q.radius;
                        if (distanceSquared >= radiusSum * radiusSum) continue;
                        const float distance = std::max(std::sqrt(distanceSquared), 1.0e-5f);
                        const Vec3 normal = delta / distance;
                        const float overlap = radiusSum - distance;
                        const Vec3 relativeVelocity = q.velocity - p.velocity;
                        const float normalSpeed = dot(relativeVelocity, normal);
                        const float normalForce = std::max(
                            0.0f, material_.normalStiffness * overlap - material_.normalDamping * normalSpeed);
                        if (normalForce <= 0.0f) continue;
                        const Vec3 normalPart = normal * normalForce;
                        forces[i] -= normalPart;
                        forces[j] += normalPart;

                        const Vec3 tangentVelocity = relativeVelocity - normal * normalSpeed;
                        const float tangentSpeed = tangentVelocity.length();
                        if (tangentSpeed > 1.0e-5f) {
                            const float frictionForce = std::min(
                                material_.frictionCoefficient * normalForce,
                                material_.tangentialDamping * tangentSpeed);
                            const Vec3 friction = tangentVelocity * (frictionForce / tangentSpeed);
                            forces[i] += friction;
                            forces[j] -= friction;
                            torques[i] += cross(normal * -p.radius, friction);
                            torques[j] += cross(normal * q.radius, -friction);
                        }
                    }
                }
            }
        }
    }

    for (std::size_t i = 0; i < count; ++i) {
        SandParticle& p = particles_[i];
        const float penetration = p.radius - p.position.y;
        if (penetration > 0.0f) {
            const float normalForce = std::max(
                0.0f, material_.normalStiffness * penetration - material_.normalDamping * p.velocity.y);
            forces[i].y += normalForce;
            const Vec3 horizontalVelocity{p.velocity.x, 0.0f, p.velocity.z};
            const float speed = horizontalVelocity.length();
            if (speed > 1.0e-5f) {
                const float frictionForce = std::min(
                    material_.frictionCoefficient * normalForce,
                    p.mass * speed / std::max(dt, 1.0e-5f));
                forces[i] -= horizontalVelocity * (frictionForce / speed);
            }
        }
        p.velocity += forces[i] * (dt / std::max(p.mass, 0.001f));
        p.position += p.velocity * dt;
        const float inertia = std::max(0.4f * p.mass * p.radius * p.radius, 1.0e-5f);
        p.angularVelocity += torques[i] * (dt / inertia);
        p.angularVelocity *= std::exp(-material_.angularDamping * dt);
        p.velocity *= std::exp(-material_.linearDamping * dt);

        if (p.position.x < boundsMin_.x + p.radius) {
            p.position.x = boundsMin_.x + p.radius; p.velocity.x = std::abs(p.velocity.x) * 0.22f;
        }
        if (p.position.x > boundsMax_.x - p.radius) {
            p.position.x = boundsMax_.x - p.radius; p.velocity.x = -std::abs(p.velocity.x) * 0.22f;
        }
        if (p.position.z < boundsMin_.z + p.radius) {
            p.position.z = boundsMin_.z + p.radius; p.velocity.z = std::abs(p.velocity.z) * 0.22f;
        }
        if (p.position.z > boundsMax_.z - p.radius) {
            p.position.z = boundsMax_.z - p.radius; p.velocity.z = -std::abs(p.velocity.z) * 0.22f;
        }
        if (p.position.y < p.radius) {
            p.position.y = p.radius;
            if (p.velocity.y < 0.0f) p.velocity.y *= -0.08f;
        }
        (void)clampMagnitude(p.velocity, 8.0f);
        (void)clampMagnitude(p.angularVelocity, 24.0f);
    }
}

void SandWorld::refineNear(const Vec3& point, float radius) {
    std::vector<SandParticle> refined;
    refined.reserve(particles_.size() + 128);
    for (const SandParticle& p : particles_) {
        if (p.lodLevel != 0 ||
            (p.position - point).lengthSquared() > (radius + p.radius) * (radius + p.radius)) {
            refined.push_back(p);
            continue;
        }
        const float childRadius = p.radius * 0.5f;
        const float offset = childRadius * 0.94f;
        for (int z = -1; z <= 1; z += 2)
            for (int y = -1; y <= 1; y += 2)
                for (int x = -1; x <= 1; x += 2) {
                    SandParticle child;
                    child.id = nextParticleId_++;
                    child.familyId = p.familyId;
                    child.parentId = p.id;
                    child.position = p.position + Vec3{
                        static_cast<float>(x) * offset,
                        static_cast<float>(y) * offset,
                        static_cast<float>(z) * offset};
                    child.velocity = p.velocity;
                    child.angularVelocity = p.angularVelocity;
                    child.radius = childRadius;
                    child.mass = p.mass / 8.0f;
                    child.lodLevel = 1;
                    refined.push_back(child);
                }
    }
    particles_.swap(refined);
    lastToolPosition_ = point;
}

void SandWorld::coarsenQuietFamilies() {
    std::unordered_map<std::uint32_t, std::vector<std::size_t>> families;
    families.reserve(particles_.size());
    for (std::size_t i = 0; i < particles_.size(); ++i)
        if (particles_[i].lodLevel == 1) families[particles_[i].familyId].push_back(i);

    std::vector<bool> merged(particles_.size(), false);
    std::vector<SandParticle> parents;
    parents.reserve(families.size());
    for (const auto& [familyId, indices] : families) {
        if (indices.size() != 8) continue;
        float totalMass = 0.0f;
        Vec3 center{}, momentum{};
        for (const std::size_t index : indices) {
            const SandParticle& p = particles_[index];
            totalMass += p.mass;
            center += p.position * p.mass;
            momentum += p.velocity * p.mass;
        }
        if (totalMass <= 0.0f) continue;
        center = center / totalMass;
        const Vec3 averageVelocity = momentum / totalMass;
        float maximumDistance = 0.0f;
        float maximumSpeedDelta = 0.0f;
        for (const std::size_t index : indices) {
            const SandParticle& p = particles_[index];
            maximumDistance = std::max(maximumDistance, (p.position - center).length());
            maximumSpeedDelta = std::max(
                maximumSpeedDelta, (p.velocity - averageVelocity).length());
        }
        const float parentRadius = particles_[indices.front()].radius * 2.0f;
        const bool nearTool = (center - lastToolPosition_).lengthSquared() < 1.8f * 1.8f;
        if (maximumDistance > parentRadius * 0.88f ||
            maximumSpeedDelta > 0.32f || nearTool) continue;

        SandParticle parent;
        parent.id = familyId;
        parent.familyId = familyId;
        parent.position = center;
        parent.velocity = averageVelocity;
        parent.radius = parentRadius;
        parent.mass = totalMass;
        parents.push_back(parent);
        for (const std::size_t index : indices) merged[index] = true;
    }
    if (parents.empty()) return;
    std::vector<SandParticle> result;
    result.reserve(particles_.size());
    for (std::size_t i = 0; i < particles_.size(); ++i)
        if (!merged[i]) result.push_back(particles_[i]);
    result.insert(result.end(), parents.begin(), parents.end());
    particles_.swap(result);
}

void SandWorld::strike(
    const Vec3& point, const Vec3& impulseDirection,
    float radius, float impulseStrength) {
    const float safeRadius = std::clamp(radius, 0.15f, 2.5f);
    refineNear(point, safeRadius + 0.25f);
    const Vec3 preferred = impulseDirection.normalized();
    for (SandParticle& p : particles_) {
        const Vec3 delta = p.position - point;
        const float distance = delta.length();
        const float reach = safeRadius + p.radius;
        if (distance >= reach) continue;
        const float falloff = 1.0f - distance / reach;
        const Vec3 radial = distance > 1.0e-5f ? delta / distance : Vec3{0.0f, 1.0f, 0.0f};
        const Vec3 direction = (radial * 0.62f + preferred * 0.45f +
                                Vec3{0.0f, 0.30f, 0.0f}).normalized();
        Vec3 deltaVelocity = direction *
            (std::clamp(impulseStrength, 0.0f, 4.0f) * falloff /
             std::max(p.mass, 0.025f));
        (void)clampMagnitude(deltaVelocity, 4.2f);
        p.velocity += deltaVelocity;
    }
    lastToolPosition_ = point;
}

void SandWorld::sweepTool(
    const Vec3& from, const Vec3& to, float radius, float strength) {
    const Vec3 midpoint = (from + to) * 0.5f;
    const float sweepLength = (to - from).length();
    const float safeRadius = std::clamp(radius, 0.12f, 1.8f);
    refineNear(midpoint, safeRadius + sweepLength * 0.5f + 0.2f);
    for (SandParticle& p : particles_) {
        const Vec3 closest = closestPointOnSegment(p.position, from, to);
        const Vec3 delta = p.position - closest;
        const float distance = delta.length();
        const float reach = safeRadius + p.radius;
        if (distance >= reach) continue;
        const float falloff = 1.0f - distance / reach;
        const Vec3 radial = distance > 1.0e-5f
            ? delta / distance : Vec3{0.0f, 0.65f, 0.76f};
        Vec3 impulse = (radial + Vec3{0.0f, 0.25f, 0.0f}).normalized() *
            (std::clamp(strength, 0.0f, 3.0f) * falloff /
             std::max(p.mass, 0.025f));
        (void)clampMagnitude(impulse, 3.6f);
        p.velocity += impulse;
    }
    lastToolPosition_ = to;
}

void SandWorld::buildVisualParticles(std::vector<SandVisualParticle>& output) const {
    output.clear();
    output.reserve(particles_.size() * 14);
    for (const SandParticle& p : particles_) {
        const int instances = p.lodLevel == 0 ? 12 : 4;
        const float visualRadius = p.lodLevel == 0
            ? p.radius * 0.30f : p.radius * 0.44f;
        for (int i = 0; i < instances; ++i) {
            const std::uint32_t seed = p.id * 92837111U +
                static_cast<std::uint32_t>(i) * 689287499U;
            const float u = random01(seed);
            const float v = random01(seed + 0x9E3779B9U);
            const float w = random01(seed + 0x85EBCA6BU);
            const float y = 1.0f - 2.0f * u;
            const float ring = std::sqrt(std::max(0.0f, 1.0f - y * y));
            const float phi = 2.0f * pi * v;
            const float radial = std::cbrt(w) * p.radius * 0.78f;
            const Vec3 offset{std::cos(phi) * ring * radial, y * radial,
                              std::sin(phi) * ring * radial};
            const float variation = 0.88f + 0.20f * random01(seed ^ 0xA511E9B3U);
            output.push_back({
                p.position + offset,
                visualRadius * (0.82f + 0.30f * random01(seed + 0x68BC21EBU)),
                {variation, variation * (0.985f + 0.025f * v),
                 variation * (0.94f + 0.07f * w)}
            });
        }
    }
}

std::size_t SandWorld::refinedParticleCount() const noexcept {
    return static_cast<std::size_t>(std::count_if(
        particles_.begin(), particles_.end(),
        [](const SandParticle& p) { return p.lodLevel != 0; }));
}
float SandWorld::totalMass() const noexcept {
    float mass = 0.0f;
    for (const SandParticle& p : particles_) mass += p.mass;
    return mass;
}
float SandWorld::kineticEnergy() const noexcept {
    float energy = 0.0f;
    for (const SandParticle& p : particles_)
        energy += 0.5f * p.mass * p.velocity.lengthSquared();
    return energy;
}

} // namespace yw::sand
