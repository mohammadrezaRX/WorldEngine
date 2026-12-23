#include "YourWorld/Sand/SandWorld.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace yw::sand {
namespace {
constexpr float pi = 3.14159265358979323846f;
constexpr float particleSpacing = 0.205f;
// Every particle's maximum support radius is <= 0.511 m; a 1.05 m cell
// therefore guarantees overlapping pairs are in the same or an adjacent cell.
// This keeps the 3D neighbor search at 27 cells instead of 125 for coarse grains.
constexpr float gridCellSize = 1.05f;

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

[[nodiscard]] SandOrientation multiply(
    const SandOrientation& a, const SandOrientation& b) noexcept {
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
    };
}
[[nodiscard]] SandOrientation conjugate(const SandOrientation& q) noexcept {
    return {q.w, -q.x, -q.y, -q.z};
}
[[nodiscard]] SandOrientation normalized(SandOrientation q) noexcept {
    const float magnitudeSquared = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (magnitudeSquared < 1.0e-12f) return {};
    const float inverseMagnitude = 1.0f / std::sqrt(magnitudeSquared);
    q.w *= inverseMagnitude;
    q.x *= inverseMagnitude;
    q.y *= inverseMagnitude;
    q.z *= inverseMagnitude;
    return q;
}
[[nodiscard]] Vec3 rotate(
    const SandOrientation& orientation, const Vec3& value) noexcept {
    const SandOrientation q = orientation;
    const SandOrientation v{0.0f, value.x, value.y, value.z};
    const SandOrientation result = multiply(multiply(q, v), conjugate(q));
    return {result.x, result.y, result.z};
}
[[nodiscard]] SandOrientation randomOrientation(std::uint32_t seed) noexcept {
    Vec3 axis{
        random01(seed) * 2.0f - 1.0f,
        random01(seed + 0x9E3779B9U) * 2.0f - 1.0f,
        random01(seed + 0x85EBCA6BU) * 2.0f - 1.0f
    };
    if (axis.lengthSquared() < 1.0e-6f) axis = {0.0f, 1.0f, 0.0f};
    axis = axis.normalized();
    const float halfAngle = (random01(seed ^ 0xA511E9B3U) * 2.0f - 1.0f) * pi;
    const float sine = std::sin(halfAngle);
    return normalized({std::cos(halfAngle), axis.x * sine, axis.y * sine, axis.z * sine});
}
[[nodiscard]] Vec3 normalizedShapeScale(Vec3 scale) noexcept {
    scale.x = std::clamp(scale.x, 0.55f, 1.65f);
    scale.y = std::clamp(scale.y, 0.55f, 1.65f);
    scale.z = std::clamp(scale.z, 0.55f, 1.65f);
    const float volumeScale = std::cbrt(std::max(scale.x * scale.y * scale.z, 1.0e-6f));
    return scale / volumeScale;
}
[[nodiscard]] Vec3 randomShapeScale(std::uint32_t seed) noexcept {
    return normalizedShapeScale({
        0.72f + random01(seed) * 0.56f,
        0.72f + random01(seed + 0x9E3779B9U) * 0.56f,
        0.72f + random01(seed + 0x85EBCA6BU) * 0.56f
    });
}
[[nodiscard]] Vec3 ellipsoidSupportPoint(
    const SandParticle& particle, const Vec3& worldDirection) noexcept {
    const Vec3 direction = worldDirection.normalized();
    if (direction.lengthSquared() < 1.0e-8f) return {};
    const SandOrientation inverseOrientation = conjugate(particle.orientation);
    const Vec3 localDirection = rotate(inverseOrientation, direction);
    const float a = particle.radius * particle.shapeScale.x;
    const float b = particle.radius * particle.shapeScale.y;
    const float c = particle.radius * particle.shapeScale.z;
    const float denominator = std::sqrt(
        a * a * localDirection.x * localDirection.x +
        b * b * localDirection.y * localDirection.y +
        c * c * localDirection.z * localDirection.z);
    if (denominator < 1.0e-8f) return direction * particle.radius;
    const Vec3 localPoint{
        a * a * localDirection.x / denominator,
        b * b * localDirection.y / denominator,
        c * c * localDirection.z / denominator
    };
    return rotate(particle.orientation, localPoint);
}
[[nodiscard]] float maximumShapeRadius(const SandParticle& particle) noexcept {
    return particle.radius * std::max({
        particle.shapeScale.x, particle.shapeScale.y, particle.shapeScale.z});
}
[[nodiscard]] Vec3 applyInertiaTensor(
    const SandParticle& particle, const Vec3& worldAngularVelocity) noexcept {
    const Vec3 localVelocity = rotate(conjugate(particle.orientation), worldAngularVelocity);
    const float a = particle.radius * particle.shapeScale.x;
    const float b = particle.radius * particle.shapeScale.y;
    const float c = particle.radius * particle.shapeScale.z;
    const float ix = 0.2f * particle.mass * (b * b + c * c);
    const float iy = 0.2f * particle.mass * (a * a + c * c);
    const float iz = 0.2f * particle.mass * (a * a + b * b);
    return rotate(particle.orientation, {
        ix * localVelocity.x, iy * localVelocity.y, iz * localVelocity.z});
}
[[nodiscard]] Vec3 applyInverseInertiaTensor(
    const SandParticle& particle, const Vec3& worldTorque) noexcept {
    const Vec3 localTorque = rotate(conjugate(particle.orientation), worldTorque);
    const float a = particle.radius * particle.shapeScale.x;
    const float b = particle.radius * particle.shapeScale.y;
    const float c = particle.radius * particle.shapeScale.z;
    const float ix = std::max(0.2f * particle.mass * (b * b + c * c), 1.0e-8f);
    const float iy = std::max(0.2f * particle.mass * (a * a + c * c), 1.0e-8f);
    const float iz = std::max(0.2f * particle.mass * (a * a + b * b), 1.0e-8f);
    return rotate(particle.orientation, {
        localTorque.x / ix, localTorque.y / iy, localTorque.z / iz});
}
void initializeInternalGrains(SandParticle& particle) noexcept {
    // Six hidden DEM mass nodes form front/back/left/right/top/bottom branches.
    constexpr std::array<Vec3, 6> directions{{
        {1.0f, 0.0f, 0.0f}, {-1.0f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f}, {0.0f, -1.0f, 0.0f},
        {0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, -1.0f}
    }};
    const float nodeOffset = particle.radius * 0.34f;
    const float nodeMass = particle.mass / 6.0f;
    const float nodeRadius = particle.radius * 0.18f;
    for (std::size_t i = 0; i < particle.internalGrains.size(); ++i) {
        const Vec3 direction = directions[i];
        particle.internalGrains[i] = {
            {direction.x * nodeOffset * particle.shapeScale.x,
             direction.y * nodeOffset * particle.shapeScale.y,
             direction.z * nodeOffset * particle.shapeScale.z},
            nodeMass, nodeRadius};
    }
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
    material_ = material;
    material_.coarseParticleRadius = std::clamp(material.coarseParticleRadius, 0.025f, 0.25f);
    material_.coarseParticleMass = std::clamp(material.coarseParticleMass, 0.001f, 10.0f);
    material_.youngModulus = std::clamp(material.youngModulus, 1000.0f, 2.0e7f);
    material_.poissonRatio = std::clamp(material.poissonRatio, 0.0f, 0.49f);
    material_.restitutionCoefficient = std::clamp(material.restitutionCoefficient, 0.01f, 0.99f);
    material_.frictionCoefficient = std::clamp(material.frictionCoefficient, 0.0f, 2.0f);
    material_.staticFrictionCoefficient = std::clamp(
        material.staticFrictionCoefficient, material_.frictionCoefficient, 2.5f);
    material_.rollingFrictionCoefficient = std::clamp(
        material.rollingFrictionCoefficient, 0.0f, 0.5f);
    material_.tangentialDampingRatio = std::clamp(material.tangentialDampingRatio, 0.0f, 1.0f);
    material_.windDragCoefficient = std::clamp(material.windDragCoefficient, 0.0f, 20.0f);
    material_.linearDamping = std::clamp(material.linearDamping, 0.0f, 0.5f);
    material_.angularDamping = std::clamp(material.angularDamping, 0.0f, 2.0f);
    tangentialContactHistory_.clear();
}

std::uint64_t SandWorld::contactKey(std::uint32_t a, std::uint32_t b) noexcept {
    const std::uint32_t low = std::min(a, b);
    const std::uint32_t high = std::max(a, b);
    return (static_cast<std::uint64_t>(low) << 32U) | high;
}

void SandWorld::createTestMound() {
    storedGrains_.clear();
    particles_.clear();
    tangentialContactHistory_.clear();
    nextParticleId_ = 1;
    branchActivationCount_ = 0;
    quietTimer_ = 0.0f;
    diagnostics_ = {};
    elapsedTime_ = coarsenTimer_ = 0.0f;
    lastToolPosition_ = {1000.0f, 1000.0f, 1000.0f};
    wind_ = {};
    wind_.enabled = true;
    wind_.speed = 1.25f;
    wind_.direction = Vec3{1.0f, 0.0f, 0.18f}.normalized();

    // Build the dormant BPS bulk store from the same dune profile used by the scene.
    // These records retain geometry and mass but are not active DEM bodies.
    constexpr float duneHeight = 3.2f;
    // A denser hexagonal close-packed layout replaces the old vertical columns.
    // Smaller dormant records improve the visible envelope without adding DEM work.
    constexpr float spacing = 0.60f;
    constexpr float particleRadius = 0.30f;
    constexpr float verticalSpacing = spacing * 0.81649658093f;
    constexpr float duneCenterZ = -2.0f;
    constexpr float minX = -12.0f;
    constexpr float minZ = -14.0f;
    constexpr float extentX = 24.0f;
    constexpr float extentZ = 24.0f;
    const auto duneHeightAt = [&](float worldX, float worldZ) noexcept {
        const float dx = worldX;
        const float dz = worldZ - duneCenterZ;
        const float crossWind = dx * 0.94f - dz * 0.34f;
        const float alongWind = dx * 0.34f + dz * 0.94f;
        const float crossRatio = crossWind / 8.8f;
        const float alongScale = alongWind < 0.0f ? 11.5f : 7.5f;
        const float alongRatio = alongWind / alongScale;
        const float profile = std::max(0.0f,
            1.0f - crossRatio * crossRatio - alongRatio * alongRatio);
        const float organic = 1.0f + 0.035f * std::sin(alongWind * 0.42f) *
            std::sin(crossWind * 0.23f);
        return duneHeight * std::pow(profile, 1.42f) * organic;
    };

    // Preserve material density per aggregate volume as the dormant resolution changes.
    const float baseVolume = material_.coarseParticleRadius *
        material_.coarseParticleRadius * material_.coarseParticleRadius;
    const float newVolume = particleRadius * particleRadius * particleRadius;
    const float aggregateMass = material_.coarseParticleMass * newVolume /
        std::max(baseVolume, 1.0e-8f);
    const float rowStep = spacing * 0.86602540378f;
    const int rowCount = static_cast<int>(std::ceil(extentZ / rowStep)) + 1;
    const int columnCount = static_cast<int>(std::ceil(extentX / spacing)) + 1;
    const int maxLayers = static_cast<int>(
        std::floor((duneHeight - 2.0f * particleRadius) / verticalSpacing)) + 1;
    storedGrains_.reserve(5000);

    for (int iz = 0; iz < rowCount; ++iz) {
        const float z = minZ + static_cast<float>(iz) * rowStep;
        const float rowOffset = (iz & 1) ? spacing * 0.5f : 0.0f;
        for (int ix = 0; ix < columnCount; ++ix) {
            const float x = minX + static_cast<float>(ix) * spacing + rowOffset;
            for (int layer = 0; layer < maxLayers; ++layer) {
                // Alternate A/B triangular planes; adjacent layers nest into the
                // triangular hollows below instead of stacking into unsupported columns.
                const bool offsetPlane = (layer & 1) != 0;
                const float particleX = x + (offsetPlane ? spacing * 0.5f : 0.0f);
                const float particleZ = z + (offsetPlane ? rowStep / 3.0f : 0.0f);
                const float centerY = particleRadius +
                    static_cast<float>(layer) * verticalSpacing;
                const float localTop = duneHeightAt(particleX, particleZ);
                if (centerY + particleRadius > localTop) continue;

                SandParticle p;
                p.id = nextParticleId_++;
                p.familyId = p.id;
                p.position = {particleX, centerY, particleZ};
                p.radius = particleRadius;
                p.mass = aggregateMass;
                // Keep one deterministic ellipsoid in the body for shape/rotation coverage.
                p.shapeScale = p.id == 1U
                    ? Vec3{1.10f, 0.80f, 1.13636f}
                    : Vec3{1.0f, 1.0f, 1.0f};
                p.orientation = {};
                // BPS idle state: compact geometry/mass only; no DEM integration or contacts.
                storedGrains_.push_back({
                    p.id, p.familyId, p.parentId, p.position,
                    p.shapeScale, p.orientation, p.radius, p.mass, p.lodLevel});
            }
        }
    }
}

void SandWorld::activateStoredRegion(const Vec3& point, float radius) {
    if (storedGrains_.empty() || radius <= 0.0f) return;
    constexpr std::size_t maxActiveParticles = 2048U;
    std::vector<StoredSandGrain> remaining;
    remaining.reserve(storedGrains_.size());

    for (const StoredSandGrain& stored : storedGrains_) {
        const float grainRadius = stored.radius * std::max({
            stored.shapeScale.x, stored.shapeScale.y, stored.shapeScale.z});
        const float horizontalDistanceSquared =
            (stored.position.x - point.x) * (stored.position.x - point.x) +
            (stored.position.z - point.z) * (stored.position.z - point.z);
        const float horizontalReach = radius + grainRadius;
        // Wake complete vertical columns, not just a spherical slice, so active
        // grains always have the material beneath them available to support them.
        if (particles_.size() < maxActiveParticles &&
            horizontalDistanceSquared <= horizontalReach * horizontalReach) {
            SandParticle particle;
            particle.id = stored.id;
            particle.familyId = stored.familyId;
            particle.parentId = stored.parentId;
            particle.position = stored.position;
            particle.branchOrigin = stored.position;
            particle.shapeScale = stored.shapeScale;
            particle.orientation = stored.orientation;
            particle.radius = stored.radius;
            particle.mass = stored.mass;
            particle.lodLevel = stored.lodLevel;
            initializeInternalGrains(particle);
            particles_.push_back(particle);
        } else {
            remaining.push_back(stored);
        }
    }

    const std::size_t activated = storedGrains_.size() - remaining.size();
    storedGrains_.swap(remaining);
    if (activated > 0U) {
        branchActivationCount_ += activated;
        quietTimer_ = 0.0f;
        tangentialContactHistory_.clear();
    }
}

void SandWorld::activateBranches() {
    if (particles_.empty() || storedGrains_.empty()) return;
    constexpr std::size_t maxActiveParticles = 2048U;

    std::unordered_map<Cell, std::vector<std::size_t>, CellHash> staticGrid;
    staticGrid.reserve(storedGrains_.size() * 2U);
    for (std::size_t i = 0; i < storedGrains_.size(); ++i)
        staticGrid[cellOf(storedGrains_[i].position)].push_back(i);

    std::vector<std::uint8_t> activate(storedGrains_.size(), 0U);
    std::size_t requested = 0U;
    for (SandParticle& particle : particles_) {
        // Consume each contact-transfer event once. A moving branch is not
        // allowed to wake its entire path on every subsequent frame.
        const bool activationPending = particle.branchActivationPending;
        particle.branchActivationPending = false;
        if (!activationPending) continue;

        const Cell center = cellOf(particle.position);
        // Current coarse grains have <= 0.511 m support radius. One neighboring
        // cell in each direction covers all possible touching dormant grains.
        for (int dz = -1; dz <= 1; ++dz) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    const auto found = staticGrid.find(
                        {center.x + dx, center.y + dy, center.z + dz});
                    if (found == staticGrid.end()) continue;
                    for (const std::size_t index : found->second) {
                        if (activate[index] != 0U) continue;
                        const StoredSandGrain& stored = storedGrains_[index];
                        const float reach = maximumShapeRadius(particle) +
                            stored.radius * std::max({stored.shapeScale.x,
                                stored.shapeScale.y, stored.shapeScale.z}) + 0.03f;
                        if ((stored.position - particle.position).lengthSquared() <=
                            reach * reach) {
                            activate[index] = 1U;
                            ++requested;
                        }
                    }
                }
            }
        }
    }
    if (requested == 0U || particles_.size() >= maxActiveParticles) return;

    std::vector<StoredSandGrain> remaining;
    remaining.reserve(storedGrains_.size() - std::min(requested, storedGrains_.size()));
    std::size_t activated = 0U;
    for (std::size_t i = 0; i < storedGrains_.size(); ++i) {
        const StoredSandGrain& stored = storedGrains_[i];
        if (activate[i] != 0U && particles_.size() < maxActiveParticles) {
            SandParticle particle;
            particle.id = stored.id;
            particle.familyId = stored.familyId;
            particle.parentId = stored.parentId;
            particle.position = stored.position;
            particle.branchOrigin = stored.position;
            // Gravity alone must not create an endless activation wave.
            // A dormant grain becomes a propagation source only after a
            // meaningful collision transfers momentum into it.
            particle.branchPropagationEnabled = false;
            particle.shapeScale = stored.shapeScale;
            particle.orientation = stored.orientation;
            particle.radius = stored.radius;
            particle.mass = stored.mass;
            particle.lodLevel = stored.lodLevel;
            initializeInternalGrains(particle);
            particles_.push_back(particle);
            ++activated;
        } else {
            remaining.push_back(stored);
        }
    }
    if (activated > 0U) {
        storedGrains_.swap(remaining);
        branchActivationCount_ += activated;
        quietTimer_ = 0.0f;
        tangentialContactHistory_.clear();
    }
}

void SandWorld::returnSettledBranchesToStatic() {
    if (particles_.empty()) return;
    storedGrains_.reserve(storedGrains_.size() + particles_.size());
    for (const SandParticle& particle : particles_) {
        storedGrains_.push_back({
            particle.id, particle.familyId, particle.parentId,
            particle.position, particle.shapeScale, particle.orientation,
            particle.radius, particle.mass, particle.lodLevel});
    }
    particles_.clear();
    tangentialContactHistory_.clear();
    quietTimer_ = 0.0f;
    diagnostics_.returnedToStatic = true;
}

void SandWorld::buildSurfaceSamples(std::vector<SandSurfaceSample>& output) const {
    output.clear();
    output.reserve(storedGrains_.size() + particles_.size());
    for (const StoredSandGrain& grain : storedGrains_)
        output.push_back({grain.position, grain.shapeScale, grain.radius});
    for (const SandParticle& particle : particles_)
        output.push_back({particle.position, particle.shapeScale, particle.radius});
}

bool SandWorld::raycastSurface(
    const Vec3& origin, const Vec3& direction, Vec3& hitPoint) const noexcept {
    const Vec3 ray = direction.normalized();
    if (ray.lengthSquared() < 1.0e-8f) return false;
    float nearest = std::numeric_limits<float>::max();
    bool hit = false;
    const auto testGrain = [&](const Vec3& position, const Vec3& scale,
                               float radius) {
        const Vec3 radii{
            std::max(0.025f, radius * scale.x),
            std::max(0.025f, radius * scale.y),
            std::max(0.025f, radius * scale.z)};
        const Vec3 relative = origin - position;
        const Vec3 scaledOrigin{
            relative.x / radii.x, relative.y / radii.y, relative.z / radii.z};
        const Vec3 scaledDirection{
            ray.x / radii.x, ray.y / radii.y, ray.z / radii.z};
        const float aa = dot(scaledDirection, scaledDirection);
        const float bb = 2.0f * dot(scaledOrigin, scaledDirection);
        const float cc = dot(scaledOrigin, scaledOrigin) - 1.0f;
        const float discriminant = bb * bb - 4.0f * aa * cc;
        if (discriminant < 0.0f || aa <= 1.0e-8f) return;
        const float root = std::sqrt(discriminant);
        float distance = (-bb - root) / (2.0f * aa);
        if (distance <= 0.0f) distance = (-bb + root) / (2.0f * aa);
        if (distance > 0.0f && distance < nearest) {
            nearest = distance;
            hitPoint = origin + ray * distance;
            hit = true;
        }
    };
    for (const StoredSandGrain& grain : storedGrains_)
        testGrain(grain.position, grain.shapeScale, grain.radius);
    for (const SandParticle& particle : particles_)
        testGrain(particle.position, particle.shapeScale, particle.radius);
    return hit;
}

void SandWorld::setWindSpeed(float speed) noexcept {
    wind_.speed = std::clamp(speed, 0.0f, 8.0f);
}
void SandWorld::rotateWind(float radians) noexcept {
    const float angle = std::atan2(wind_.direction.z, wind_.direction.x) + radians;
    wind_.direction = {std::cos(angle), 0.0f, std::sin(angle)};
}
void SandWorld::step(float deltaTime) {
    diagnostics_.returnedToStatic = false;
    diagnostics_.branchActivations = 0;
    diagnostics_.candidatePairs = 0;
    diagnostics_.contactPairs = 0;
    diagnostics_.substeps = 0;
    diagnostics_.physicsMilliseconds = 0.0;
    if (particles_.empty() || deltaTime <= 0.0f) {
        diagnostics_.activeParticles = static_cast<std::uint32_t>(particles_.size());
        diagnostics_.storedGrains = static_cast<std::uint32_t>(storedGrains_.size());
        diagnostics_.branchActivations = branchActivationCount_;
        return;
    }

    const auto stepStart = std::chrono::steady_clock::now();
    const float safeDelta = std::clamp(deltaTime, 0.0f, 1.0f / 30.0f);
    activateBranches();

    constexpr int substeps = 8;
    const float dt = safeDelta / static_cast<float>(substeps);
    for (int i = 0; i < substeps; ++i) {
        stepSubstep(dt);
        ++diagnostics_.substeps;
    }

    elapsedTime_ += safeDelta;
    coarsenTimer_ += safeDelta;
    if (coarsenTimer_ >= 1.6f) {
        coarsenQuietFamilies();
        coarsenTimer_ = 0.0f;
    }

    // A branch returns to compact static storage only after the entire active
    // island has remained quiet. Its settled positions and mass are retained.
    bool quiet = true;
    for (const SandParticle& particle : particles_) {
        if (particle.velocity.lengthSquared() > 0.09f * 0.09f ||
            particle.angularVelocity.lengthSquared() > 0.16f * 0.16f) {
            quiet = false;
            break;
        }
    }
    quietTimer_ = quiet ? quietTimer_ + safeDelta : 0.0f;
    if (quietTimer_ >= 1.0f) returnSettledBranchesToStatic();

    diagnostics_.physicsMilliseconds = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - stepStart).count();
    diagnostics_.branchActivations = branchActivationCount_;
    diagnostics_.activeParticles = static_cast<std::uint32_t>(particles_.size());
    diagnostics_.storedGrains = static_cast<std::uint32_t>(storedGrains_.size());
}
float SandWorld::surfaceExposure(const SandParticle& p, float localTop) const noexcept {
    return std::clamp((p.position.y - (localTop - 0.22f)) / 0.22f, 0.0f, 1.0f);
}

void SandWorld::stepSubstep(float dt) {
    if (dt <= 0.0f || particles_.empty()) return;
    const std::size_t count = particles_.size();
    std::vector<Vec3> forces(count);
    std::vector<Vec3> torques(count);
    float maximumRadius = 0.0f;
    for (std::size_t i = 0; i < count; ++i) {
        forces[i].y = -9.81f * particles_[i].mass;
        maximumRadius = std::max(maximumRadius, maximumShapeRadius(particles_[i]));
    }

    std::unordered_map<Cell, std::vector<std::size_t>, CellHash> grid;
    std::unordered_map<Cell, std::vector<std::size_t>, CellHash> staticGrid;
    std::unordered_map<std::uint64_t, float> localTops;
    std::unordered_map<std::uint64_t, Vec3> nextTangentialHistory;
    grid.reserve(count * 2);
    staticGrid.reserve(storedGrains_.size() * 2U);
    localTops.reserve(count);
    nextTangentialHistory.reserve(count * 3U);
    float maximumStoredRadius = 0.0f;
    for (std::size_t i = 0; i < storedGrains_.size(); ++i) {
        staticGrid[cellOf(storedGrains_[i].position)].push_back(i);
        maximumStoredRadius = std::max(maximumStoredRadius,
            storedGrains_[i].radius * std::max({
                storedGrains_[i].shapeScale.x,
                storedGrains_[i].shapeScale.y,
                storedGrains_[i].shapeScale.z}));
    }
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

    const float poisson = material_.poissonRatio;
    const float young = material_.youngModulus;
    const float shear = young / (2.0f * (1.0f + poisson));
    const float restitutionLog = std::log(material_.restitutionCoefficient);
    const float normalDampingRatio = -restitutionLog /
        std::sqrt(pi * pi + restitutionLog * restitutionLog);
    const float tangentialDampingRatio = material_.tangentialDampingRatio;
    const float gust = 1.0f + wind_.gustStrength *
        std::sin(elapsedTime_ * 1.7f + std::sin(elapsedTime_ * 0.43f));
    const Vec3 windVelocity = wind_.enabled
        ? wind_.direction.normalized() * (wind_.speed * gust) : Vec3{};

    for (std::size_t i = 0; i < count; ++i) {
        SandParticle& p = particles_[i];
        const Cell cell = cellOf(p.position);
        const int searchRange = std::max(1, static_cast<int>(std::ceil(
            (maximumShapeRadius(p) + maximumRadius) / gridCellSize)));
        const auto topIt = localTops.find(xzKey(cell.x, cell.z));
        const float top = topIt != localTops.end() ? topIt->second : p.position.y;
        const float exposure = surfaceExposure(p, top);
        if (wind_.enabled && exposure > 0.0f) {
            const Vec3 windDirection = wind_.direction.normalized();
            const float nodeArea = pi * p.radius * p.radius / 6.0f;
            for (const SandInternalGrain& grain : p.internalGrains) {
                if (grain.mass <= 0.0f) continue;
                const Vec3 worldOffset = rotate(p.orientation, grain.localPosition);
                const Vec3 nodeNormal = worldOffset.normalized();
                const float facing = std::max(dot(nodeNormal, windDirection), 0.0f);
                if (facing <= 0.0f) continue;
                const Vec3 nodeVelocity = p.velocity + cross(p.angularVelocity, worldOffset);
                const Vec3 nodeForce = (windVelocity - nodeVelocity) *
                    (nodeArea * facing * material_.windDragCoefficient * exposure);
                forces[i] += nodeForce;
                torques[i] += cross(worldOffset, nodeForce);
            }
        }

        for (int dz = -searchRange; dz <= searchRange; ++dz) {
            for (int dy = -searchRange; dy <= searchRange; ++dy) {
                for (int dx = -searchRange; dx <= searchRange; ++dx) {
                    const auto found = grid.find({cell.x + dx, cell.y + dy, cell.z + dz});
                    if (found == grid.end()) continue;
                    for (const std::size_t j : found->second) {
                        if (j <= i) continue;
                        ++diagnostics_.candidatePairs;
                        SandParticle& q = particles_[j];
                        const Vec3 delta = q.position - p.position;
                        const float distanceSquared = delta.lengthSquared();
                        const float distance = std::max(std::sqrt(distanceSquared), 1.0e-6f);
                        const Vec3 normal = distanceSquared > 1.0e-12f
                            ? delta / distance : Vec3{1.0f, 0.0f, 0.0f};
                        const Vec3 armP = ellipsoidSupportPoint(p, normal);
                        const Vec3 armQ = ellipsoidSupportPoint(q, -normal);
                        const float supportP = std::max(dot(armP, normal), 1.0e-5f);
                        const float supportQ = std::max(dot(armQ, -normal), 1.0e-5f);
                        const float supportSum = supportP + supportQ;
                        if (distance >= supportSum) continue;
                        ++diagnostics_.contactPairs;

                        const float overlap = supportSum - distance;
                        const float effectiveRadius = (supportP * supportQ) / supportSum;
                        const float effectiveMass = (p.mass * q.mass) /
                            std::max(p.mass + q.mass, 1.0e-8f);
                        const float rootContact = std::sqrt(
                            std::max(effectiveRadius * overlap, 1.0e-12f));
                        const float effectiveYoung = young /
                            (2.0f * std::max(1.0f - poisson * poisson, 1.0e-4f));
                        const float effectiveShear = shear /
                            (2.0f * std::max(2.0f - poisson, 1.0e-4f));

                        const Vec3 velocityP = p.velocity + cross(p.angularVelocity, armP);
                        const Vec3 velocityQ = q.velocity + cross(q.angularVelocity, armQ);
                        const Vec3 relativeVelocity = velocityQ - velocityP;
                        const float normalSpeed = dot(relativeVelocity, normal);

                        // Hertz normal law: Fn = 4/3 E* sqrt(R*) delta^(3/2), with
                        // restitution-derived damping from the instantaneous contact stiffness.
                        const float normalElastic = (4.0f / 3.0f) * effectiveYoung *
                            std::sqrt(effectiveRadius) * overlap * std::sqrt(overlap);
                        const float normalStiffness = 2.0f * effectiveYoung * rootContact;
                        const float normalDamping = 2.0f * normalDampingRatio *
                            std::sqrt(std::max(effectiveMass * normalStiffness, 0.0f));
                        const float normalForce = std::max(
                            0.0f, normalElastic - normalDamping * normalSpeed);
                        if (normalForce <= 0.0f) continue;

                        const Vec3 contactTangentVelocity =
                            relativeVelocity - normal * normalSpeed;
                        const bool meaningfulTransfer = normalSpeed < -0.35f ||
                            contactTangentVelocity.lengthSquared() > 0.45f * 0.45f;
                        if ((p.branchPropagationEnabled || q.branchPropagationEnabled) &&
                            meaningfulTransfer) {
                            p.branchPropagationEnabled = true;
                            q.branchPropagationEnabled = true;
                            p.branchActivationPending = true;
                            q.branchActivationPending = true;
                        }

                        forces[i] -= normal * normalForce;
                        forces[j] += normal * normalForce;

                        // Mindlin tangential spring: retain the contact's shear displacement
                        // while the same pair remains touching, then apply Coulomb limits.
                        const std::uint64_t key = contactKey(p.id, q.id);
                        Vec3 tangentialDisplacement{};
                        const auto history = tangentialContactHistory_.find(key);
                        if (history != tangentialContactHistory_.end())
                            tangentialDisplacement = history->second;
                        tangentialDisplacement -= normal * dot(tangentialDisplacement, normal);
                        const Vec3 tangentialVelocity =
                            relativeVelocity - normal * normalSpeed;
                        tangentialDisplacement += tangentialVelocity * dt;

                        const float tangentialStiffness = 8.0f *
                            effectiveShear * rootContact;
                        const float tangentialDamping = 2.0f *
                            tangentialDampingRatio *
                            std::sqrt(std::max(effectiveMass * tangentialStiffness, 0.0f));
                        Vec3 tangentialForceOnP =
                            tangentialDisplacement * tangentialStiffness +
                            tangentialVelocity * tangentialDamping;
                        const float tangentialForceLength = tangentialForceOnP.length();
                        const float staticLimit = material_.staticFrictionCoefficient * normalForce;
                        if (tangentialForceLength > staticLimit && tangentialForceLength > 1.0e-8f) {
                            const float dynamicLimit = material_.frictionCoefficient * normalForce;
                            tangentialForceOnP *= dynamicLimit / tangentialForceLength;
                            if (tangentialStiffness > 1.0e-6f) {
                                tangentialDisplacement =
                                    (tangentialForceOnP -
                                     tangentialVelocity * tangentialDamping) /
                                    tangentialStiffness;
                            }
                        }
                        forces[i] += tangentialForceOnP;
                        forces[j] -= tangentialForceOnP;
                        torques[i] += cross(armP, tangentialForceOnP);
                        torques[j] += cross(armQ, -tangentialForceOnP);
                        nextTangentialHistory.emplace(key, tangentialDisplacement);

                        // Rolling resistance opposes relative angular motion in the contact
                        // tangent plane; equal and opposite torques preserve pair angular momentum.
                        Vec3 relativeAngular = q.angularVelocity - p.angularVelocity;
                        relativeAngular -= normal * dot(relativeAngular, normal);
                        const float rollingSpeed = relativeAngular.length();
                        if (rollingSpeed > 1.0e-6f &&
                            material_.rollingFrictionCoefficient > 0.0f) {
                            const Vec3 rollingTorque = relativeAngular *
                                (material_.rollingFrictionCoefficient * normalForce *
                                 effectiveRadius / rollingSpeed);
                            torques[i] += rollingTorque;
                            torques[j] -= rollingTorque;
                        }
                    }
                }
            }
        }
    }

    // Dormant BPS grains are immovable contact supports for the active island.
    // They never receive integration or contact-pair updates, but they prevent
    // the boundary of an active branch from behaving like an empty cavity.
    for (std::size_t i = 0; i < count; ++i) {
        SandParticle& p = particles_[i];
        const Cell cell = cellOf(p.position);
        const int range = std::max(1, static_cast<int>(std::ceil(
            (maximumShapeRadius(p) + maximumStoredRadius) / gridCellSize)));
        for (int dz = -range; dz <= range; ++dz) {
            for (int dy = -range; dy <= range; ++dy) {
                for (int dx = -range; dx <= range; ++dx) {
                    const auto found = staticGrid.find(
                        {cell.x + dx, cell.y + dy, cell.z + dz});
                    if (found == staticGrid.end()) continue;
                    for (const std::size_t j : found->second) {
                        ++diagnostics_.candidatePairs;
                        const StoredSandGrain& stored = storedGrains_[j];
                        SandParticle fixed;
                        fixed.position = stored.position;
                        fixed.shapeScale = stored.shapeScale;
                        fixed.orientation = stored.orientation;
                        fixed.radius = stored.radius;
                        fixed.mass = stored.mass;

                        const Vec3 delta = fixed.position - p.position;
                        const float distanceSquared = delta.lengthSquared();
                        const float distance = std::max(std::sqrt(distanceSquared), 1.0e-6f);
                        const Vec3 normal = distanceSquared > 1.0e-12f
                            ? delta / distance : Vec3{0.0f, 1.0f, 0.0f};
                        const Vec3 armP = ellipsoidSupportPoint(p, normal);
                        const Vec3 armQ = ellipsoidSupportPoint(fixed, -normal);
                        const float supportP = std::max(dot(armP, normal), 1.0e-5f);
                        const float supportQ = std::max(dot(armQ, -normal), 1.0e-5f);
                        const float supportSum = supportP + supportQ;
                        const float overlap = supportSum - distance;
                        if (overlap <= 0.0f) continue;
                        ++diagnostics_.contactPairs;

                        const float effectiveRadius = (supportP * supportQ) /
                            std::max(supportSum, 1.0e-6f);
                        const float effectiveMass = p.mass;
                        const float rootContact = std::sqrt(
                            std::max(effectiveRadius * overlap, 1.0e-12f));
                        const float effectiveYoung = young /
                            std::max(1.0f - poisson * poisson, 1.0e-4f);
                        const float effectiveShear = shear /
                            std::max(2.0f - poisson, 1.0e-4f);
                        const Vec3 velocityP = p.velocity +
                            cross(p.angularVelocity, armP);
                        const Vec3 relativeVelocity = -velocityP;
                        const float normalSpeed = dot(relativeVelocity, normal);
                        const float normalElastic = (4.0f / 3.0f) * effectiveYoung *
                            std::sqrt(effectiveRadius) * overlap * std::sqrt(overlap);
                        const float normalStiffness = 2.0f * effectiveYoung * rootContact;
                        const float normalDamping = 2.0f * normalDampingRatio *
                            std::sqrt(std::max(effectiveMass * normalStiffness, 0.0f));
                        const float normalForce = std::max(
                            0.0f, normalElastic - normalDamping * normalSpeed);
                        if (normalForce <= 0.0f) continue;

                        // A branch that strikes dormant bulk transfers momentum into
                        // that boundary. Wake the next layer only after a real impact
                        // or substantial sliding impulse, not from gravity alone.
                        const Vec3 contactTangentVelocity =
                            relativeVelocity - normal * normalSpeed;
                        if (normalSpeed < -0.35f ||
                            contactTangentVelocity.lengthSquared() > 0.45f * 0.45f) {
                            p.branchPropagationEnabled = true;
                            p.branchActivationPending = true;
                        }
                        forces[i] -= normal * normalForce;

                        const std::uint64_t key = contactKey(p.id, stored.id);
                        Vec3 tangentialDisplacement{};
                        const auto history = tangentialContactHistory_.find(key);
                        if (history != tangentialContactHistory_.end())
                            tangentialDisplacement = history->second;
                        tangentialDisplacement -= normal *
                            dot(tangentialDisplacement, normal);
                        const Vec3 tangentialVelocity =
                            relativeVelocity - normal * normalSpeed;
                        tangentialDisplacement += tangentialVelocity * dt;
                        const float tangentialStiffness =
                            8.0f * effectiveShear * rootContact;
                        const float tangentialDamping = 2.0f *
                            tangentialDampingRatio *
                            std::sqrt(std::max(
                                effectiveMass * tangentialStiffness, 0.0f));
                        Vec3 tangentialForce =
                            tangentialDisplacement * tangentialStiffness +
                            tangentialVelocity * tangentialDamping;
                        const float tangentialLength = tangentialForce.length();
                        const float staticLimit =
                            material_.staticFrictionCoefficient * normalForce;
                        if (tangentialLength > staticLimit &&
                            tangentialLength > 1.0e-8f) {
                            const float dynamicLimit =
                                material_.frictionCoefficient * normalForce;
                            tangentialForce *= dynamicLimit / tangentialLength;
                            if (tangentialStiffness > 1.0e-6f) {
                                tangentialDisplacement =
                                    (tangentialForce -
                                     tangentialVelocity * tangentialDamping) /
                                    tangentialStiffness;
                            }
                        }
                        forces[i] += tangentialForce;
                        torques[i] += cross(armP, tangentialForce);
                        nextTangentialHistory.emplace(key, tangentialDisplacement);

                        Vec3 rollingAngular = p.angularVelocity -
                            normal * dot(p.angularVelocity, normal);
                        const float rollingSpeed = rollingAngular.length();
                        if (rollingSpeed > 1.0e-6f &&
                            material_.rollingFrictionCoefficient > 0.0f) {
                            torques[i] -= rollingAngular *
                                (material_.rollingFrictionCoefficient * normalForce *
                                 effectiveRadius / rollingSpeed);
                        }
                    }
                }
            }
        }
    }

    // Treat the ground as an immovable Hertz-Mindlin half-space contact.
    const Vec3 floorNormal{0.0f, -1.0f, 0.0f};
    for (std::size_t i = 0; i < count; ++i) {
        SandParticle& p = particles_[i];
        const Vec3 arm = ellipsoidSupportPoint(p, floorNormal);
        const float groundExtent = std::max(dot(arm, -floorNormal), 1.0e-5f);
        const float predictedPenetration = groundExtent -
            (p.position.y + std::min(p.velocity.y, 0.0f) * dt);
        const float effectiveRadius = groundExtent;
        const float effectiveMass = p.mass;
        const float effectiveYoung = young /
            std::max(1.0f - poisson * poisson, 1.0e-4f);

        // At rest, exact geometric touching produces zero Hertz overlap and
        // therefore zero floor friction. Supply the tiny elastic compression
        // required to support the particle's weight while it remains grounded.
        const bool restingContact = p.position.y <= groundExtent + 0.002f &&
            p.velocity.y <= 0.12f;
        float overlap = predictedPenetration;
        if (restingContact) {
            const float supportElasticScale = (4.0f / 3.0f) * effectiveYoung *
                std::sqrt(std::max(effectiveRadius, 1.0e-6f));
            const float supportOverlap = std::pow(
                (effectiveMass * 9.81f) / std::max(supportElasticScale, 1.0e-6f),
                2.0f / 3.0f);
            overlap = std::max(overlap, supportOverlap);
        }
        if (overlap > 0.0f) {
            const float rootContact = std::sqrt(
                std::max(effectiveRadius * overlap, 1.0e-12f));
            const float effectiveShear = shear /
                std::max(2.0f - poisson, 1.0e-4f);
            const float normalElastic = (4.0f / 3.0f) * effectiveYoung *
                std::sqrt(effectiveRadius) * overlap * std::sqrt(overlap);
            const float normalStiffness = 2.0f * effectiveYoung * rootContact;
            const float normalDamping = 2.0f * normalDampingRatio *
                std::sqrt(std::max(effectiveMass * normalStiffness, 0.0f));

            const Vec3 contactVelocity = p.velocity + cross(p.angularVelocity, arm);
            const Vec3 relativeVelocity = -contactVelocity;
            const float normalSpeed = dot(relativeVelocity, floorNormal);
            const float normalForce = std::max(
                0.0f, normalElastic - normalDamping * normalSpeed);
            forces[i] -= floorNormal * normalForce;

            const std::uint64_t key = contactKey(p.id, 0U);
            Vec3 tangentialDisplacement{};
            const auto history = tangentialContactHistory_.find(key);
            if (history != tangentialContactHistory_.end())
                tangentialDisplacement = history->second;
            tangentialDisplacement -= floorNormal *
                dot(tangentialDisplacement, floorNormal);
            const Vec3 tangentialVelocity =
                relativeVelocity - floorNormal * normalSpeed;
            tangentialDisplacement += tangentialVelocity * dt;

            const float tangentialStiffness = 8.0f * effectiveShear * rootContact;
            const float tangentialDamping = 2.0f * tangentialDampingRatio *
                std::sqrt(std::max(effectiveMass * tangentialStiffness, 0.0f));
            Vec3 tangentialForceOnP =
                tangentialDisplacement * tangentialStiffness +
                tangentialVelocity * tangentialDamping;
            const float tangentialForceLength = tangentialForceOnP.length();
            const float staticLimit = material_.staticFrictionCoefficient * normalForce;
            if (tangentialForceLength > staticLimit && tangentialForceLength > 1.0e-8f) {
                const float dynamicLimit = material_.frictionCoefficient * normalForce;
                tangentialForceOnP *= dynamicLimit / tangentialForceLength;
                if (tangentialStiffness > 1.0e-6f) {
                    tangentialDisplacement =
                        (tangentialForceOnP - tangentialVelocity * tangentialDamping) /
                        tangentialStiffness;
                }
            }
            forces[i] += tangentialForceOnP;
            torques[i] += cross(arm, tangentialForceOnP);
            nextTangentialHistory.emplace(key, tangentialDisplacement);

            const Vec3 rollingAngular = p.angularVelocity -
                floorNormal * dot(p.angularVelocity, floorNormal);
            const float rollingSpeed = rollingAngular.length();
            if (rollingSpeed > 1.0e-6f &&
                material_.rollingFrictionCoefficient > 0.0f) {
                torques[i] -= rollingAngular *
                    (material_.rollingFrictionCoefficient * normalForce *
                     effectiveRadius / rollingSpeed);
            }
        }
    }
    tangentialContactHistory_.swap(nextTangentialHistory);

    for (std::size_t i = 0; i < count; ++i) {
        SandParticle& p = particles_[i];
        p.velocity += forces[i] * (dt / std::max(p.mass, 1.0e-6f));
        const Vec3 angularMomentum = applyInertiaTensor(p, p.angularVelocity);
        const Vec3 gyroscopicTorque = cross(p.angularVelocity, angularMomentum);
        p.angularVelocity += applyInverseInertiaTensor(
            p, torques[i] - gyroscopicTorque) * dt;
        p.angularVelocity *= std::exp(-material_.angularDamping * dt);
        p.velocity *= std::exp(-material_.linearDamping * dt);
        p.position += p.velocity * dt;

        // Integrate the world-space angular velocity into the particle orientation.
        const SandOrientation angularVelocityQuaternion{
            0.0f, p.angularVelocity.x, p.angularVelocity.y, p.angularVelocity.z};
        const SandOrientation orientationDerivative =
            multiply(angularVelocityQuaternion, p.orientation);
        p.orientation = normalized({
            p.orientation.w + 0.5f * orientationDerivative.w * dt,
            p.orientation.x + 0.5f * orientationDerivative.x * dt,
            p.orientation.y + 0.5f * orientationDerivative.y * dt,
            p.orientation.z + 0.5f * orientationDerivative.z * dt
        });

        const float restitution = material_.restitutionCoefficient;
        const float negativeXExtent = -ellipsoidSupportPoint(p, {-1.0f, 0.0f, 0.0f}).x;
        const float positiveXExtent = ellipsoidSupportPoint(p, {1.0f, 0.0f, 0.0f}).x;
        const float negativeZExtent = -ellipsoidSupportPoint(p, {0.0f, 0.0f, -1.0f}).z;
        const float positiveZExtent = ellipsoidSupportPoint(p, {0.0f, 0.0f, 1.0f}).z;
        if (p.position.x < boundsMin_.x + negativeXExtent) {
            p.position.x = boundsMin_.x + negativeXExtent;
            p.velocity.x = std::abs(p.velocity.x) * restitution;
        }
        if (p.position.x > boundsMax_.x - positiveXExtent) {
            p.position.x = boundsMax_.x - positiveXExtent;
            p.velocity.x = -std::abs(p.velocity.x) * restitution;
        }
        if (p.position.z < boundsMin_.z + negativeZExtent) {
            p.position.z = boundsMin_.z + negativeZExtent;
            p.velocity.z = std::abs(p.velocity.z) * restitution;
        }
        if (p.position.z > boundsMax_.z - positiveZExtent) {
            p.position.z = boundsMax_.z - positiveZExtent;
            p.velocity.z = -std::abs(p.velocity.z) * restitution;
        }
        const float floorExtent = -ellipsoidSupportPoint(p, {0.0f, -1.0f, 0.0f}).y;
        if (p.position.y < floorExtent) {
            p.position.y = floorExtent;
            if (p.velocity.y < 0.0f) p.velocity.y *= -restitution;
        }
        (void)clampMagnitude(p.velocity, 8.0f);
        (void)clampMagnitude(p.angularVelocity, 24.0f);
    }

    // Position-level contact stabilization prevents small DEM overlaps from
    // accumulating into a fluid-like collapse under gravity. Contacts are
    // projected apart using the same oriented-ellipsoid support geometry.
    for (int iteration = 0; iteration < 1; ++iteration) {
        std::unordered_map<Cell, std::vector<std::size_t>, CellHash> contactGrid;
        contactGrid.reserve(count * 2U);
        for (std::size_t i = 0; i < count; ++i)
            contactGrid[cellOf(particles_[i].position)].push_back(i);

        for (std::size_t i = 0; i < count; ++i) {
            SandParticle& p = particles_[i];
            const Cell cell = cellOf(p.position);
            const int range = std::max(1, static_cast<int>(std::ceil(
                (maximumShapeRadius(p) + maximumRadius) / gridCellSize)));
            for (int dz = -range; dz <= range; ++dz) {
                for (int dy = -range; dy <= range; ++dy) {
                    for (int dx = -range; dx <= range; ++dx) {
                        const auto found = contactGrid.find(
                            {cell.x + dx, cell.y + dy, cell.z + dz});
                        if (found == contactGrid.end()) continue;
                        for (const std::size_t j : found->second) {
                            if (j <= i) continue;
                            ++diagnostics_.candidatePairs;
                            SandParticle& q = particles_[j];
                            const Vec3 delta = q.position - p.position;
                            const float distanceSquared = delta.lengthSquared();
                            const float distance = std::sqrt(std::max(distanceSquared, 1.0e-12f));
                            const Vec3 normal = distanceSquared > 1.0e-12f
                                ? delta / distance : Vec3{1.0f, 0.0f, 0.0f};
                            const float supportP = std::max(
                                dot(ellipsoidSupportPoint(p, normal), normal), 1.0e-5f);
                            const float supportQ = std::max(
                                dot(ellipsoidSupportPoint(q, -normal), -normal), 1.0e-5f);
                            const float penetration = supportP + supportQ - distance - 0.0015f;
                            if (penetration <= 0.0f) continue;
                            const float invP = 1.0f / std::max(p.mass, 1.0e-6f);
                            const float invQ = 1.0f / std::max(q.mass, 1.0e-6f);
                            const float invSum = invP + invQ;
                            const Vec3 correction = normal * (penetration * 0.55f / invSum);
                            p.position -= correction * invP;
                            q.position += correction * invQ;

                            // Remove only the residual closing speed along this contact.
                            // Tangential motion remains available for realistic avalanching.
                            const float closingSpeed = dot(q.velocity - p.velocity, normal);
                            if (closingSpeed < 0.0f) {
                                const float normalImpulse = -closingSpeed / invSum;
                                p.velocity -= normal * (normalImpulse * invP);
                                q.velocity += normal * (normalImpulse * invQ);
                            }
                        }
                    }
                }
            }
        }

        // Project active grains out of dormant, immovable BPS support grains.
        // This is the geometric counterpart of the static-contact forces above.
        for (std::size_t i = 0; i < count; ++i) {
            SandParticle& p = particles_[i];
            const Cell cell = cellOf(p.position);
            const int range = std::max(1, static_cast<int>(std::ceil(
                (maximumShapeRadius(p) + maximumStoredRadius) / gridCellSize)));
            for (int dz = -range; dz <= range; ++dz) {
                for (int dy = -range; dy <= range; ++dy) {
                    for (int dx = -range; dx <= range; ++dx) {
                        const auto found = staticGrid.find(
                            {cell.x + dx, cell.y + dy, cell.z + dz});
                        if (found == staticGrid.end()) continue;
                        for (const std::size_t j : found->second) {
                            const StoredSandGrain& stored = storedGrains_[j];
                            SandParticle fixed;
                            fixed.position = stored.position;
                            fixed.shapeScale = stored.shapeScale;
                            fixed.orientation = stored.orientation;
                            fixed.radius = stored.radius;
                            const Vec3 delta = fixed.position - p.position;
                            const float distanceSquared = delta.lengthSquared();
                            const float distance = std::sqrt(
                                std::max(distanceSquared, 1.0e-12f));
                            const Vec3 normal = distanceSquared > 1.0e-12f
                                ? delta / distance : Vec3{0.0f, 1.0f, 0.0f};
                            const float supportP = std::max(
                                dot(ellipsoidSupportPoint(p, normal), normal), 1.0e-5f);
                            const float supportQ = std::max(
                                dot(ellipsoidSupportPoint(fixed, -normal), -normal), 1.0e-5f);
                            const float penetration = supportP + supportQ - distance - 0.0015f;
                            if (penetration <= 0.0f) continue;
                            p.position -= normal * penetration;
                            const float closingSpeed = dot(-p.velocity, normal);
                            if (closingSpeed < 0.0f) p.velocity += normal * closingSpeed;
                        }
                    }
                }
            }
        }

        // The immovable ground is an exact geometric constraint, not a spring.
        for (SandParticle& p : particles_) {
            const float floorExtent =
                -ellipsoidSupportPoint(p, {0.0f, -1.0f, 0.0f}).y;
            if (p.position.y < floorExtent) {
                p.position.y = floorExtent;
                if (p.velocity.y < 0.0f) p.velocity.y = 0.0f;
            }
        }
    }
}

void SandWorld::refineNear(const Vec3& point, float radius) {
    // Four physical scales: coarse aggregates -> medium grains -> fine grains -> micro-grains.
    // The hard cap keeps contact search and GPU instance generation bounded on 4 GB GPUs.
    // Keep headroom for BPS branch growth after the initial impact refinement.
    constexpr std::size_t maxPhysicalParticles = 768;
    bool topologyChanged = false;

    for (std::uint8_t targetLevel = 0; targetLevel < 3; ++targetLevel) {
        std::vector<SandParticle> refined;
        refined.reserve(std::min(maxPhysicalParticles, particles_.size() * 2U));
        const std::size_t availableBudget = particles_.size() < maxPhysicalParticles
            ? maxPhysicalParticles - particles_.size() : 0U;
        // Keep headroom for later refinement passes under the fixed particle budget.
        std::size_t remainingBudget = targetLevel == 0
            ? availableBudget / 2U : availableBudget;
        bool splitInPass = false;

        for (const SandParticle& p : particles_) {
            const float reach = radius + maximumShapeRadius(p);
            const bool insideRegion =
                (p.position - point).lengthSquared() <= reach * reach;
            if (p.lodLevel != targetLevel || !insideRegion || remainingBudget < 7U) {
                refined.push_back(p);
                continue;
            }

            const float childRadius = p.radius * 0.5f;
            // Eight children occupy the parent's cubic cell without initial overlap.
            // Their axis-neighbor centers are exactly one child diameter apart.
            const float offset = childRadius;
            for (int z = -1; z <= 1; z += 2) {
                for (int y = -1; y <= 1; y += 2) {
                    for (int x = -1; x <= 1; x += 2) {
                        SandParticle child;
                        child.id = nextParticleId_++;
                        child.familyId = p.familyId;
                        child.parentId = p.id;
                        const Vec3 childOffset{
                            static_cast<float>(x) * offset,
                            static_cast<float>(y) * offset,
                            static_cast<float>(z) * offset};
                        child.position = p.position + childOffset;
                        child.branchOrigin = child.position;
                        child.branchPropagationEnabled = p.branchPropagationEnabled;
                        child.branchActivationPending = p.branchActivationPending;

                        // Retain the parent's centre-of-mass velocity and angular
                        // momentum when distributing velocity to the eight children.
                        const float a = p.radius * p.shapeScale.x;
                        const float b = p.radius * p.shapeScale.y;
                        const float c = p.radius * p.shapeScale.z;
                        const float ix = 0.2f * p.mass * (b * b + c * c);
                        const float iy = 0.2f * p.mass * (a * a + c * c);
                        const float iz = 0.2f * p.mass * (a * a + b * b);
                        const float orbitalInertia = 2.0f * p.mass * offset * offset;
                        const Vec3 localAngularVelocity =
                            rotate(conjugate(p.orientation), p.angularVelocity);
                        const Vec3 childLocalAngularVelocity{
                            localAngularVelocity.x * ix / std::max(0.25f * ix + orbitalInertia, 1.0e-8f),
                            localAngularVelocity.y * iy / std::max(0.25f * iy + orbitalInertia, 1.0e-8f),
                            localAngularVelocity.z * iz / std::max(0.25f * iz + orbitalInertia, 1.0e-8f)
                        };
                        const Vec3 childAngularVelocity =
                            rotate(p.orientation, childLocalAngularVelocity);
                        child.velocity = p.velocity + cross(childAngularVelocity, childOffset);
                        child.angularVelocity = childAngularVelocity;
                        child.shapeScale = p.shapeScale;
                        child.orientation = p.orientation;
                        child.radius = childRadius;
                        child.mass = p.mass / 8.0f;
                        child.lodLevel = static_cast<std::uint8_t>(p.lodLevel + 1U);
                        initializeInternalGrains(child);
                        refined.push_back(child);
                    }
                }
            }
            remainingBudget -= 7U;
            splitInPass = true;
        }

        if (splitInPass) {
            particles_.swap(refined);
            topologyChanged = true;
        }
    }

    if (topologyChanged) tangentialContactHistory_.clear();
    lastToolPosition_ = point;
}

void SandWorld::coarsenQuietFamilies() {
    // A child set is identified by its immediate parent, not only its root family.
    // This allows level-2 grains to merge back to level 1 before returning to level 0.
    std::unordered_map<std::uint32_t, std::vector<std::size_t>> childrenByParent;
    childrenByParent.reserve(particles_.size());
    for (std::size_t i = 0; i < particles_.size(); ++i) {
        const SandParticle& p = particles_[i];
        if (p.lodLevel > 0 && p.parentId != 0) {
            childrenByParent[p.parentId].push_back(i);
        }
    }

    std::vector<bool> merged(particles_.size(), false);
    std::vector<SandParticle> parents;
    parents.reserve(childrenByParent.size());
    for (const auto& [parentId, indices] : childrenByParent) {
        if (indices.size() != 8) continue;
        const std::uint8_t childLevel = particles_[indices.front()].lodLevel;
        const std::uint32_t familyId = particles_[indices.front()].familyId;
        if (childLevel == 0) continue;

        bool validSiblingSet = true;
        for (const std::size_t index : indices) {
            if (particles_[index].lodLevel != childLevel ||
                particles_[index].familyId != familyId) {
                validSiblingSet = false;
                break;
            }
        }
        if (!validSiblingSet) continue;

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
        Vec3 angularMomentum{};
        for (const std::size_t index : indices) {
            const SandParticle& p = particles_[index];
            const Vec3 arm = p.position - center;
            maximumDistance = std::max(maximumDistance, arm.length());
            maximumSpeedDelta = std::max(
                maximumSpeedDelta, (p.velocity - averageVelocity).length());
            angularMomentum += applyInertiaTensor(p, p.angularVelocity);
            angularMomentum += cross(arm, (p.velocity - averageVelocity) * p.mass);
        }
        const float parentRadius = particles_[indices.front()].radius * 2.0f;
        const bool nearTool = (center - lastToolPosition_).lengthSquared() < 1.8f * 1.8f;
        // Keep separated grains resolved until they are genuinely settled and compact.
        if (maximumDistance > parentRadius * 0.72f ||
            maximumSpeedDelta > 0.12f || nearTool) continue;

        SandParticle parent;
        parent.id = parentId;
        parent.familyId = familyId;
        parent.parentId = childLevel > 1 ? familyId : 0U;
        parent.lodLevel = static_cast<std::uint8_t>(childLevel - 1U);
        parent.position = center;
        parent.branchOrigin = center;
        parent.branchPropagationEnabled = std::any_of(indices.begin(), indices.end(),
            [this](std::size_t index) { return particles_[index].branchPropagationEnabled; });
        parent.branchActivationPending = std::any_of(indices.begin(), indices.end(),
            [this](std::size_t index) { return particles_[index].branchActivationPending; });
        parent.velocity = averageVelocity;
        parent.radius = parentRadius;
        parent.mass = totalMass;
        parent.shapeScale = particles_[indices.front()].shapeScale;
        parent.orientation = particles_[indices.front()].orientation;
        initializeInternalGrains(parent);
        parent.angularVelocity = applyInverseInertiaTensor(parent, angularMomentum);
        parents.push_back(parent);
        for (const std::size_t index : indices) merged[index] = true;
    }
    if (parents.empty()) return;

    std::vector<SandParticle> result;
    result.reserve(particles_.size());
    for (std::size_t i = 0; i < particles_.size(); ++i) {
        if (!merged[i]) result.push_back(particles_[i]);
    }
    result.insert(result.end(), parents.begin(), parents.end());
    particles_.swap(result);
    tangentialContactHistory_.clear();
}

void SandWorld::strike(
    const Vec3& point, const Vec3& impulseDirection,
    float radius, float impulseStrength) {
    // No applied force means no BPS wake-up: dormant material stays dormant.
    if (!(impulseStrength > 1.0e-4f) || !std::isfinite(impulseStrength)) return;
    const float safeRadius = std::clamp(radius, 0.15f, 2.5f);
    // Wake a local physical island plus a support halo; the rest of the dune
    // remains static and is not included in the DEM solver.
    activateStoredRegion(point, safeRadius + 0.70f);
    refineNear(point, safeRadius + 0.25f);
    const Vec3 preferred = impulseDirection.normalized();
    for (SandParticle& p : particles_) {
        const Vec3 delta = p.position - point;
        const float distance = delta.length();
        const float reach = safeRadius + maximumShapeRadius(p);
        if (distance >= reach) continue;
        const float falloff = 1.0f - distance / reach;
        const Vec3 radial = distance > 1.0e-5f ? delta / distance : Vec3{0.0f, 1.0f, 0.0f};
        // The strike follows the actual incoming tool direction; no artificial
        // upward bias is added, so the impact excavates a depression instead of
        // lifting the whole surface like a splash.
        const Vec3 direction = (radial * 0.55f + preferred * 0.75f).normalized();
        Vec3 deltaVelocity = direction *
            (std::clamp(impulseStrength, 0.0f, 4.0f) * falloff /
             std::max(p.mass, 0.025f));
        (void)clampMagnitude(deltaVelocity, 4.2f);
        const Vec3 aggregateImpulse = deltaVelocity * p.mass;

        // Distribute the impact over the six hidden directional DEM nodes.
        // Their summed impulse drives the aggregate; their lever arms create torque.
        float totalWeight = 0.0f;
        std::array<float, 6> nodeWeights{};
        for (std::size_t node = 0; node < p.internalGrains.size(); ++node) {
            const Vec3 nodePosition = p.position +
                rotate(p.orientation, p.internalGrains[node].localPosition);
            const float nodeDistance = (nodePosition - point).length();
            nodeWeights[node] = std::max(0.0f, 1.0f -
                nodeDistance / std::max(reach, 1.0e-4f));
            totalWeight += nodeWeights[node];
        }
        Vec3 aggregateTorque{};
        if (totalWeight > 1.0e-6f) {
            for (std::size_t node = 0; node < p.internalGrains.size(); ++node) {
                if (nodeWeights[node] <= 0.0f) continue;
                const Vec3 arm = rotate(p.orientation, p.internalGrains[node].localPosition);
                const Vec3 nodeImpulse = aggregateImpulse * (nodeWeights[node] / totalWeight);
                aggregateTorque += cross(arm, nodeImpulse);
            }
        }
        p.velocity += aggregateImpulse / std::max(p.mass, 1.0e-6f);
        p.angularVelocity += applyInverseInertiaTensor(p, aggregateTorque);
        if (aggregateImpulse.lengthSquared() > 1.0e-6f) {
            p.branchPropagationEnabled = true;
            p.branchActivationPending = true;
        }
    }
    lastToolPosition_ = point;
}

float SandWorld::extractMassAtPoint(
    const Vec3& point, float radius, float requestedMass) noexcept {
    if (!(requestedMass > 0.0f) || !(radius > 0.0f)) return 0.0f;
    float remaining = requestedMass;
    float extracted = 0.0f;

    // Static material can also transfer mass without waking a DEM branch.
    for (StoredSandGrain& grain : storedGrains_) {
        if ((grain.position - point).length() >
            radius + grain.radius * std::max({
                grain.shapeScale.x, grain.shapeScale.y, grain.shapeScale.z})) continue;
        const float oldMass = grain.mass;
        const float take = std::min(remaining, oldMass * 0.08f);
        if (take <= 0.0f || oldMass - take <= oldMass * 0.90f) continue;
        const float ratio = (oldMass - take) / oldMass;
        grain.mass -= take;
        grain.radius *= std::cbrt(ratio);
        remaining -= take;
        extracted += take;
        if (remaining <= requestedMass * 1.0e-4f) return extracted;
    }

    for (SandParticle& particle : particles_) {
        const float distance = (particle.position - point).length();
        if (distance > radius + maximumShapeRadius(particle)) continue;
        const float oldMass = particle.mass;
        const float take = std::min(remaining, oldMass * 0.08f);
        if (take <= 0.0f || oldMass - take <= oldMass * 0.90f) continue;
        const float ratio = (oldMass - take) / oldMass;
        particle.mass -= take;
        particle.radius *= std::cbrt(ratio);
        for (SandInternalGrain& node : particle.internalGrains) {
            node.mass *= ratio;
            node.radius *= std::cbrt(ratio);
        }
        remaining -= take;
        extracted += take;
        if (remaining <= requestedMass * 1.0e-4f) break;
    }
    return extracted;
}

void SandWorld::depositMassAtPoint(const Vec3& point, float mass) noexcept {
    if (!(mass > 0.0f)) return;
    StoredSandGrain* nearestStored = nullptr;
    SandParticle* nearestActive = nullptr;
    float nearestDistanceSquared = std::numeric_limits<float>::max();
    for (StoredSandGrain& grain : storedGrains_) {
        const float distanceSquared = (grain.position - point).lengthSquared();
        if (distanceSquared < nearestDistanceSquared) {
            nearestDistanceSquared = distanceSquared;
            nearestStored = &grain;
            nearestActive = nullptr;
        }
    }
    for (SandParticle& particle : particles_) {
        const float distanceSquared = (particle.position - point).lengthSquared();
        if (distanceSquared < nearestDistanceSquared) {
            nearestDistanceSquared = distanceSquared;
            nearestStored = nullptr;
            nearestActive = &particle;
        }
    }
    if (nearestStored != nullptr) {
        const float oldMass = nearestStored->mass;
        const float newMass = oldMass + mass;
        nearestStored->radius *= std::cbrt(newMass / std::max(oldMass, 1.0e-8f));
        nearestStored->mass = newMass;
    } else if (nearestActive != nullptr) {
        const float oldMass = nearestActive->mass;
        const float newMass = oldMass + mass;
        const float ratio = newMass / std::max(oldMass, 1.0e-8f);
        nearestActive->mass = newMass;
        nearestActive->radius *= std::cbrt(ratio);
        for (SandInternalGrain& node : nearestActive->internalGrains) {
            node.mass *= ratio;
            node.radius *= std::cbrt(ratio);
        }
    }
}

void SandWorld::sweepTool(
    const Vec3& from, const Vec3& to, float radius, float strength) {
    const Vec3 midpoint = (from + to) * 0.5f;
    const float sweepLength = (to - from).length();
    const float safeRadius = std::clamp(radius, 0.12f, 1.8f);
    activateStoredRegion(midpoint, safeRadius + sweepLength * 0.5f + 1.15f);
    refineNear(midpoint, safeRadius + sweepLength * 0.5f + 0.2f);
    for (SandParticle& p : particles_) {
        const Vec3 closest = closestPointOnSegment(p.position, from, to);
        const Vec3 delta = p.position - closest;
        const float distance = delta.length();
        const float reach = safeRadius + maximumShapeRadius(p);
        if (distance >= reach) continue;
        const float falloff = 1.0f - distance / reach;
        const Vec3 radial = distance > 1.0e-5f
            ? delta / distance : Vec3{0.0f, 0.65f, 0.76f};
        Vec3 impulse = (radial + Vec3{0.0f, 0.25f, 0.0f}).normalized() *
            (std::clamp(strength, 0.0f, 3.0f) * falloff /
             std::max(p.mass, 0.025f));
        (void)clampMagnitude(impulse, 3.6f);
        const Vec3 contactImpulse = impulse * p.mass;
        p.velocity += impulse;
        if (impulse.lengthSquared() > 1.0e-6f) {
            p.branchPropagationEnabled = true;
            p.branchActivationPending = true;
        }
        const Vec3 contactArm = ellipsoidSupportPoint(p, -radial);
        p.angularVelocity += applyInverseInertiaTensor(
            p, cross(contactArm, contactImpulse));
    }
    lastToolPosition_ = to;
}

void SandWorld::applyImpulseAtPoint(
    std::uint32_t particleId, const Vec3& worldPoint,
    const Vec3& impulse) noexcept {
    if (!std::isfinite(impulse.x) || !std::isfinite(impulse.y) ||
        !std::isfinite(impulse.z)) return;
    for (SandParticle& particle : particles_) {
        if (particle.id != particleId) continue;
        const float mass = std::max(particle.mass, 1.0e-6f);
        particle.velocity += impulse / mass;
        if (impulse.lengthSquared() > 1.0e-6f) {
            particle.branchPropagationEnabled = true;
            particle.branchActivationPending = true;
        }
        particle.angularVelocity += applyInverseInertiaTensor(
            particle, cross(worldPoint - particle.position, impulse));
        return;
    }
}

void SandWorld::buildVisualParticles(std::vector<SandVisualParticle>& output) const {
    // Physical DEM proxies stay invisible. The visible dune is the continuous
    // heightfield; the separate smoke-textured dust system handles airborne visuals.
    output.clear();
}

std::size_t SandWorld::refinedParticleCount() const noexcept {
    return static_cast<std::size_t>(std::count_if(
        particles_.begin(), particles_.end(),
        [](const SandParticle& p) { return p.lodLevel != 0; }));
}
float SandWorld::totalMass() const noexcept {
    float mass = 0.0f;
    for (const StoredSandGrain& grain : storedGrains_) mass += grain.mass;
    for (const SandParticle& particle : particles_) mass += particle.mass;
    return mass;
}
Vec3 SandWorld::angularMomentum() const noexcept {
    Vec3 momentum{};
    for (const SandParticle& p : particles_) {
        momentum += cross(p.position, p.velocity * p.mass);
        momentum += applyInertiaTensor(p, p.angularVelocity);
    }
    return momentum;
}

float SandWorld::kineticEnergy() const noexcept {
    float energy = 0.0f;
    for (const SandParticle& p : particles_) {
        energy += 0.5f * p.mass * p.velocity.lengthSquared();
        energy += 0.5f * dot(p.angularVelocity,
            applyInertiaTensor(p, p.angularVelocity));
    }
    return energy;
}

} // namespace yw::sand
