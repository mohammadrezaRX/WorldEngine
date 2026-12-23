#include "YourWorld/Physics/BPS/BPSWorld.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <utility>

namespace yw::physics::bps {
namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kClumpInertiaFactor = 0.4f;
constexpr float kMinimumContactOverlap = 1.0e-6f;
constexpr float kTangentialStiffnessRatio = 0.5f;

[[nodiscard]] float dampingRatioFromRestitution(float restitution) noexcept {
    const float safeRestitution = std::clamp(restitution, 0.01f, 0.99f);
    const float logarithm = std::abs(std::log(safeRestitution));
    return logarithm / std::sqrt(kPi * kPi + logarithm * logarithm);
}

[[nodiscard]] float sphereVolume(float radius) noexcept {
    return (4.0f / 3.0f) * kPi * radius * radius * radius;
}

constexpr std::size_t kClumpComponentCount = 12U;
constexpr float kClumpBoundScale = 1.02f;
constexpr float kIcosahedronGoldenRatio = 1.61803398875f;

struct ClumpComponent final {
    Vec3 offset{};
    float radius = 0.0f;
};

[[nodiscard]] Quaternion normalizeQuaternion(const Quaternion& value) noexcept {
    const float normSquared =
        value.w * value.w + value.x * value.x +
        value.y * value.y + value.z * value.z;
    if (normSquared <= 1.0e-12f || !std::isfinite(normSquared)) {
        return {};
    }
    const float inverseNorm = 1.0f / std::sqrt(normSquared);
    return {
        value.w * inverseNorm,
        value.x * inverseNorm,
        value.y * inverseNorm,
        value.z * inverseNorm
    };
}

[[nodiscard]] Quaternion multiplyQuaternion(
    const Quaternion& a, const Quaternion& b) noexcept {
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
    };
}

[[nodiscard]] Quaternion quaternionFromEulerXYZ(const Vec3& angles) noexcept {
    const float halfX = 0.5f * angles.x;
    const float halfY = 0.5f * angles.y;
    const float halfZ = 0.5f * angles.z;
    const Quaternion qx{
        std::cos(halfX), std::sin(halfX), 0.0f, 0.0f};
    const Quaternion qy{
        std::cos(halfY), 0.0f, std::sin(halfY), 0.0f};
    const Quaternion qz{
        std::cos(halfZ), 0.0f, 0.0f, std::sin(halfZ)};
    // rotateEulerXYZ applied X, then Y, then Z: R = Rz * Ry * Rx.
    return normalizeQuaternion(multiplyQuaternion(
        multiplyQuaternion(qz, qy), qx));
}

[[nodiscard]] Vec3 rotateByQuaternion(
    const Vec3& value, const Quaternion& q) noexcept {
    // Callers normalize once per rigid grain; every lobe shares the same unit q.
    const Vec3 vectorPart{q.x, q.y, q.z};
    const Vec3 twiceCross = cross(vectorPart, value) * 2.0f;
    return value + twiceCross * q.w + cross(vectorPart, twiceCross);
}

[[nodiscard]] Vec3 quaternionToEulerXYZ(const Quaternion& orientation) noexcept {
    const Quaternion q = normalizeQuaternion(orientation);

    const float sinRollCosPitch = 2.0f * (q.w * q.x + q.y * q.z);
    const float cosRollCosPitch =
        1.0f - 2.0f * (q.x * q.x + q.y * q.y);
    const float roll = std::atan2(sinRollCosPitch, cosRollCosPitch);

    const float sinPitch = 2.0f * (q.w * q.y - q.z * q.x);
    const float pitch = std::abs(sinPitch) >= 1.0f
        ? std::copysign(0.5f * kPi, sinPitch)
        : std::asin(sinPitch);

    const float sinYawCosPitch = 2.0f * (q.w * q.z + q.x * q.y);
    const float cosYawCosPitch =
        1.0f - 2.0f * (q.y * q.y + q.z * q.z);
    const float yaw = std::atan2(sinYawCosPitch, cosYawCosPitch);
    return {roll, pitch, yaw};
}

void applyWorldOrientationDelta(Particle& particle, const Vec3& rotationVector) noexcept {
    const float angle = rotationVector.length();
    if (angle > 1.0e-8f && std::isfinite(angle)) {
        const Vec3 axis = rotationVector / angle;
        const float halfAngle = 0.5f * angle;
        const float sine = std::sin(halfAngle);
        const Quaternion delta{
            std::cos(halfAngle),
            axis.x * sine,
            axis.y * sine,
            axis.z * sine
        };
        // Angular velocity and contact torques are world-space; pre-multiply.
        particle.orientation = normalizeQuaternion(
            multiplyQuaternion(delta, particle.orientation));
        particle.rotation = quaternionToEulerXYZ(particle.orientation);
    }
}

[[nodiscard]] std::array<ClumpComponent, kClumpComponentCount>
clumpComponents(const Particle& particle) noexcept {
    // Twelve overlapping lobes follow the vertices of an icosahedron.
    // Unlike the four-lobe tetrahedron, this shape has near-continuous support
    // in every direction (minimum support ~= 0.92 R), so the HCP seed does not
    // contain large orientation-dependent gaps between neighboring grains.
    constexpr float g = kIcosahedronGoldenRatio;
    constexpr std::array<Vec3, kClumpComponentCount> directions{{
        {0.0f,  1.0f,  g}, {0.0f, -1.0f,  g},
        {0.0f,  1.0f, -g}, {0.0f, -1.0f, -g},
        {1.0f,  g, 0.0f}, {-1.0f,  g, 0.0f},
        {1.0f, -g, 0.0f}, {-1.0f, -g, 0.0f},
        {g, 0.0f,  1.0f}, {g, 0.0f, -1.0f},
        {-g, 0.0f,  1.0f}, {-g, 0.0f, -1.0f}
    }};

    constexpr float offsetScale = 0.38f;
    constexpr float radiusScale = 0.62f;
    const Quaternion orientation = normalizeQuaternion(particle.orientation);
    std::array<ClumpComponent, kClumpComponentCount> result{};
    for (std::size_t i = 0; i < kClumpComponentCount; ++i) {
        const Vec3 localOffset =
            directions[i].normalized() * (particle.collisionRadius * offsetScale);
        result[i].offset = rotateByQuaternion(localOffset, orientation);
        result[i].radius = particle.collisionRadius * radiusScale;
    }
    return result;
}

} // namespace

BPSWorld::BPSWorld()
    : BPSWorld(Settings{}) {
}

BPSWorld::BPSWorld(const Settings& settings)
    : settings_(settings) {
    settings_.fixedTimeStep = std::max(settings_.fixedTimeStep, 1.0f / 1000.0f);
    settings_.spatialCellSize = std::max(settings_.spatialCellSize, 0.05f);
    environmentPlanes_.push_back(CollisionPlane{
        {0.0f, settings_.groundHeight, 0.0f},
        {0.0f, 1.0f, 0.0f},
        0.78f, 0.60f, 0.0f
    });
}

void BPSWorld::reset() noexcept {
    particles_.clear();
    dust_.clear();
    particleIndex_.clear();
    contactHistory_.clear();
    forceScratch_.clear();
    torqueScratch_.clear();
    contactStep_ = 0;
    nextParticleId_ = 1;
    createdMassTotal_ = 0.0;
    createdRepresentedVolumeTotal_ = 0.0;
    createdSolidVolumeTotal_ = 0.0;
    accumulator_ = 0.0f;
    diagnostics_ = {};
    environmentPlanes_.clear();
    environmentPlanes_.push_back(CollisionPlane{
        {0.0f, settings_.groundHeight, 0.0f},
        {0.0f, 1.0f, 0.0f},
        0.78f, 0.60f, 0.0f
    });
}

void BPSWorld::createTestMound() {
    reset();

    Material sand;
    sand.trueDensity = 2650.0f;
    sand.bulkDensity = 1580.0f;
    sand.staticFriction = 0.88f;
    sand.dynamicFriction = 0.76f;
    sand.restitution = 0.045f;
    // Soft-sphere contact stiffness for the current 0.21 m bulk proxies.
    // These are starting calibration values, not a measured sand law.
    sand.normalStiffness = 180000.0f;
    sand.damping = 0.22f;
    sand.rollingResistance = 0.95f;

    // One BPS representative is a rigid porous clump. Its mass is derived
    // from true solid density, while its contact envelope is derived from
    // represented bulk volume. This keeps HCP spacing consistent with the
    // intended loose-sand bulk density instead of packing solid-volume spheres
    // into a region that is too small for the represented material.
    constexpr float solidRadius = 0.21f;
    const float mass = sand.trueDensity * sphereVolume(solidRadius);
    const float representedBulkVolume = mass / sand.bulkDensity;
    const float radius = std::cbrt(
        3.0f * representedBulkVolume / (4.0f * kPi));

    // The icosahedral 12-lobe clump has a worst-case support radius near
    // 0.92 R. HCP spacing must not exceed the sum of those directional supports,
    // otherwise the seeded heap starts with disconnected load-bearing neighbors.
    constexpr float packingRatio = 0.92f;
    const float packingDiameter = 2.0f * radius * packingRatio;
    const float horizontalStep = packingDiameter;
    const float depthStep = packingDiameter * 0.86602540378f;
    const float verticalStep = packingDiameter * 0.81649658093f;

    // Set the seed height by its rendered top envelope and let its toe reach
    // the floor. The old fixed radius clipped the outer rows above ground,
    // creating a free vertical edge that immediately avalanched outward.
    constexpr float crestSurfaceHeight = 2.85f;
    constexpr float reposeGradient = 0.50f;
    constexpr float baseSupportRatio = 0.91f;
    const float baseCenterHeight = settings_.groundHeight + radius * baseSupportRatio;
    const float crestCenterHeight = crestSurfaceHeight - radius;
    const float moundRadius =
        (crestCenterHeight - baseCenterHeight) / reposeGradient;
    const int maximumRows = static_cast<int>(std::ceil(moundRadius / depthStep)) + 1;
    const int maximumColumns = static_cast<int>(std::ceil(moundRadius / horizontalStep)) + 1;
    const int maximumLayers = static_cast<int>(
        std::ceil((crestCenterHeight - baseCenterHeight) / verticalStep)) + 1;

    for (int layer = 0; layer < maximumLayers; ++layer) {
        const bool layerB = (layer & 1) != 0;
        const float layerOffsetX = layerB ? horizontalStep * 0.5f : 0.0f;
        const float layerOffsetZ = layerB ? depthStep / 3.0f : 0.0f;
        const float y = baseCenterHeight +
            static_cast<float>(layer) * verticalStep;

        for (int iz = -maximumRows; iz <= maximumRows; ++iz) {
            const float z = static_cast<float>(iz) * depthStep + layerOffsetZ;
            for (int ix = -maximumColumns; ix <= maximumColumns; ++ix) {
                const float stagger = (iz & 1) != 0 ? horizontalStep * 0.5f : 0.0f;
                const float x = static_cast<float>(ix) * horizontalStep +
                    stagger + layerOffsetX;
                const float radial = std::sqrt(x * x + z * z);
                if (radial > moundRadius) continue;

                const float targetCenterHeight =
                    crestCenterHeight - radial * reposeGradient;
                if (y > targetCenterHeight) continue;

                const ParticleId id = addParticle({x, y, z}, {}, mass, radius, sand);
                if (layer == 0) {
                    // The tetrahedral support radius depends on orientation.
                    // Seat every toe representative by its actual lowest lobe
                    // instead of leaving a direction-dependent gap above ground.
                    Particle* baseParticle = findParticle(id);
                    if (baseParticle != nullptr) {
                        const auto components = clumpComponents(*baseParticle);
                        float lowerExtent = std::numeric_limits<float>::max();
                        for (const ClumpComponent& component : components) {
                            lowerExtent = std::min(
                                lowerExtent, component.offset.y - component.radius);
                        }
                        baseParticle->position.y =
                            settings_.groundHeight - lowerExtent - 1.0e-4f;
                    }
                }
            }
        }
    }

    // All material starts dynamically active. The first fixed steps must
    // build and settle the contact-force network under gravity. Never seed a
    // heap by freezing particles in a hand-authored final shape.
    refreshDiagnostics();
}

ParticleId BPSWorld::addParticle(
    const Vec3& position,
    const Vec3& velocity,
    float mass,
    float collisionRadius,
    const Material& material) {
    if (mass <= 0.0f || collisionRadius <= 0.0f ||
        !std::isfinite(mass) || !std::isfinite(collisionRadius)) return 0;

    Particle particle;
    particle.id = nextParticleId_++;
    particle.position = position;
    particle.velocity = velocity;
    // Deterministic varied grain orientation avoids a perfectly aligned
    // artificial lattice while keeping the initial state reproducible.
    const float orientationSeed = static_cast<float>(particle.id);
    particle.rotation = {
        std::fmod(orientationSeed * 2.39996323f, 2.0f * kPi),
        std::fmod(orientationSeed * 0.75487766f, 2.0f * kPi),
        std::fmod(orientationSeed * 1.32471796f, 2.0f * kPi)
    };
    particle.orientation = quaternionFromEulerXYZ(particle.rotation);
    particle.mass = mass;
    particle.collisionRadius = collisionRadius;
    particle.material = material;
    const float safeBulkDensity = std::max(material.bulkDensity, 1.0f);
    const float safeTrueDensity = std::max(material.trueDensity, 1.0f);
    particle.representedVolume = mass / safeBulkDensity;
    particle.solidVolume = mass / safeTrueDensity;
    particle.bulkDensity = mass / std::max(particle.representedVolume, 1.0e-9f);
    particle.state = ParticleState::Active;
    particles_.push_back(particle);
    particleIndex_.emplace(particle.id, particles_.size() - 1U);
    createdMassTotal_ += static_cast<double>(mass);
    createdRepresentedVolumeTotal_ += static_cast<double>(particle.representedVolume);
    createdSolidVolumeTotal_ += static_cast<double>(particle.solidVolume);
    return particle.id;
}

void BPSWorld::addStaticPlane(const CollisionPlane& plane) {
    const Vec3 normal = plane.normal.normalized();
    if (normal.lengthSquared() <= 1.0e-8f) return;
    CollisionPlane normalizedPlane = plane;
    normalizedPlane.normal = normal;
    normalizedPlane.staticFriction = std::max(0.0f, plane.staticFriction);
    normalizedPlane.dynamicFriction = std::max(0.0f, plane.dynamicFriction);
    normalizedPlane.restitution = std::clamp(plane.restitution, 0.0f, 1.0f);
    environmentPlanes_.push_back(normalizedPlane);
}

void BPSWorld::clearStaticPlanes() noexcept {
    environmentPlanes_.clear();
}

bool BPSWorld::setParticleKinematics(
    ParticleId particleId, const Vec3& velocity, const Vec3& angularVelocity) noexcept {
    Particle* particle = findParticle(particleId);
    if (particle == nullptr || !isLeaf(*particle)) return false;
    particle->velocity = velocity;
    particle->angularVelocity = angularVelocity;
    particle->state = ParticleState::Active;
    particle->internal.stableTime = 0.0f;
    return true;
}

void BPSWorld::step(float frameDeltaSeconds) noexcept {
    if (!std::isfinite(frameDeltaSeconds) || frameDeltaSeconds <= 0.0f) return;
    const float clampedDelta = std::min(frameDeltaSeconds, settings_.maximumFrameTime);
    accumulator_ += clampedDelta;

    std::uint32_t substeps = 0;
    constexpr std::uint32_t maximumSubsteps = 12U;
    while (accumulator_ >= settings_.fixedTimeStep && substeps < maximumSubsteps) {
        stepFixed(settings_.fixedTimeStep);
        accumulator_ -= settings_.fixedTimeStep;
        ++substeps;
    }
    if (substeps == maximumSubsteps) {
        accumulator_ = std::min(accumulator_, settings_.fixedTimeStep);
    }
    refreshDiagnostics();
}

std::size_t BPSWorld::CellHash::operator()(const Cell& cell) const noexcept {
    const auto mix = [](std::uint32_t value) noexcept {
        value ^= value >> 16U;
        value *= 0x7feb352dU;
        value ^= value >> 15U;
        value *= 0x846ca68bU;
        value ^= value >> 16U;
        return value;
    };
    const std::uint32_t x = mix(static_cast<std::uint32_t>(cell.x));
    const std::uint32_t y = mix(static_cast<std::uint32_t>(cell.y));
    const std::uint32_t z = mix(static_cast<std::uint32_t>(cell.z));
    return static_cast<std::size_t>(x ^ (y * 0x9e3779b9U) ^ (z * 0x85ebca6bU));
}

std::size_t BPSWorld::ContactKeyHash::operator()(const ContactKey& key) const noexcept {
    const std::size_t first = std::hash<ParticleId>{}(key.first);
    const std::size_t second = std::hash<ParticleId>{}(key.second);
    const std::size_t plane = std::hash<std::uint32_t>{}(key.environmentIndex);
    return first ^ (second + 0x9e3779b9U + (first << 6U) + (first >> 2U)) ^
        (plane + 0x85ebca6bU + (second << 6U) + (second >> 2U));
}

Particle* BPSWorld::findParticle(ParticleId id) noexcept {
    const auto it = particleIndex_.find(id);
    return it == particleIndex_.end() || it->second >= particles_.size()
        ? nullptr : &particles_[it->second];
}

const Particle* BPSWorld::findParticle(ParticleId id) const noexcept {
    const auto it = particleIndex_.find(id);
    return it == particleIndex_.end() || it->second >= particles_.size()
        ? nullptr : &particles_[it->second];
}

float BPSWorld::inverseMass(const Particle& particle) noexcept {
    return particle.mass > 1.0e-8f ? 1.0f / particle.mass : 0.0f;
}

float BPSWorld::inverseInertia(const Particle& particle) noexcept {
    const float inertia = kClumpInertiaFactor * particle.mass *
        particle.collisionRadius * particle.collisionRadius;
    return inertia > 1.0e-8f ? 1.0f / inertia : 0.0f;
}

bool BPSWorld::isLeaf(const Particle& particle) noexcept {
    return particle.childCount == 0U &&
        particle.state != ParticleState::Inactive;
}

float BPSWorld::effectiveFriction(const Particle& particle) const noexcept {
    const float scaleGain = particle.material.scaleFrictionGain *
        static_cast<float>(particle.level);
    return std::clamp(particle.material.dynamicFriction + scaleGain, 0.05f, 1.4f);
}

void BPSWorld::buildContacts(std::vector<Contact>& contacts) noexcept {
    contacts.clear();
    std::unordered_map<Cell, std::vector<std::size_t>, CellHash> grid;
    grid.reserve(particles_.size() * 2U);

    // Cache each rigid grain's rotated component centres once per broadphase
    // build. Recomputing trigonometric orientation transforms for every
    // neighbouring particle pair dominated the first clump prototype.
    std::vector<std::array<ClumpComponent, kClumpComponentCount>> componentCache(
        particles_.size());
    float maximumDiameter = 0.0f;
    for (std::size_t i = 0; i < particles_.size(); ++i) {
        const Particle& particle = particles_[i];
        if (!isLeaf(particle)) continue;
        componentCache[i] = clumpComponents(particle);
        maximumDiameter = std::max(
            maximumDiameter,
            particle.collisionRadius * 2.0f * kClumpBoundScale);
    }
    const float cellSize = std::max(
        settings_.spatialCellSize, std::max(maximumDiameter, 0.05f));
    const auto cellFor = [cellSize](const Vec3& position) noexcept {
        return Cell{
            static_cast<int>(std::floor(position.x / cellSize)),
            static_cast<int>(std::floor(position.y / cellSize)),
            static_cast<int>(std::floor(position.z / cellSize))
        };
    };

    for (std::size_t i = 0; i < particles_.size(); ++i) {
        if (!isLeaf(particles_[i])) continue;
        grid[cellFor(particles_[i].position)].push_back(i);
    }

    std::uint64_t candidates = 0;
    for (std::size_t i = 0; i < particles_.size(); ++i) {
        Particle& a = particles_[i];
        if (!isLeaf(a)) continue;
        const Cell center = cellFor(a.position);
        const auto& componentsA = componentCache[i];

        for (int dz = -1; dz <= 1; ++dz) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    const Cell neighbor{center.x + dx, center.y + dy, center.z + dz};
                    const auto bucket = grid.find(neighbor);
                    if (bucket == grid.end()) continue;

                    for (const std::size_t j : bucket->second) {
                        if (j <= i) continue;
                        Particle& b = particles_[j];
                        ++candidates;

                        const Vec3 centreDelta = b.position - a.position;
                        const float envelopeRadius =
                            (a.collisionRadius + b.collisionRadius) * kClumpBoundScale;
                        const float centreDistanceSquared = centreDelta.lengthSquared();
                        if (centreDistanceSquared >= envelopeRadius * envelopeRadius) {
                            continue;
                        }

                        const auto& componentsB = componentCache[j];
                        constexpr std::size_t maximumLobeContacts =
                            kClumpComponentCount * kClumpComponentCount;
                        std::array<Contact, maximumLobeContacts> candidatesForPair{};
                        std::size_t candidateContactCount = 0U;
                        const float visibilityTolerance =
                            0.012f * std::min(a.collisionRadius, b.collisionRadius);

                        // Each exposed lobe pair has its own true sphere-sphere
                        // contact normal. The old shared centre-line normal made
                        // off-axis patches exert forces along a direction that
                        // was not their actual geometric normal.
                        for (std::size_t ca = 0; ca < kClumpComponentCount; ++ca) {
                            const ClumpComponent& componentA = componentsA[ca];
                            const Vec3 centreA = a.position + componentA.offset;

                            for (std::size_t cb = 0; cb < kClumpComponentCount; ++cb) {
                                const ClumpComponent& componentB = componentsB[cb];
                                const Vec3 centreB = b.position + componentB.offset;
                                const Vec3 delta = centreB - centreA;
                                const float radiusSum = componentA.radius + componentB.radius;
                                const float distanceSquared = delta.lengthSquared();
                                if (distanceSquared >= radiusSum * radiusSum) continue;

                                const float distance = std::sqrt(
                                    std::max(distanceSquared, 1.0e-12f));
                                const Vec3 normal = distance > 1.0e-6f
                                    ? delta / distance
                                    : (centreDelta.lengthSquared() > 1.0e-8f
                                        ? centreDelta.normalized()
                                        : Vec3{((a.id ^ b.id ^ ca ^ cb) & 1U)
                                            ? 1.0f : -1.0f, 0.0f, 0.0f});

                                const Vec3 pointA =
                                    centreA + normal * componentA.radius;
                                const Vec3 pointB =
                                    centreB - normal * componentB.radius;

                                bool exposedA = true;
                                for (std::size_t other = 0;
                                     other < kClumpComponentCount; ++other) {
                                    if (other == ca) continue;
                                    const Vec3 otherCentre =
                                        a.position + componentsA[other].offset;
                                    const float otherRadius =
                                        componentsA[other].radius - visibilityTolerance;
                                    if (otherRadius > 0.0f &&
                                        (pointA - otherCentre).lengthSquared() <
                                            otherRadius * otherRadius) {
                                        exposedA = false;
                                        break;
                                    }
                                }
                                if (!exposedA) continue;

                                bool exposedB = true;
                                for (std::size_t other = 0;
                                     other < kClumpComponentCount; ++other) {
                                    if (other == cb) continue;
                                    const Vec3 otherCentre =
                                        b.position + componentsB[other].offset;
                                    const float otherRadius =
                                        componentsB[other].radius - visibilityTolerance;
                                    if (otherRadius > 0.0f &&
                                        (pointB - otherCentre).lengthSquared() <
                                            otherRadius * otherRadius) {
                                        exposedB = false;
                                        break;
                                    }
                                }
                                if (!exposedB) continue;

                                const float penetration = radiusSum - distance;
                                if (penetration <= kMinimumContactOverlap) continue;
                                const Vec3 contactPoint = (pointA + pointB) * 0.5f;
                                const float normalizedOverlap =
                                    penetration / std::max(radiusSum, 1.0e-6f);
                                a.internal.strain = std::max(
                                    a.internal.strain, normalizedOverlap);
                                b.internal.strain = std::max(
                                    b.internal.strain, normalizedOverlap);

                                const std::uint32_t featureIndex =
                                    static_cast<std::uint32_t>(
                                        ca * kClumpComponentCount + cb + 1U);
                                candidatesForPair[candidateContactCount++] = Contact{
                                    i, j, normal, contactPoint - a.position,
                                    contactPoint - b.position, penetration,
                                    radiusSum, 1.0f, featureIndex
                                };
                            }
                        }

                        if (candidateContactCount == 0U) continue;
                        std::sort(
                            candidatesForPair.begin(),
                            candidatesForPair.begin() +
                                static_cast<std::ptrdiff_t>(candidateContactCount),
                            [](const Contact& lhs, const Contact& rhs) {
                                return lhs.penetration > rhs.penetration;
                            });

                        constexpr std::size_t maximumContactsPerPair = 4U;
                        std::array<Contact, maximumContactsPerPair> manifold{};
                        std::size_t manifoldCount = 0U;
                        const float minimumPatchSpacing =
                            0.22f * std::min(a.collisionRadius, b.collisionRadius);
                        const float minimumPatchSpacingSquared =
                            minimumPatchSpacing * minimumPatchSpacing;
                        for (std::size_t candidate = 0;
                             candidate < candidateContactCount &&
                                 manifoldCount < maximumContactsPerPair;
                             ++candidate) {
                            const Contact& proposed = candidatesForPair[candidate];
                            const Vec3 proposedPoint = a.position + proposed.armA;
                            bool duplicatePatch = false;
                            for (std::size_t accepted = 0; accepted < manifoldCount; ++accepted) {
                                const Vec3 existingPoint =
                                    a.position + manifold[accepted].armA;
                                if ((proposedPoint - existingPoint).lengthSquared() <
                                    minimumPatchSpacingSquared) {
                                    duplicatePatch = true;
                                    break;
                                }
                            }
                            if (!duplicatePatch) {
                                manifold[manifoldCount++] = proposed;
                            }
                        }

                        const float manifoldWeight =
                            1.0f / static_cast<float>(
                                std::max<std::size_t>(manifoldCount, 1U));
                        for (std::size_t contactIndex = 0;
                             contactIndex < manifoldCount; ++contactIndex) {
                            Contact contact = manifold[contactIndex];
                            contact.manifoldWeight = manifoldWeight;
                            const ContactKey key{
                                a.id, b.id, contact.featureIndex};
                            contactHistory_[key].lastSeenStep = contactStep_;
                            contacts.push_back(contact);
                        }
                    }
                }
            }
        }
    }

    diagnostics_.candidatePairs = candidates;
    diagnostics_.contactCount = contacts.size();
}

void BPSWorld::solveContacts(
    std::vector<Contact>& contacts, float dt,
    std::vector<Vec3>& forces, std::vector<Vec3>& torques) noexcept {
    for (const Contact& contact : contacts) {
        Particle& a = particles_[contact.a];
        Particle& b = particles_[contact.b];
        const Vec3 normal = contact.normal;
        const Vec3 armA = contact.armA;
        const Vec3 armB = contact.armB;
        const Vec3 velocityA = a.velocity + cross(a.angularVelocity, armA);
        const Vec3 velocityB = b.velocity + cross(b.angularVelocity, armB);
        const Vec3 relativeVelocity = velocityB - velocityA;
        const float normalSpeed = dot(relativeVelocity, normal);
        const Vec3 tangentialVelocity =
            relativeVelocity - normal * normalSpeed;

        const Vec3 normalLeverA = cross(armA, normal);
        const Vec3 normalLeverB = cross(armB, normal);
        const float inverseEffectiveMass =
            inverseMass(a) + inverseMass(b) +
            inverseInertia(a) * normalLeverA.lengthSquared() +
            inverseInertia(b) * normalLeverB.lengthSquared();
        const float effectiveMass = 1.0f /
            std::max(inverseEffectiveMass, 1.0e-9f);
        constexpr float referenceRadius = 0.21f;
        const float scaleA = std::pow(
            std::max(a.collisionRadius / referenceRadius, 0.01f), 3.0f);
        const float scaleB = std::pow(
            std::max(b.collisionRadius / referenceRadius, 0.01f), 3.0f);
        float normalStiffness = std::sqrt(
            std::max(a.material.normalStiffness * scaleA, 1.0f) *
            std::max(b.material.normalStiffness * scaleB, 1.0f));
        // The clump-pair stiffness is shared across its distinct exposed
        // contact patches. A wider manifold improves rotational support
        // without multiplying the pair's total normal/tangential stiffness.
        normalStiffness *= std::clamp(contact.manifoldWeight, 0.05f, 1.0f);
        // Explicit integration must resolve the contact natural frequency.
        // Cap stiffness against the pair's reduced mass and fixed timestep.
        const float stableStiffnessLimit =
            0.25f * effectiveMass / std::max(dt * dt, 1.0e-8f);
        normalStiffness = std::min(normalStiffness, stableStiffnessLimit);
        const float materialDamping = std::clamp(
            0.5f * (a.material.damping + b.material.damping), 0.0f, 0.95f);
        const float restitutionDamping = dampingRatioFromRestitution(
            0.5f * (a.material.restitution + b.material.restitution));
        const float dampingRatio = std::max(materialDamping, restitutionDamping);
        const float normalDamping = 2.0f * dampingRatio *
            std::sqrt(normalStiffness * effectiveMass);

        // Soft-sphere DEM normal law: elastic compression plus dashpot
        // damping. Unlike an impact-only impulse, this carries static load
        // even when the relative normal velocity is exactly zero.
        const float normalForceMagnitude = std::max(
            0.0f, normalStiffness * contact.penetration -
                normalDamping * normalSpeed);
        diagnostics_.totalNormalContactForce += normalForceMagnitude;
        diagnostics_.maximumNormalContactForce = std::max(
            diagnostics_.maximumNormalContactForce, normalForceMagnitude);
        const Vec3 normalForce = normal * normalForceMagnitude;

        // Each exposed lobe pair has its own persistent shear state. This
        // prevents one support point from inheriting another point's shear spring.
        const ContactKey key{a.id, b.id, contact.featureIndex};
        ContactHistory& history = contactHistory_[key];
        if (history.normal.lengthSquared() > 0.5f) {
            if (dot(history.normal, normal) < 0.5f) {
                history.tangentialDisplacement = {};
            } else {
                history.tangentialDisplacement -=
                    normal * dot(history.tangentialDisplacement, normal);
            }
        } else {
            history.tangentialDisplacement = {};
        }
        history.normal = normal;
        history.lastSeenStep = contactStep_;

        const float tangentialStiffness =
            normalStiffness * kTangentialStiffnessRatio;
        const float tangentialDampingRatio = 0.05f * dampingRatio;
        const float tangentialDamping = 2.0f * tangentialDampingRatio *
            std::sqrt(tangentialStiffness * effectiveMass);

        // Cundall-Strack tangential history: integrate relative slip at
        // the contact point, then keep the stored shear tangent to the normal.
        history.tangentialDisplacement += tangentialVelocity * dt;
        history.tangentialDisplacement -=
            normal * dot(history.tangentialDisplacement, normal);

        const Vec3 trialTangentialForce =
            -(history.tangentialDisplacement * tangentialStiffness +
              tangentialVelocity * tangentialDamping);
        const float trialForceMagnitude = trialTangentialForce.length();
        const float staticFriction = std::sqrt(
            std::max(a.material.staticFriction, 0.0f) *
            std::max(b.material.staticFriction, 0.0f));
        const float dynamicFriction = std::sqrt(
            effectiveFriction(a) * effectiveFriction(b));
        const float staticLimit = staticFriction * normalForceMagnitude;
        Vec3 tangentialForce = trialTangentialForce;

        // Coulomb return mapping: retain the elastic shear while sticking;
        // during slip, cap the force and reset history to the sliding state.
        if (trialForceMagnitude > staticLimit) {
            const float dynamicLimit = dynamicFriction * normalForceMagnitude;
            tangentialForce = trialForceMagnitude > 1.0e-8f
                ? trialTangentialForce * (dynamicLimit / trialForceMagnitude)
                : Vec3{};
            if (tangentialStiffness > 1.0e-6f) {
                history.tangentialDisplacement =
                    -(tangentialForce + tangentialVelocity * tangentialDamping) /
                    tangentialStiffness;
            }
        }

        const Vec3 totalForce = normalForce + tangentialForce;
        forces[contact.a] -= totalForce;
        forces[contact.b] += totalForce;
        // A non-spherical support point is offset from the particle centre.
        // Both normal and shear forces therefore generate a physical couple.
        const Vec3 pairTorqueA = cross(armA, -totalForce);
        const Vec3 pairTorqueB = cross(armB, totalForce);
        torques[contact.a] += pairTorqueA;
        torques[contact.b] += pairTorqueB;

        // Static/kinetic rolling resistance is solved from this pair's own
        // contact torques, never from the shared torque accumulators. This
        // preserves a bounded static rolling couple without making the result
        // depend on which unrelated contacts happened to be visited first.
        const Vec3 relativeAngular = b.angularVelocity - a.angularVelocity;
        const Vec3 rollingAngular = relativeAngular -
            normal * dot(relativeAngular, normal);
        const float inverseInertiaA = inverseInertia(a);
        const float inverseInertiaB = inverseInertia(b);
        const float inverseRelativeInertia = inverseInertiaA + inverseInertiaB;
        if (inverseRelativeInertia > 1.0e-9f && normalForceMagnitude > 0.0f) {
            const Vec3 pairAngularAcceleration =
                pairTorqueB * inverseInertiaB - pairTorqueA * inverseInertiaA;
            const Vec3 rollingAcceleration = pairAngularAcceleration -
                normal * dot(pairAngularAcceleration, normal);
            const Vec3 requiredRollingCouple =
                (rollingAngular / std::max(dt, 1.0e-8f) +
                 rollingAcceleration) / inverseRelativeInertia;

            const float rollingResistance = std::clamp(
                std::sqrt(std::max(a.material.rollingResistance, 0.0f) *
                          std::max(b.material.rollingResistance, 0.0f)),
                0.0f, 0.9f);
            const float rollingRadius = std::min(a.collisionRadius, b.collisionRadius);
            const float torqueLimit =
                rollingResistance * normalForceMagnitude * rollingRadius;
            const float requiredMagnitude = requiredRollingCouple.length();
            Vec3 rollingCouple = requiredRollingCouple;
            if (requiredMagnitude > torqueLimit && requiredMagnitude > 1.0e-8f) {
                rollingCouple *= torqueLimit / requiredMagnitude;
            }
            // Equal and opposite couple changes only relative roll.
            torques[contact.a] += rollingCouple;
            torques[contact.b] -= rollingCouple;
        }

        const float effectiveRadius =
            (0.25f * contact.contactRadiusSum * contact.contactRadiusSum) /
            std::max(contact.contactRadiusSum, 1.0e-6f);
        const float contactArea = kPi * effectiveRadius * effectiveRadius;
        const float stress = normalForceMagnitude / std::max(contactArea, 1.0e-8f);
        a.internal.contactStress = std::max(a.internal.contactStress, stress);
        b.internal.contactStress = std::max(b.internal.contactStress, stress);
        const float normalizedOverlap = contact.penetration /
            std::max(contact.contactRadiusSum, 1.0e-6f);
        a.internal.strain = std::max(a.internal.strain, normalizedOverlap);
        b.internal.strain = std::max(b.internal.strain, normalizedOverlap);
        const float dissipatedImpact = normalForceMagnitude *
            std::max(-normalSpeed, 0.0f) * dt;
        a.internal.impactEnergy += dissipatedImpact * 0.5f;
        b.internal.impactEnergy += dissipatedImpact * 0.5f;
    }
}

void BPSWorld::solveContactConstraints(
    std::vector<Contact>& contacts, float dt,
    bool warmStart, bool collectDiagnostics) noexcept {
    if (contacts.empty()) return;

    constexpr int solverIterations = 10;
    constexpr float restitutionVelocityThreshold = 0.5f;
    const float inverseDt = 1.0f / std::max(dt, 1.0e-8f);

    const auto applyImpulse = [](Particle& a, Particle& b,
                                 const Vec3& armA, const Vec3& armB,
                                 const Vec3& impulse) noexcept {
        const float inverseMassA = inverseMass(a);
        const float inverseMassB = inverseMass(b);
        const float inverseInertiaA = inverseInertia(a);
        const float inverseInertiaB = inverseInertia(b);
        a.velocity -= impulse * inverseMassA;
        b.velocity += impulse * inverseMassB;
        a.angularVelocity -= cross(armA, impulse) * inverseInertiaA;
        b.angularVelocity += cross(armB, impulse) * inverseInertiaB;
    };

    // Warm start each persistent contact with the previous frame's converged
    // impulses. A sudden normal flip invalidates the old friction frame.
    for (Contact& contact : contacts) {
        Particle& a = particles_[contact.a];
        Particle& b = particles_[contact.b];
        const ContactKey key{a.id, b.id, contact.featureIndex};
        ContactHistory& history = contactHistory_[key];

        if (warmStart) {
            if (history.normal.lengthSquared() > 0.5f &&
                dot(history.normal, contact.normal) > 0.65f) {
                contact.accumulatedNormalImpulse =
                    std::max(history.normalImpulse, 0.0f) * 0.85f;
                contact.accumulatedTangentialImpulse =
                    history.tangentialImpulse * 0.85f;
                contact.accumulatedTangentialImpulse -= contact.normal *
                    dot(contact.accumulatedTangentialImpulse, contact.normal);
                contact.accumulatedRollingImpulse =
                    history.rollingImpulse * 0.85f;
                contact.accumulatedRollingImpulse -= contact.normal *
                    dot(contact.accumulatedRollingImpulse, contact.normal);
            } else {
                contact.accumulatedNormalImpulse = 0.0f;
                contact.accumulatedTangentialImpulse = {};
                contact.accumulatedRollingImpulse = {};
            }
        }

        const float staticFriction = std::sqrt(
            std::max(a.material.staticFriction, 0.0f) *
            std::max(b.material.staticFriction, 0.0f));
        const float warmStartLimit =
            staticFriction * contact.accumulatedNormalImpulse;
        const float warmStartMagnitude =
            contact.accumulatedTangentialImpulse.length();
        if (warmStartMagnitude > warmStartLimit && warmStartMagnitude > 1.0e-8f) {
            contact.accumulatedTangentialImpulse *=
                warmStartLimit / warmStartMagnitude;
        }

        if (warmStart) {
            const Vec3 warmStartImpulse =
                contact.normal * contact.accumulatedNormalImpulse +
                contact.accumulatedTangentialImpulse;
            if (warmStartImpulse.lengthSquared() > 1.0e-12f) {
                applyImpulse(a, b, contact.armA, contact.armB, warmStartImpulse);
            }
            const float inverseInertiaA = inverseInertia(a);
            const float inverseInertiaB = inverseInertia(b);
            a.angularVelocity -=
                contact.accumulatedRollingImpulse * inverseInertiaA;
            b.angularVelocity +=
                contact.accumulatedRollingImpulse * inverseInertiaB;
        }
    }

    // Projected Gauss-Seidel solves all active contact constraints repeatedly.
    // Normal impulses cannot become attractive; tangential impulses remain
    // inside the static/dynamic Coulomb cone.
    for (int iteration = 0; iteration < solverIterations; ++iteration) {
        for (Contact& contact : contacts) {
            Particle& a = particles_[contact.a];
            Particle& b = particles_[contact.b];
            const Vec3 normal = contact.normal;
            const Vec3 armA = contact.armA;
            const Vec3 armB = contact.armB;
            const float inverseMassA = inverseMass(a);
            const float inverseMassB = inverseMass(b);
            const float inverseInertiaA = inverseInertia(a);
            const float inverseInertiaB = inverseInertia(b);

            Vec3 velocityA = a.velocity + cross(a.angularVelocity, armA);
            Vec3 velocityB = b.velocity + cross(b.angularVelocity, armB);
            Vec3 relativeVelocity = velocityB - velocityA;
            float normalSpeed = dot(relativeVelocity, normal);

            const Vec3 normalLeverA = cross(armA, normal);
            const Vec3 normalLeverB = cross(armB, normal);
            const float inverseNormalMass =
                inverseMassA + inverseMassB +
                inverseInertiaA * normalLeverA.lengthSquared() +
                inverseInertiaB * normalLeverB.lengthSquared();
            if (inverseNormalMass <= 1.0e-9f) continue;

            const float restitution = std::clamp(
                0.5f * (a.material.restitution + b.material.restitution),
                0.0f, 0.95f);
            const float bounceSpeed = normalSpeed < -restitutionVelocityThreshold
                ? -restitution * normalSpeed : 0.0f;
            // Split impulse: the physical velocity solve handles only impact
            // and non-attraction. Penetration is corrected in pose space later,
            // so a dense contact network cannot gain artificial expansion speed.
            const float targetNormalSpeed = bounceSpeed;

            const float normalImpulseDelta =
                (targetNormalSpeed - normalSpeed) / inverseNormalMass;
            const float previousNormalImpulse = contact.accumulatedNormalImpulse;
            contact.accumulatedNormalImpulse = std::max(
                previousNormalImpulse + normalImpulseDelta, 0.0f);
            const float appliedNormalImpulse =
                contact.accumulatedNormalImpulse - previousNormalImpulse;
            if (std::abs(appliedNormalImpulse) > 1.0e-10f) {
                applyImpulse(
                    a, b, armA, armB, normal * appliedNormalImpulse);
            }

            // Re-evaluate the contact velocity after the normal impulse.
            velocityA = a.velocity + cross(a.angularVelocity, armA);
            velocityB = b.velocity + cross(b.angularVelocity, armB);
            relativeVelocity = velocityB - velocityA;
            const float updatedNormalSpeed = dot(relativeVelocity, normal);
            const Vec3 tangentialVelocity =
                relativeVelocity - normal * updatedNormalSpeed;
            const float tangentialSpeed = tangentialVelocity.length();

            if (tangentialSpeed > 1.0e-7f &&
                contact.accumulatedNormalImpulse > 0.0f) {
                const Vec3 tangent = tangentialVelocity / tangentialSpeed;
                const Vec3 tangentLeverA = cross(armA, tangent);
                const Vec3 tangentLeverB = cross(armB, tangent);
                const float inverseTangentialMass =
                    inverseMassA + inverseMassB +
                    inverseInertiaA * tangentLeverA.lengthSquared() +
                    inverseInertiaB * tangentLeverB.lengthSquared();
                if (inverseTangentialMass > 1.0e-9f) {
                    const Vec3 impulseDelta =
                        tangent * (-tangentialSpeed / inverseTangentialMass);
                    Vec3 candidateImpulse =
                        contact.accumulatedTangentialImpulse + impulseDelta;
                    candidateImpulse -= normal * dot(candidateImpulse, normal);

                    const float staticFriction = std::sqrt(
                        std::max(a.material.staticFriction, 0.0f) *
                        std::max(b.material.staticFriction, 0.0f));
                    const float dynamicFriction = std::sqrt(
                        effectiveFriction(a) * effectiveFriction(b));
                    const float staticLimit =
                        staticFriction * contact.accumulatedNormalImpulse;
                    const float candidateMagnitude = candidateImpulse.length();
                    if (candidateMagnitude > staticLimit) {
                        const float dynamicLimit =
                            dynamicFriction * contact.accumulatedNormalImpulse;
                        if (candidateMagnitude > 1.0e-8f) {
                            candidateImpulse *= dynamicLimit / candidateMagnitude;
                        } else {
                            candidateImpulse = {};
                        }
                    }

                    const Vec3 appliedTangentialImpulse =
                        candidateImpulse - contact.accumulatedTangentialImpulse;
                    contact.accumulatedTangentialImpulse = candidateImpulse;
                    if (appliedTangentialImpulse.lengthSquared() > 1.0e-12f) {
                        applyImpulse(
                            a, b, armA, armB, appliedTangentialImpulse);
                    }
                }
            }

            // Couple rolling resistance to the shear solve. Applying this
            // torque only once after the friction solve reintroduced slip;
            // alternating the two projections lets the manifold converge.
            const float inverseRelativeInertia = inverseInertiaA + inverseInertiaB;
            if (inverseRelativeInertia > 1.0e-9f &&
                contact.accumulatedNormalImpulse > 0.0f) {
                const Vec3 relativeAngular = b.angularVelocity - a.angularVelocity;
                const Vec3 rollingAngular = relativeAngular -
                    normal * dot(relativeAngular, normal);
                const float rollingSpeed = rollingAngular.length();
                if (rollingSpeed > 1.0e-8f) {
                    const float rollingResistance = std::clamp(
                        std::sqrt(std::max(a.material.rollingResistance, 0.0f) *
                                  std::max(b.material.rollingResistance, 0.0f)),
                        0.0f, 0.9f);
                    const float rollingRadius =
                        std::min(a.collisionRadius, b.collisionRadius);
                    const float maximumRollingImpulse =
                        rollingResistance *
                        contact.accumulatedNormalImpulse * rollingRadius;
                    const Vec3 requiredImpulseDelta =
                        -rollingAngular / inverseRelativeInertia;
                    Vec3 targetRollingImpulse =
                        contact.accumulatedRollingImpulse + requiredImpulseDelta;
                    const float targetMagnitude = targetRollingImpulse.length();
                    if (targetMagnitude > maximumRollingImpulse &&
                        targetMagnitude > 1.0e-8f) {
                        targetRollingImpulse *=
                            maximumRollingImpulse / targetMagnitude;
                    }
                    const Vec3 appliedRollingImpulse =
                        targetRollingImpulse - contact.accumulatedRollingImpulse;
                    contact.accumulatedRollingImpulse = targetRollingImpulse;
                    a.angularVelocity -= appliedRollingImpulse * inverseInertiaA;
                    b.angularVelocity += appliedRollingImpulse * inverseInertiaB;
                }
            }
        }
    }

    for (Contact& contact : contacts) {
        Particle& a = particles_[contact.a];
        Particle& b = particles_[contact.b];
        const ContactKey key{a.id, b.id, contact.featureIndex};
        ContactHistory& history = contactHistory_[key];
        history.normal = contact.normal;
        history.normalImpulse = contact.accumulatedNormalImpulse;
        history.tangentialImpulse = contact.accumulatedTangentialImpulse;
        history.rollingImpulse = contact.accumulatedRollingImpulse;
        history.lastSeenStep = contactStep_;

        const float equivalentNormalForce =
            contact.accumulatedNormalImpulse * inverseDt;
        if (collectDiagnostics) {
            diagnostics_.totalNormalContactForce += equivalentNormalForce;
            diagnostics_.maximumNormalContactForce = std::max(
                diagnostics_.maximumNormalContactForce, equivalentNormalForce);
        }
        const float effectiveRadius =
            0.25f * contact.contactRadiusSum;
        const float contactArea = kPi * effectiveRadius * effectiveRadius;
        const float stress = equivalentNormalForce /
            std::max(contactArea, 1.0e-8f);
        a.internal.contactStress = std::max(a.internal.contactStress, stress);
        b.internal.contactStress = std::max(b.internal.contactStress, stress);
    }
}

void BPSWorld::solveEnvironmentContactConstraints(
    float dt, bool warmStart, bool collectDiagnostics) noexcept {
    struct PlaneContact final {
        std::size_t particleIndex = 0U;
        std::uint32_t planeIndex = 0U;
        std::uint32_t featureIndex = 0U;
        Vec3 normal{};
        Vec3 arm{};
        float penetration = 0.0f;
        float accumulatedNormalImpulse = 0.0f;
        Vec3 accumulatedTangentialImpulse{};
    };

    std::vector<PlaneContact> contacts;
    contacts.reserve(particles_.size() * 2U);
    for (std::size_t particleIndex = 0;
         particleIndex < particles_.size(); ++particleIndex) {
        const Particle& particle = particles_[particleIndex];
        if (!isLeaf(particle)) continue;
        const auto components = clumpComponents(particle);

        for (std::size_t planeIndex = 0;
             planeIndex < environmentPlanes_.size(); ++planeIndex) {
            const CollisionPlane& plane = environmentPlanes_[planeIndex];
            for (std::size_t componentIndex = 0;
                 componentIndex < components.size(); ++componentIndex) {
                const ClumpComponent& component = components[componentIndex];
                const Vec3 componentCenter = particle.position + component.offset;
                const float signedDistance =
                    dot(componentCenter - plane.point, plane.normal);
                const float penetration = component.radius - signedDistance;
                if (penetration <= kMinimumContactOverlap) continue;

                const std::uint32_t featureIndex =
                    static_cast<std::uint32_t>(
                        planeIndex * kClumpComponentCount + componentIndex + 1U);
                contacts.push_back(PlaneContact{
                    particleIndex,
                    static_cast<std::uint32_t>(planeIndex),
                    featureIndex,
                    plane.normal,
                    component.offset - plane.normal * component.radius,
                    penetration,
                    0.0f,
                    {}
                });
            }
        }
    }

    if (contacts.empty()) return;
    constexpr int solverIterations = 10;
    constexpr float restitutionVelocityThreshold = 0.5f;
    const float inverseDt = 1.0f / std::max(dt, 1.0e-8f);

    // Warm-start each lobe/plane feature from its own persistent support state.
    for (PlaneContact& contact : contacts) {
        Particle& particle = particles_[contact.particleIndex];
        const CollisionPlane& plane = environmentPlanes_[contact.planeIndex];
        const ContactKey key{particle.id, 0U, contact.featureIndex};
        ContactHistory& history = contactHistory_[key];

        if (warmStart) {
            if (history.normal.lengthSquared() > 0.5f &&
                dot(history.normal, contact.normal) > 0.65f) {
                contact.accumulatedNormalImpulse =
                    std::max(history.normalImpulse, 0.0f) * 0.85f;
                contact.accumulatedTangentialImpulse =
                    history.tangentialImpulse * 0.85f;
                contact.accumulatedTangentialImpulse -= contact.normal *
                    dot(contact.accumulatedTangentialImpulse, contact.normal);
            } else {
                contact.accumulatedNormalImpulse = 0.0f;
                contact.accumulatedTangentialImpulse = {};
            }
        }

        const float staticLimit =
            std::sqrt(std::max(particle.material.staticFriction, 0.0f) *
                      std::max(plane.staticFriction, 0.0f)) *
            contact.accumulatedNormalImpulse;
        const float tangentMagnitude = contact.accumulatedTangentialImpulse.length();
        if (tangentMagnitude > staticLimit && tangentMagnitude > 1.0e-8f) {
            contact.accumulatedTangentialImpulse *= staticLimit / tangentMagnitude;
        }

        if (warmStart) {
            const Vec3 impulse =
                contact.normal * contact.accumulatedNormalImpulse +
                contact.accumulatedTangentialImpulse;
            particle.velocity += impulse * inverseMass(particle);
            particle.angularVelocity +=
                cross(contact.arm, impulse) * inverseInertia(particle);
        }
    }

    // All ground lobe contacts are solved together as unilateral constraints.
    // Rolling and tangential friction are alternated inside the same iterative
    // solve: applying rolling resistance after the friction solve reintroduced
    // contact-point slip and made an otherwise supported grain creep downhill.
    const std::size_t planeStateCount =
        particles_.size() * environmentPlanes_.size();
    std::vector<Vec3> accumulatedRollingImpulse(planeStateCount);
    std::vector<float> manifoldNormalImpulse(planeStateCount, 0.0f);

    for (int iteration = 0; iteration < solverIterations; ++iteration) {
        std::fill(manifoldNormalImpulse.begin(), manifoldNormalImpulse.end(), 0.0f);
        for (const PlaneContact& contact : contacts) {
            const std::size_t stateIndex =
                contact.particleIndex * environmentPlanes_.size() + contact.planeIndex;
            manifoldNormalImpulse[stateIndex] += contact.accumulatedNormalImpulse;
        }

        // Project the whole support manifold's rolling impulse into its
        // Coulomb-like rolling-resistance bound before re-solving shear slip.
        for (std::size_t particleIndex = 0;
             particleIndex < particles_.size(); ++particleIndex) {
            Particle& particle = particles_[particleIndex];
            if (!isLeaf(particle)) continue;
            const float inverseInertiaValue = inverseInertia(particle);
            if (inverseInertiaValue <= 1.0e-9f) continue;

            for (std::size_t planeIndex = 0;
                 planeIndex < environmentPlanes_.size(); ++planeIndex) {
                const std::size_t stateIndex =
                    particleIndex * environmentPlanes_.size() + planeIndex;
                const float normalImpulse = manifoldNormalImpulse[stateIndex];
                if (normalImpulse <= 0.0f) continue;

                const CollisionPlane& plane = environmentPlanes_[planeIndex];
                const Vec3 normal = plane.normal;
                const Vec3 rollingAngular = particle.angularVelocity -
                    normal * dot(particle.angularVelocity, normal);
                const float rollingSpeed = rollingAngular.length();
                if (rollingSpeed <= 1.0e-8f) continue;

                const float rollingResistance = std::clamp(
                    particle.material.rollingResistance, 0.0f, 0.8f);
                const float maximumRollingImpulse =
                    rollingResistance * normalImpulse * particle.collisionRadius;
                // Include the already-applied rolling impulse when computing
                // the new total target. Omitting it makes repeated projections
                // over-correct and can inject angular energy into the grain.
                const Vec3 requiredImpulseDelta =
                    -rollingAngular / inverseInertiaValue;
                Vec3 targetImpulse =
                    accumulatedRollingImpulse[stateIndex] + requiredImpulseDelta;
                const float targetMagnitude = targetImpulse.length();
                if (targetMagnitude > maximumRollingImpulse &&
                    targetMagnitude > 1.0e-8f) {
                    targetImpulse *= maximumRollingImpulse / targetMagnitude;
                }

                const Vec3 impulseDelta =
                    targetImpulse - accumulatedRollingImpulse[stateIndex];
                accumulatedRollingImpulse[stateIndex] = targetImpulse;
                particle.angularVelocity += impulseDelta * inverseInertiaValue;
            }
        }

        for (PlaneContact& contact : contacts) {
            Particle& particle = particles_[contact.particleIndex];
            const CollisionPlane& plane = environmentPlanes_[contact.planeIndex];
            const Vec3 normal = contact.normal;
            const Vec3 arm = contact.arm;
            const float inverseMassValue = inverseMass(particle);
            const float inverseInertiaValue = inverseInertia(particle);

            const Vec3 contactVelocity =
                particle.velocity + cross(particle.angularVelocity, arm);
            const float normalSpeed = dot(contactVelocity, normal);
            const Vec3 normalLever = cross(arm, normal);
            const float inverseNormalMass =
                inverseMassValue +
                inverseInertiaValue * normalLever.lengthSquared();
            if (inverseNormalMass <= 1.0e-9f) continue;

            const float restitution = std::clamp(
                0.5f * (particle.material.restitution + plane.restitution),
                0.0f, 0.95f);
            const float bounceSpeed = normalSpeed < -restitutionVelocityThreshold
                ? -restitution * normalSpeed : 0.0f;
            const float normalImpulseDelta =
                (bounceSpeed - normalSpeed) / inverseNormalMass;
            const float previousNormalImpulse = contact.accumulatedNormalImpulse;
            contact.accumulatedNormalImpulse = std::max(
                previousNormalImpulse + normalImpulseDelta, 0.0f);
            const float appliedNormalImpulse =
                contact.accumulatedNormalImpulse - previousNormalImpulse;
            if (std::abs(appliedNormalImpulse) > 1.0e-10f) {
                const Vec3 impulse = normal * appliedNormalImpulse;
                particle.velocity += impulse * inverseMassValue;
                particle.angularVelocity +=
                    cross(arm, impulse) * inverseInertiaValue;
            }

            const Vec3 updatedVelocity =
                particle.velocity + cross(particle.angularVelocity, arm);
            const float updatedNormalSpeed = dot(updatedVelocity, normal);
            const Vec3 tangentialVelocity =
                updatedVelocity - normal * updatedNormalSpeed;
            const float tangentialSpeed = tangentialVelocity.length();
            if (tangentialSpeed <= 1.0e-7f ||
                contact.accumulatedNormalImpulse <= 0.0f) {
                continue;
            }

            const Vec3 tangent = tangentialVelocity / tangentialSpeed;
            const Vec3 tangentLever = cross(arm, tangent);
            const float inverseTangentialMass =
                inverseMassValue +
                inverseInertiaValue * tangentLever.lengthSquared();
            if (inverseTangentialMass <= 1.0e-9f) continue;

            const Vec3 impulseDelta =
                tangent * (-tangentialSpeed / inverseTangentialMass);
            Vec3 candidateImpulse =
                contact.accumulatedTangentialImpulse + impulseDelta;
            candidateImpulse -= normal * dot(candidateImpulse, normal);

            const float staticFriction = std::sqrt(
                std::max(particle.material.staticFriction, 0.0f) *
                std::max(plane.staticFriction, 0.0f));
            const float dynamicFriction = std::sqrt(
                effectiveFriction(particle) *
                std::max(plane.dynamicFriction, 0.0f));
            const float staticLimit =
                staticFriction * contact.accumulatedNormalImpulse;
            const float candidateMagnitude = candidateImpulse.length();
            if (candidateMagnitude > staticLimit) {
                const float dynamicLimit =
                    dynamicFriction * contact.accumulatedNormalImpulse;
                if (candidateMagnitude > 1.0e-8f) {
                    candidateImpulse *= dynamicLimit / candidateMagnitude;
                } else {
                    candidateImpulse = {};
                }
            }

            const Vec3 appliedTangentialImpulse =
                candidateImpulse - contact.accumulatedTangentialImpulse;
            contact.accumulatedTangentialImpulse = candidateImpulse;
            if (appliedTangentialImpulse.lengthSquared() > 1.0e-12f) {
                particle.velocity +=
                    appliedTangentialImpulse * inverseMassValue;
                particle.angularVelocity +=
                    cross(arm, appliedTangentialImpulse) * inverseInertiaValue;
            }
        }
    }

    for (const PlaneContact& contact : contacts) {
        Particle& particle = particles_[contact.particleIndex];
        const ContactKey key{
            particle.id, 0U, contact.featureIndex};
        ContactHistory& history = contactHistory_[key];
        history.normal = contact.normal;
        history.normalImpulse = contact.accumulatedNormalImpulse;
        history.tangentialImpulse = contact.accumulatedTangentialImpulse;
        history.lastSeenStep = contactStep_;

        if (collectDiagnostics) {
            const float equivalentNormalForce =
                contact.accumulatedNormalImpulse * inverseDt;
            diagnostics_.totalNormalContactForce += equivalentNormalForce;
            diagnostics_.maximumNormalContactForce = std::max(
                diagnostics_.maximumNormalContactForce, equivalentNormalForce);
            diagnostics_.totalTangentialContactForce +=
                history.tangentialImpulse.length() * inverseDt;
            ++diagnostics_.contactCount;
        }
    }
}

void BPSWorld::correctEnvironmentPenetrations() noexcept {
    constexpr float penetrationSlop = 0.0015f;
    // A plane is a unilateral geometric boundary: remove the full residual
    // penetration (within a bounded recovery distance) without adding velocity.
    constexpr float maximumCorrection = 0.10f;

    for (Particle& particle : particles_) {
        if (!isLeaf(particle)) continue;
        const auto components = clumpComponents(particle);
        for (const CollisionPlane& plane : environmentPlanes_) {
            float maximumPenetration = 0.0f;
            for (const ClumpComponent& component : components) {
                const Vec3 componentCenter = particle.position + component.offset;
                const float signedDistance =
                    dot(componentCenter - plane.point, plane.normal);
                maximumPenetration = std::max(
                    maximumPenetration, component.radius - signedDistance);
            }
            const float correction = std::clamp(
                maximumPenetration - penetrationSlop,
                0.0f, maximumCorrection);
            particle.position += plane.normal * correction;
        }
    }
}

void BPSWorld::solveEnvironmentContacts(
    float dt, std::vector<Vec3>& forces, std::vector<Vec3>& torques) noexcept {
    constexpr float referenceRadius = 0.21f;
    for (std::size_t particleIndex = 0; particleIndex < particles_.size(); ++particleIndex) {
        Particle& particle = particles_[particleIndex];
        if (!isLeaf(particle)) continue;

        const auto components = clumpComponents(particle);
        const float materialDamping = std::clamp(
            particle.material.damping, 0.0f, 0.95f);
        const Vec3 baseForceBeforePlanes = forces[particleIndex];
        Vec3 accumulatedPlaneTorque{};
        float accumulatedRollingLimit = 0.0f;

        // The clump may have several geometric lobes touching one plane at
        // once. They form one support manifold for the same grain, not several
        // independent full-stiffness springs. Count active supports first and
        // share the particle's total normal stiffness across them.
        std::size_t activePlaneContacts = 0U;
        for (const CollisionPlane& plane : environmentPlanes_) {
            for (const ClumpComponent& component : components) {
                const Vec3 componentCenter = particle.position + component.offset;
                const float signedDistance =
                    dot(componentCenter - plane.point, plane.normal);
                if (component.radius - signedDistance > kMinimumContactOverlap) {
                    ++activePlaneContacts;
                }
            }
        }
        const float supportManifoldWeight =
            1.0f / static_cast<float>(std::max<std::size_t>(activePlaneContacts, 1U));

        for (std::size_t planeIndex = 0;
             planeIndex < environmentPlanes_.size(); ++planeIndex) {
            const CollisionPlane& plane = environmentPlanes_[planeIndex];
            const float dampingRatio = std::max(
                materialDamping, dampingRatioFromRestitution(plane.restitution));
            const Vec3 normal = plane.normal;

            for (std::size_t componentIndex = 0;
                 componentIndex < kClumpComponentCount; ++componentIndex) {
                const ClumpComponent& component = components[componentIndex];
                const Vec3 componentCenter = particle.position + component.offset;
                const float signedDistance = dot(componentCenter - plane.point, normal);
                const float penetration = component.radius - signedDistance;
                if (penetration <= kMinimumContactOverlap) continue;

                const Vec3 arm = component.offset - normal * component.radius;
                const Vec3 contactVelocity =
                    particle.velocity + cross(particle.angularVelocity, arm);
                const float normalSpeed = dot(contactVelocity, normal);
                const Vec3 normalLever = cross(arm, normal);
                const float inverseContactMass =
                    inverseMass(particle) +
                    inverseInertia(particle) * normalLever.lengthSquared();
                const float effectiveMass = 1.0f /
                    std::max(inverseContactMass, 1.0e-9f);
                // Contact stiffness scales with the complete coarse
                // representative, not the small geometric lobes used to form
                // its irregular surface.
                const float stiffnessScale = std::pow(
                    std::max(particle.collisionRadius / referenceRadius, 0.01f), 3.0f);
                float stiffness = std::max(
                    particle.material.normalStiffness * stiffnessScale * 1.8f, 1.0f);
                stiffness *= supportManifoldWeight;
                const float stableStiffnessLimit =
                    0.25f * effectiveMass / std::max(dt * dt, 1.0e-8f);
                stiffness = std::min(stiffness, stableStiffnessLimit);
                const float normalDamping = 2.0f * dampingRatio *
                    std::sqrt(stiffness * effectiveMass);
                const float normalForceMagnitude = std::max(
                    0.0f, stiffness * penetration - normalDamping * normalSpeed);
                if (normalForceMagnitude <= 0.0f) continue;

                diagnostics_.totalNormalContactForce += normalForceMagnitude;
                diagnostics_.maximumNormalContactForce = std::max(
                    diagnostics_.maximumNormalContactForce, normalForceMagnitude);

                const Vec3 tangentialVelocity =
                    contactVelocity - normal * normalSpeed;
                const std::uint32_t featureIndex =
                    static_cast<std::uint32_t>(
                        planeIndex * kClumpComponentCount + componentIndex + 1U);
                const ContactKey key{particle.id, 0U, featureIndex};
                ContactHistory& history = contactHistory_[key];
                if (history.normal.lengthSquared() > 0.5f &&
                    dot(history.normal, normal) < 0.5f) {
                    history.tangentialDisplacement = {};
                } else {
                    history.tangentialDisplacement -=
                        normal * dot(history.tangentialDisplacement, normal);
                }
                history.normal = normal;
                history.lastSeenStep = contactStep_;

                const float tangentialStiffness =
                    stiffness * kTangentialStiffnessRatio;
                const float tangentialDampingRatio = 0.05f * dampingRatio;
                const float tangentialDamping = 2.0f * tangentialDampingRatio *
                    std::sqrt(tangentialStiffness * effectiveMass);

                // A rigid clump contacts the plane at its actual component
                // support point, so its support polygon and torque are geometric.
                const float inverseParticleMass = inverseMass(particle);
                const Vec3 centerAcceleration =
                    baseForceBeforePlanes * inverseParticleMass;
                const Vec3 tangentialAcceleration = centerAcceleration -
                    normal * dot(centerAcceleration, normal);
                const Vec3 requiredTangentialForce = inverseParticleMass > 1.0e-9f
                    ? -(tangentialVelocity / std::max(dt, 1.0e-8f) +
                        tangentialAcceleration) / inverseParticleMass
                    : Vec3{};
                const float requiredForceMagnitude = requiredTangentialForce.length();
                const float staticFriction = std::sqrt(
                    std::max(particle.material.staticFriction, 0.0f) *
                    std::max(plane.staticFriction, 0.0f));
                const float dynamicFriction = std::sqrt(
                    effectiveFriction(particle) *
                    std::max(plane.dynamicFriction, 0.0f));
                const float staticLimit = staticFriction * normalForceMagnitude;
                Vec3 tangentialForce = requiredTangentialForce;
                if (requiredForceMagnitude > staticLimit) {
                    const float dynamicLimit = dynamicFriction * normalForceMagnitude;
                    tangentialForce = requiredForceMagnitude > 1.0e-8f
                        ? requiredTangentialForce *
                            (dynamicLimit / requiredForceMagnitude)
                        : Vec3{};
                }

                if (tangentialStiffness > 1.0e-6f) {
                    history.tangentialDisplacement =
                        -(tangentialForce + tangentialVelocity * tangentialDamping) /
                        tangentialStiffness;
                }

                const Vec3 totalForce = normal * normalForceMagnitude + tangentialForce;
                forces[particleIndex] += totalForce;

                // The normal support force also acts at the actual clump
                // component point and therefore contributes a shape torque.
                const Vec3 contactTorque = cross(arm, totalForce);
                accumulatedPlaneTorque += contactTorque;
                const float rollingResistance = std::clamp(
                    particle.material.rollingResistance, 0.0f, 0.8f);
                accumulatedRollingLimit += rollingResistance *
                    normalForceMagnitude * particle.collisionRadius;

                const float contactArea = kPi * component.radius * component.radius;
                particle.internal.contactStress = std::max(
                    particle.internal.contactStress,
                    normalForceMagnitude / std::max(contactArea, 1.0e-8f));
                particle.internal.impactEnergy += normalForceMagnitude *
                    std::max(-normalSpeed, 0.0f) * dt;
                ++diagnostics_.contactCount;
            }
        }

        // Treat all ground lobes as one support manifold. The previous loop
        // tried to cancel the already accumulated torque once per lobe, making
        // the static rolling response depend on lobe iteration order.
        const Vec3 requiredRollingTorque =
            -(torques[particleIndex] + accumulatedPlaneTorque);
        const float requiredMagnitude = requiredRollingTorque.length();
        Vec3 rollingTorque = requiredRollingTorque;
        if (requiredMagnitude > accumulatedRollingLimit &&
            requiredMagnitude > 1.0e-8f) {
            rollingTorque *= accumulatedRollingLimit / requiredMagnitude;
        }
        torques[particleIndex] += accumulatedPlaneTorque + rollingTorque;
    }
}

void BPSWorld::stepFixed(float dt) noexcept {
    const auto start = std::chrono::steady_clock::now();
    ++contactStep_;

    diagnostics_.contactCount = 0;
    diagnostics_.totalNormalContactForce = 0.0f;
    diagnostics_.maximumNormalContactForce = 0.0f;
    diagnostics_.totalTangentialContactForce = 0.0f;
    forceScratch_.assign(particles_.size(), Vec3{});
    torqueScratch_.assign(particles_.size(), Vec3{});
    for (std::size_t i = 0; i < particles_.size(); ++i) {
        Particle& particle = particles_[i];
        if (!isLeaf(particle)) continue;
        particle.acceleration = settings_.gravity;
        forceScratch_[i] = settings_.gravity * particle.mass;
    }

    std::vector<Contact> contacts;
    contacts.reserve(particles_.size() * 4U);
    buildContacts(contacts);

    // Apply external acceleration first. Both ground and grain-to-grain
    // contacts are then solved as unilateral impulse constraints, rather than
    // mixing a spring-based floor with an impulse-based grain network.
    for (std::size_t i = 0; i < particles_.size(); ++i) {
        Particle& particle = particles_[i];
        if (!isLeaf(particle)) continue;
        particle.acceleration = settings_.gravity;
        particle.velocity += settings_.gravity * dt;
    }

    solveEnvironmentContactConstraints(dt, true, true);
    solveContactConstraints(contacts, dt, true, true);

    // Advance poses only after the contact impulses have converged.
    for (std::size_t i = 0; i < particles_.size(); ++i) {
        Particle& particle = particles_[i];
        if (!isLeaf(particle)) continue;
        particle.position += particle.velocity * dt;
        applyWorldOrientationDelta(particle, particle.angularVelocity * dt);
    }

    // Split positional constraint projection. Rebuild the actual lobe geometry
    // on every pass, then solve the current penetration at the current contact
    // arms. This corrects translation and rocking without injecting kinetic
    // energy or relying on stale pre-integration overlap measurements.
    constexpr int positionSolverIterations = 5;
    constexpr float positionSlop = 0.0015f;
    constexpr float positionCorrectionFactor = 0.32f;
    constexpr float maximumAngularCorrection = 0.12f;
    std::vector<std::array<ClumpComponent, kClumpComponentCount>> positionComponents(
        particles_.size());

    for (int iteration = 0; iteration < positionSolverIterations; ++iteration) {
        std::vector<Vec3> accumulatedRotationCorrections(particles_.size());
        for (std::size_t i = 0; i < particles_.size(); ++i) {
            if (isLeaf(particles_[i])) {
                positionComponents[i] = clumpComponents(particles_[i]);
            }
        }

        for (const Contact& contact : contacts) {
            Particle& a = particles_[contact.a];
            Particle& b = particles_[contact.b];
            if (!isLeaf(a) || !isLeaf(b) || contact.featureIndex == 0U) continue;

            const std::uint32_t encodedFeature = contact.featureIndex - 1U;
            const std::size_t componentAIndex =
                static_cast<std::size_t>(encodedFeature / kClumpComponentCount);
            const std::size_t componentBIndex =
                static_cast<std::size_t>(encodedFeature % kClumpComponentCount);
            if (componentAIndex >= kClumpComponentCount ||
                componentBIndex >= kClumpComponentCount) continue;

            const ClumpComponent& componentA =
                positionComponents[contact.a][componentAIndex];
            const ClumpComponent& componentB =
                positionComponents[contact.b][componentBIndex];
            const Vec3 centerA = a.position + componentA.offset;
            const Vec3 centerB = b.position + componentB.offset;
            const Vec3 delta = centerB - centerA;
            const float distanceSquared = delta.lengthSquared();
            const float distance = std::sqrt(std::max(distanceSquared, 1.0e-12f));
            const Vec3 normal = distance > 1.0e-6f
                ? delta / distance : contact.normal;
            const float penetration =
                componentA.radius + componentB.radius - distance;
            if (penetration <= positionSlop) continue;

            const Vec3 pointA = centerA + normal * componentA.radius;
            const Vec3 pointB = centerB - normal * componentB.radius;
            const Vec3 contactPoint = (pointA + pointB) * 0.5f;
            const Vec3 armA = contactPoint - a.position;
            const Vec3 armB = contactPoint - b.position;
            const float inverseMassA = inverseMass(a);
            const float inverseMassB = inverseMass(b);
            const float inverseInertiaA = inverseInertia(a);
            const float inverseInertiaB = inverseInertia(b);

            const Vec3 normalLeverA = cross(armA, normal);
            const Vec3 normalLeverB = cross(armB, normal);
            const float inverseEffectiveMass =
                inverseMassA + inverseMassB +
                inverseInertiaA * normalLeverA.lengthSquared() +
                inverseInertiaB * normalLeverB.lengthSquared();
            if (inverseEffectiveMass <= 1.0e-9f) continue;

            const float lambda =
                positionCorrectionFactor * contact.manifoldWeight *
                (penetration - positionSlop) / inverseEffectiveMass;
            const Vec3 translation = normal * lambda;
            a.position -= translation * inverseMassA;
            b.position += translation * inverseMassB;

            Vec3 angularCorrectionA =
                -cross(armA, normal) * (lambda * inverseInertiaA);
            Vec3 angularCorrectionB =
                cross(armB, normal) * (lambda * inverseInertiaB);
            const float angularMagnitudeA = angularCorrectionA.length();
            const float angularMagnitudeB = angularCorrectionB.length();
            if (angularMagnitudeA > maximumAngularCorrection) {
                angularCorrectionA *= maximumAngularCorrection / angularMagnitudeA;
            }
            if (angularMagnitudeB > maximumAngularCorrection) {
                angularCorrectionB *= maximumAngularCorrection / angularMagnitudeB;
            }
            accumulatedRotationCorrections[contact.a] += angularCorrectionA;
            accumulatedRotationCorrections[contact.b] += angularCorrectionB;
        }

        // All constraints in this pass used one consistent orientation snapshot.
        // Apply the accumulated angular correction only after the pass; the next
        // pass rebuilds each clump's lobe cache from the updated orientation.
        for (std::size_t i = 0; i < particles_.size(); ++i) {
            Particle& particle = particles_[i];
            if (!isLeaf(particle)) continue;
            Vec3 correction = accumulatedRotationCorrections[i];
            const float magnitude = correction.length();
            if (magnitude > maximumAngularCorrection && magnitude > 1.0e-8f) {
                correction *= maximumAngularCorrection / magnitude;
            }
            applyWorldOrientationDelta(particle, correction);
        }
    }

    correctEnvironmentPenetrations();
    updateParticleStates(dt);
    updateDust(dt);
    evaluateAdaptiveResolution();

    // Tangential spring history is valid only while a contact remains closed.
    // Remove stale entries immediately, preventing old friction forces from
    // reappearing if two bodies meet again much later.
    for (auto it = contactHistory_.begin(); it != contactHistory_.end();) {
        if (it->second.lastSeenStep != contactStep_) {
            it = contactHistory_.erase(it);
        } else {
            ++it;
        }
    }

    ++diagnostics_.fixedSteps;
    const auto elapsed = std::chrono::steady_clock::now() - start;
    diagnostics_.simulationMilliseconds =
        std::chrono::duration<float, std::milli>(elapsed).count();
}

void BPSWorld::updateParticleStates(float dt) noexcept {
    for (Particle& particle : particles_) {
        if (!isLeaf(particle)) continue;

        particle.internal.contactStress *= std::exp(-1.6f * dt);
        particle.internal.impactEnergy *= std::exp(-1.1f * dt);
        particle.internal.strain *= std::exp(-0.45f * dt);
        particle.internal.deformation = std::max(
            particle.internal.deformation * std::exp(-0.2f * dt),
            particle.internal.strain);

        const float linearSpeed = particle.velocity.length();
        const float angularSpeed = particle.angularVelocity.length();
        if (linearSpeed < settings_.sleepLinearSpeed &&
            angularSpeed < settings_.sleepAngularSpeed &&
            particle.internal.strain < 0.08f &&
            particle.internal.impactEnergy < 0.02f) {
            particle.internal.stableTime += dt;
        } else {
            particle.internal.stableTime = 0.0f;
        }

        // Granular bodies remain dynamic: setting them to Sleeping would remove
        // their weight and break force transmission through the contact network.
        particle.state = ParticleState::Active;
    }
}

void BPSWorld::evaluateAdaptiveResolution() noexcept {
    std::vector<ParticleId> branchRequests;
    branchRequests.reserve(32U);
    for (const Particle& particle : particles_) {
        if (isLeaf(particle) && particle.internal.branchRequested) {
            branchRequests.push_back(particle.id);
        }
    }

    // Tool hits can touch several coarse representatives at once. Refine a
    // small local budget per fixed step to avoid a sudden hierarchy explosion
    // and keep interactive frame cost predictable.
    constexpr std::size_t maximumBranchesPerStep = 8U;
    std::size_t branchesThisStep = 0U;
    for (const ParticleId id : branchRequests) {
        if (branchesThisStep >= maximumBranchesPerStep) break;
        Particle* particle = findParticle(id);
        if (particle == nullptr || !isLeaf(*particle)) continue;
        particle->internal.branchRequested = false;
        if (branchParticle(id)) ++branchesThisStep;
    }
    mergeEligibleFamilies();
}

bool BPSWorld::branchParticle(ParticleId parentId) {
    Particle* parent = findParticle(parentId);
    if (parent == nullptr || !isLeaf(*parent) ||
        parent->level >= settings_.maximumLevel ||
        parent->collisionRadius < 0.025f ||
        activeParticleCount() + kBranchFactor - 1U >
            settings_.maximumActiveParticles) return false;

    const Particle snapshot = *parent;
    const float childMass = snapshot.mass / static_cast<float>(kBranchFactor);
    const float childVolume =
        snapshot.representedVolume / static_cast<float>(kBranchFactor);
    const float childSolidVolume =
        snapshot.solidVolume / static_cast<float>(kBranchFactor);
    // Children inherit the parent clump's scale hierarchy. Their equivalent
    // radius is reduced by cbrt(1/8); the corner offset is derived from the
    // tetrahedral clump inertia factor so angular momentum is preserved.
    const float childRadius =
        snapshot.collisionRadius * 0.408248290463863f;
    const float offsetMagnitude = snapshot.collisionRadius *
        std::sqrt(5.0f * kClumpInertiaFactor / 12.0f);
    std::array<ParticleId, kBranchFactor> childIds{};
    std::size_t childIndex = 0;
    for (int z : {-1, 1}) {
        for (int y : {-1, 1}) {
            for (int x : {-1, 1}) {
                const Vec3 localOffset{
                    static_cast<float>(x) * offsetMagnitude,
                    static_cast<float>(y) * offsetMagnitude,
                    static_cast<float>(z) * offsetMagnitude
                };
                const Vec3 offset =
                    rotateByQuaternion(localOffset, snapshot.orientation);
                Particle child;
                child.id = nextParticleId_++;
                child.parentId = snapshot.id;
                child.level = snapshot.level + 1U;
                child.position = snapshot.position + offset;
                child.velocity = snapshot.velocity +
                    cross(snapshot.angularVelocity, offset);
                child.rotation = snapshot.rotation;
                child.orientation = snapshot.orientation;
                child.angularVelocity = snapshot.angularVelocity;
                child.mass = childMass;
                child.representedVolume = childVolume;
                child.solidVolume = childSolidVolume;
                child.bulkDensity = childMass /
                    std::max(childVolume, 1.0e-9f);
                child.collisionRadius = childRadius;
                child.material = snapshot.material;
                child.internal.contactStress = snapshot.internal.contactStress;
                child.internal.strain = snapshot.internal.strain;
                child.internal.deformation = snapshot.internal.deformation;
                child.internal.impactEnergy =
                    snapshot.internal.impactEnergy / static_cast<float>(kBranchFactor);
                child.internal.internalEnergy =
                    snapshot.internal.internalEnergy / static_cast<float>(kBranchFactor);
                child.state = ParticleState::Active;
                childIds[childIndex++] = child.id;
                particles_.push_back(child);
                particleIndex_.emplace(child.id, particles_.size() - 1U);
            }
        }
    }

    // Reacquire by ID because vector growth may have invalidated the old pointer.
    parent = findParticle(parentId);
    if (parent == nullptr) return false;
    parent->children = childIds;
    parent->childCount = static_cast<std::uint8_t>(kBranchFactor);
    parent->state = ParticleState::Inactive;
    parent->internal.branchRequested = false;
    ++diagnostics_.branchOperations;
    return true;
}

bool BPSWorld::tryMergeChildren(ParticleId parentId, bool requireStable) {
    Particle* parent = findParticle(parentId);
    if (parent == nullptr || parent->childCount != kBranchFactor) return false;
    const Particle parentSnapshot = *parent;

    float mass = 0.0f;
    float volume = 0.0f;
    float solidVolume = 0.0f;
    float childKineticAndInternalEnergy = 0.0f;
    float weightedContactStress = 0.0f;
    float weightedStrain = 0.0f;
    float weightedDeformation = 0.0f;
    float impactEnergy = 0.0f;
    float minimumStableTime = std::numeric_limits<float>::max();
    Vec3 weightedPosition{};
    Vec3 momentum{};
    std::array<const Particle*, kBranchFactor> children{};

    for (std::size_t i = 0; i < kBranchFactor; ++i) {
        const Particle* child = findParticle(parentSnapshot.children[i]);
        if (child == nullptr || !isLeaf(*child) ||
            child->parentId != parentId) return false;
        if (requireStable &&
            (child->internal.stableTime < settings_.mergeDelay ||
             child->velocity.length() > settings_.sleepLinearSpeed * 1.8f ||
             child->angularVelocity.length() > settings_.sleepAngularSpeed * 1.8f ||
             child->internal.deformation > 0.025f ||
             child->internal.strain > 0.025f)) {
            return false;
        }
        if ((child->position - parentSnapshot.position).length() >
            parentSnapshot.collisionRadius * 1.65f) return false;

        children[i] = child;
        mass += child->mass;
        volume += child->representedVolume;
        solidVolume += child->solidVolume;
        const float childInertia = kClumpInertiaFactor * child->mass *
            child->collisionRadius * child->collisionRadius;
        childKineticAndInternalEnergy +=
            0.5f * child->mass * child->velocity.lengthSquared() +
            0.5f * childInertia * child->angularVelocity.lengthSquared() +
            child->internal.internalEnergy;
        weightedContactStress += child->internal.contactStress * child->mass;
        weightedStrain += child->internal.strain * child->mass;
        weightedDeformation += child->internal.deformation * child->mass;
        impactEnergy += child->internal.impactEnergy;
        minimumStableTime = std::min(minimumStableTime, child->internal.stableTime);
        weightedPosition += child->position * child->mass;
        momentum += child->velocity * child->mass;
    }

    if (mass <= 1.0e-8f) return false;
    const Vec3 centerOfMass = weightedPosition / mass;
    const Vec3 centerVelocity = momentum / mass;

    // Average child orientations in quaternion space. Align signs first because
    // q and -q represent the same physical orientation.
    Quaternion orientationReference = normalizeQuaternion(children[0]->orientation);
    Quaternion orientationSum{0.0f, 0.0f, 0.0f, 0.0f};
    for (const Particle* child : children) {
        Quaternion q = normalizeQuaternion(child->orientation);
        const float orientationDot =
            orientationReference.w * q.w +
            orientationReference.x * q.x +
            orientationReference.y * q.y +
            orientationReference.z * q.z;
        if (orientationDot < 0.0f) {
            q.w = -q.w;
            q.x = -q.x;
            q.y = -q.y;
            q.z = -q.z;
        }
        orientationSum.w += q.w;
        orientationSum.x += q.x;
        orientationSum.y += q.y;
        orientationSum.z += q.z;
    }
    const Quaternion mergedOrientation = normalizeQuaternion(orientationSum);

    Vec3 angularMomentum{};
    for (const Particle* child : children) {
        const Vec3 relativePosition = child->position - centerOfMass;
        const Vec3 relativeVelocity = child->velocity - centerVelocity;
        const float childInertia = kClumpInertiaFactor * child->mass *
            child->collisionRadius * child->collisionRadius;
        angularMomentum += cross(relativePosition,
            relativeVelocity * child->mass);
        angularMomentum += child->angularVelocity * childInertia;
    }

    const float mergedInertia = kClumpInertiaFactor * mass *
        parentSnapshot.collisionRadius * parentSnapshot.collisionRadius;
    const Vec3 mergedAngularVelocity = mergedInertia > 1.0e-8f
        ? angularMomentum / mergedInertia : Vec3{};
    const float mergedKineticEnergy =
        0.5f * mass * centerVelocity.lengthSquared() +
        0.5f * mergedInertia * mergedAngularVelocity.lengthSquared();
    if (mergedKineticEnergy > childKineticAndInternalEnergy +
        std::max(1.0e-4f, childKineticAndInternalEnergy * 1.0e-4f)) {
        return false;
    }

    parent = findParticle(parentId);
    if (parent == nullptr) return false;
    parent->position = centerOfMass;
    parent->velocity = centerVelocity;
    parent->orientation = mergedOrientation;
    parent->rotation = quaternionToEulerXYZ(mergedOrientation);
    parent->angularVelocity = mergedAngularVelocity;
    parent->internal.internalEnergy = std::max(
        0.0f, childKineticAndInternalEnergy - mergedKineticEnergy);
    parent->internal.contactStress = weightedContactStress / mass;
    parent->internal.strain = weightedStrain / mass;
    parent->internal.deformation = weightedDeformation / mass;
    parent->internal.impactEnergy = impactEnergy;
    parent->mass = mass;
    parent->representedVolume = volume;
    parent->solidVolume = solidVolume;
    parent->bulkDensity = mass / std::max(volume, 1.0e-9f);
    parent->children.fill(0);
    parent->childCount = 0;
    const bool settledState =
        centerVelocity.length() < settings_.sleepLinearSpeed &&
        mergedAngularVelocity.length() < settings_.sleepAngularSpeed &&
        parent->internal.strain < 0.08f &&
        parent->internal.impactEnergy < 0.02f;
    parent->state = ParticleState::Active;
    parent->internal.stableTime = settledState
        ? std::max(minimumStableTime, settings_.sleepDelay) : 0.0f;
    parent->internal.branchRequested = false;

    for (const Particle* childPtr : children) {
        Particle* child = findParticle(childPtr->id);
        if (child != nullptr) child->state = ParticleState::Inactive;
    }

    ++diagnostics_.mergeOperations;
    return true;
}

void BPSWorld::mergeEligibleFamilies() noexcept {
    std::vector<ParticleId> candidates;
    candidates.reserve(particles_.size() / 4U);
    for (const Particle& particle : particles_) {
        if (particle.state == ParticleState::Inactive &&
            particle.childCount == kBranchFactor) {
            candidates.push_back(particle.id);
        }
    }
    for (const ParticleId id : candidates) {
        (void)tryMergeChildren(id, true);
    }
}

void BPSWorld::applyImpulseAtPoint(
    const Vec3& point, const Vec3& impulse, float radius) {
    if (radius <= 0.0f || impulse.lengthSquared() <= 1.0e-10f) return;

    std::vector<std::pair<ParticleId, float>> affected;
    affected.reserve(32U);
    float totalWeight = 0.0f;
    float strongestWeight = 0.0f;

    for (const Particle& particle : particles_) {
        if (!isLeaf(particle)) continue;
        const float maximumDistance = radius + particle.collisionRadius;
        const float distance = (particle.position - point).length();
        if (distance >= maximumDistance) continue;
        const float weight = 1.0f - distance / maximumDistance;
        if (weight <= 0.0f) continue;
        if (weight > strongestWeight) {
            strongestWeight = weight;
        }
        affected.emplace_back(particle.id, weight);
        totalWeight += weight;
    }
    if (affected.empty() || totalWeight <= 1.0e-8f) return;

    ParticleId dustCandidate = 0;
    float strongestImpulsePerMass = 0.0f;
    for (const auto& entry : affected) {
        Particle* particle = findParticle(entry.first);
        if (particle == nullptr || !isLeaf(*particle)) continue;
        const Vec3 share = impulse * (entry.second / totalWeight);
        const float impulsePerMass = share.length() /
            std::max(particle->mass, 1.0e-6f);
        particle->velocity += share / std::max(particle->mass, 1.0e-6f);
        particle->angularVelocity += cross(
            point - particle->position, share) * inverseInertia(*particle);
        particle->state = ParticleState::Active;
        particle->internal.stableTime = 0.0f;
        particle->internal.impactEnergy += 0.5f *
            particle->mass * impulsePerMass * impulsePerMass;
        particle->internal.contactStress = std::max(
            particle->internal.contactStress, impulsePerMass);
        if (impulsePerMass > settings_.branchImpulsePerMass) {
            particle->internal.branchRequested = true;
        }
        if (impulsePerMass > strongestImpulsePerMass) {
            strongestImpulsePerMass = impulsePerMass;
            dustCandidate = particle->id;
        }
    }

    if (dustCandidate != 0 && strongestImpulsePerMass >
        settings_.branchImpulsePerMass * 1.5f) {
        const Vec3 dustVelocity = impulse.normalized() * 0.65f +
            Vec3{0.0f, 0.85f, 0.0f};
        (void)emitDustFromParticle(dustCandidate, 0.0008f, dustVelocity);
    }
}

std::size_t BPSWorld::removeMaterialInSphere(
    const Vec3& center, float radius) {
    if (!std::isfinite(radius) || radius <= 0.0f ||
        !std::isfinite(center.x) || !std::isfinite(center.y) ||
        !std::isfinite(center.z)) {
        return 0U;
    }

    const float radiusSquared = radius * radius;
    std::vector<ParticleId> selected;
    selected.reserve(32U);
    for (const Particle& particle : particles_) {
        if (!isLeaf(particle)) continue;
        if ((particle.position - center).lengthSquared() <= radiusSquared) {
            selected.push_back(particle.id);
        }
    }

    std::size_t removedCount = 0U;
    for (const ParticleId id : selected) {
        Particle* particle = findParticle(id);
        if (particle == nullptr || !isLeaf(*particle)) continue;

        const float removedMass = particle->mass;
        const float removedRepresentedVolume = particle->representedVolume;
        const float removedSolidVolume = particle->solidVolume;

        // A removed leaf may belong to a refined family. Subtract the removed
        // material from every ancestor so hierarchy conservation remains true.
        ParticleId ancestorId = particle->parentId;
        while (ancestorId != 0U) {
            Particle* ancestor = findParticle(ancestorId);
            if (ancestor == nullptr) break;
            ancestor->mass = std::max(0.0f, ancestor->mass - removedMass);
            ancestor->representedVolume = std::max(
                0.0f, ancestor->representedVolume - removedRepresentedVolume);
            ancestor->solidVolume = std::max(
                0.0f, ancestor->solidVolume - removedSolidVolume);
            ancestor->bulkDensity = ancestor->mass /
                std::max(ancestor->representedVolume, 1.0e-9f);
            ancestorId = ancestor->parentId;
        }

        createdMassTotal_ = std::max(
            0.0, createdMassTotal_ - static_cast<double>(removedMass));
        createdRepresentedVolumeTotal_ = std::max(
            0.0, createdRepresentedVolumeTotal_ -
                static_cast<double>(removedRepresentedVolume));
        createdSolidVolumeTotal_ = std::max(
            0.0, createdSolidVolumeTotal_ - static_cast<double>(removedSolidVolume));

        particle->mass = 0.0f;
        particle->representedVolume = 0.0f;
        particle->solidVolume = 0.0f;
        particle->bulkDensity = 0.0f;
        particle->velocity = {};
        particle->acceleration = {};
        particle->angularVelocity = {};
        particle->internal = {};
        particle->state = ParticleState::Inactive;

        ++removedCount;
    }

    if (removedCount > 0U) {
        for (auto it = contactHistory_.begin(); it != contactHistory_.end();) {
            const bool touchesRemoved = std::find(
                selected.begin(), selected.end(), it->first.first) != selected.end() ||
                (it->first.second != 0U && std::find(
                    selected.begin(), selected.end(), it->first.second) != selected.end());
            if (touchesRemoved) {
                it = contactHistory_.erase(it);
            } else {
                ++it;
            }
        }
        refreshDiagnostics();
    }
    return removedCount;
}

ParticleId BPSWorld::findSurfaceParticle(
    const Vec3& origin, const Vec3& direction, Vec3& hitPoint) const noexcept {
    const Vec3 ray = direction.normalized();
    if (ray.lengthSquared() <= 1.0e-8f) return 0;

    float nearest = std::numeric_limits<float>::max();
    ParticleId nearestId = 0;
    for (const Particle& particle : particles_) {
        if (!isLeaf(particle)) continue;
        const Vec3 offset = origin - particle.position;
        const float b = dot(offset, ray);
        const float c = offset.lengthSquared() -
            (particle.collisionRadius * kClumpBoundScale) *
            (particle.collisionRadius * kClumpBoundScale);
        const float discriminant = b * b - c;
        if (discriminant < 0.0f) continue;
        const float root = std::sqrt(discriminant);
        float distance = -b - root;
        if (distance <= 1.0e-4f) distance = -b + root;
        if (distance <= 1.0e-4f || distance >= nearest) continue;
        nearest = distance;
        nearestId = particle.id;
    }

    if (nearestId != 0) hitPoint = origin + ray * nearest;
    return nearestId;
}

bool BPSWorld::raycastSurface(
    const Vec3& origin, const Vec3& direction, Vec3& hitPoint) const noexcept {
    return findSurfaceParticle(origin, direction, hitPoint) != 0;
}

bool BPSWorld::emitDustFromParticle(
    ParticleId particleId, float massFraction, const Vec3& initialVelocity) {
    Particle* particle = findParticle(particleId);
    if (particle == nullptr || !isLeaf(*particle)) return false;
    const float fraction = std::clamp(massFraction, 0.0f, 0.02f);
    if (fraction <= 0.0f) return false;

    const float releasedMass = particle->mass * fraction;
    if (releasedMass <= 1.0e-7f) return false;
    const float remainingMass = particle->mass - releasedMass;
    if (remainingMass <= 1.0e-7f) return false;
    const float releasedVolume = particle->representedVolume * fraction;
    const float releasedSolidVolume = particle->solidVolume * fraction;
    const Vec3 sourcePosition = particle->position;
    const Vec3 oldVelocity = particle->velocity;
    const Vec3 dustVelocity = oldVelocity + initialVelocity;
    const float oldInertia = kClumpInertiaFactor * particle->mass *
        particle->collisionRadius * particle->collisionRadius;
    const float newRadius = particle->collisionRadius * std::cbrt(1.0f - fraction);
    const float newInertia = kClumpInertiaFactor * remainingMass * newRadius * newRadius;

    // Dust is a mass transfer. Recoil keeps linear momentum unchanged, and
    // the source's spin absorbs the angular momentum caused by the spawn offset.
    const Vec3 spawnOffset{0.0f, newRadius * 0.7f, 0.0f};
    particle->velocity = oldVelocity -
        initialVelocity * (releasedMass / remainingMass);
    particle->angularVelocity = newInertia > 1.0e-9f
        ? (particle->angularVelocity * oldInertia -
            cross(spawnOffset, dustVelocity * releasedMass)) / newInertia
        : Vec3{};

    particle->mass = remainingMass;
    particle->representedVolume -= releasedVolume;
    particle->solidVolume -= releasedSolidVolume;
    particle->bulkDensity = particle->mass /
        std::max(particle->representedVolume, 1.0e-9f);
    particle->collisionRadius = newRadius;
    particle->state = ParticleState::Active;

    DustParticle dust;
    dust.position = sourcePosition + spawnOffset;
    dust.velocity = dustVelocity;
    dust.mass = releasedMass;
    dust.representedVolume = releasedVolume;
    dust.solidVolume = releasedSolidVolume;
    dust.radius = std::clamp(
        std::cbrt(3.0f * releasedVolume / (4.0f * kPi)), 0.008f, 0.055f);
    dust.drag = 2.2f;
    dust.material = particle->material;
    dust_.push_back(dust);
    return true;
}

void BPSWorld::updateDust(float dt) noexcept {
    for (std::size_t i = 0; i < dust_.size();) {
        DustParticle& dust = dust_[i];
        dust.age += dt;
        dust.velocity += settings_.gravity * dt;
        dust.velocity *= std::exp(-dust.drag * dt);
        dust.position += dust.velocity * dt;

        if (dust.position.y <= settings_.groundHeight + dust.radius) {
            dust.position.y = settings_.groundHeight + dust.radius;
            const float settledMass = dust.mass;
            const float settledRadius = std::max(
                0.008f, std::cbrt(3.0f * settledMass /
                    (4.0f * kPi * std::max(dust.material.bulkDensity, 1.0f))));
            Particle settled;
            settled.id = nextParticleId_++;
            settled.position = dust.position;
            settled.velocity = dust.velocity;
            settled.mass = settledMass;
            settled.collisionRadius = settledRadius;
            settled.material = dust.material;
            settled.representedVolume = dust.representedVolume;
            settled.solidVolume = dust.solidVolume;
            settled.bulkDensity = settledMass /
                std::max(settled.representedVolume, 1.0e-9f);
            settled.state = ParticleState::Active;
            settled.internal.stableTime = 0.0f;
            particles_.push_back(settled);
            particleIndex_.emplace(settled.id, particles_.size() - 1U);
            dust_[i] = dust_.back();
            dust_.pop_back();
            continue;
        }
        ++i;
    }
}

void BPSWorld::buildSurfaceSamples(std::vector<SurfaceSample>& output) const {
    output.clear();
    output.reserve(activeParticleCount());
    for (const Particle& particle : particles_) {
        if (!isLeaf(particle)) continue;
        const float surfaceBound = particle.collisionRadius * kClumpBoundScale;
        if (particle.position.y + surfaceBound <= settings_.groundHeight) continue;
        output.push_back({particle.position, surfaceBound});
    }
}

float BPSWorld::totalMass() const noexcept {
    float mass = 0.0f;
    for (const Particle& particle : particles_) {
        if (isLeaf(particle)) mass += particle.mass;
    }
    for (const DustParticle& dust : dust_) mass += dust.mass;
    return mass;
}

float BPSWorld::totalRepresentedVolume() const noexcept {
    float volume = 0.0f;
    for (const Particle& particle : particles_) {
        if (isLeaf(particle)) volume += particle.representedVolume;
    }
    for (const DustParticle& dust : dust_) volume += dust.representedVolume;
    return volume;
}

float BPSWorld::totalSolidVolume() const noexcept {
    float volume = 0.0f;
    for (const Particle& particle : particles_) {
        if (isLeaf(particle)) volume += particle.solidVolume;
    }
    for (const DustParticle& dust : dust_) volume += dust.solidVolume;
    return volume;
}

Vec3 BPSWorld::totalLinearMomentum() const noexcept {
    Vec3 momentum{};
    for (const Particle& particle : particles_) {
        if (isLeaf(particle)) momentum += particle.velocity * particle.mass;
    }
    for (const DustParticle& dust : dust_) momentum += dust.velocity * dust.mass;
    return momentum;
}

Vec3 BPSWorld::totalAngularMomentum() const noexcept {
    Vec3 momentum{};
    for (const Particle& particle : particles_) {
        if (!isLeaf(particle)) continue;
        momentum += cross(particle.position, particle.velocity * particle.mass);
        const float inertia = kClumpInertiaFactor * particle.mass *
            particle.collisionRadius * particle.collisionRadius;
        momentum += particle.angularVelocity * inertia;
    }
    for (const DustParticle& dust : dust_) {
        momentum += cross(dust.position, dust.velocity * dust.mass);
    }
    return momentum;
}

float BPSWorld::totalKineticAndInternalEnergy() const noexcept {
    float energy = 0.0f;
    for (const Particle& particle : particles_) {
        if (!isLeaf(particle)) continue;
        const float inertia = kClumpInertiaFactor * particle.mass *
            particle.collisionRadius * particle.collisionRadius;
        energy += 0.5f * particle.mass * particle.velocity.lengthSquared();
        energy += 0.5f * inertia * particle.angularVelocity.lengthSquared();
        energy += particle.internal.internalEnergy;
    }
    for (const DustParticle& dust : dust_) {
        energy += 0.5f * dust.mass * dust.velocity.lengthSquared();
    }
    return energy;
}

std::size_t BPSWorld::activeParticleCount() const noexcept {
    return static_cast<std::size_t>(std::count_if(
        particles_.begin(), particles_.end(),
        [](const Particle& particle) {
            return isLeaf(particle);
        }));
}

std::size_t BPSWorld::sleepingParticleCount() const noexcept {
    return static_cast<std::size_t>(std::count_if(
        particles_.begin(), particles_.end(),
        [](const Particle& particle) {
            return isLeaf(particle) && particle.state == ParticleState::Sleeping;
        }));
}

bool BPSWorld::validateHierarchy() const noexcept {
    for (const Particle& parent : particles_) {
        if (parent.childCount == 0U) continue;
        if (parent.childCount != kBranchFactor ||
            parent.state != ParticleState::Inactive) return false;

        float childMass = 0.0f;
        float childVolume = 0.0f;
        float childSolidVolume = 0.0f;
        for (std::size_t i = 0; i < parent.childCount; ++i) {
            const Particle* child = findParticle(parent.children[i]);
            if (child == nullptr || child->parentId != parent.id) return false;
            childMass += child->mass;
            childVolume += child->representedVolume;
            childSolidVolume += child->solidVolume;
        }
        const float massTolerance = std::max(parent.mass, 1.0f) * 2.0e-5f;
        const float volumeTolerance =
            std::max(parent.representedVolume, 1.0f) * 2.0e-5f;
        const float solidVolumeTolerance =
            std::max(parent.solidVolume, 1.0f) * 2.0e-5f;
        if (std::abs(childMass - parent.mass) > massTolerance ||
            std::abs(childVolume - parent.representedVolume) > volumeTolerance ||
            std::abs(childSolidVolume - parent.solidVolume) > solidVolumeTolerance) {
            return false;
        }
    }
    return true;
}

bool BPSWorld::validateMass(float relativeTolerance) const noexcept {
    const double activeMass = static_cast<double>(totalMass());
    if (createdMassTotal_ <= 1.0e-9) return activeMass <= 1.0e-7;
    const double tolerance = createdMassTotal_ *
        static_cast<double>(std::max(relativeTolerance, 1.0e-7f));
    return std::abs(activeMass - createdMassTotal_) <= tolerance;
}

bool BPSWorld::validateVolume(float relativeTolerance) const noexcept {
    const double representedVolume =
        static_cast<double>(totalRepresentedVolume());
    const double solidVolume = static_cast<double>(totalSolidVolume());
    const double toleranceFactor =
        static_cast<double>(std::max(relativeTolerance, 1.0e-7f));

    const double representedTolerance =
        std::max(createdRepresentedVolumeTotal_, 1.0e-9) * toleranceFactor;
    const double solidTolerance =
        std::max(createdSolidVolumeTotal_, 1.0e-9) * toleranceFactor;

    return std::abs(representedVolume - createdRepresentedVolumeTotal_) <=
            representedTolerance &&
        std::abs(solidVolume - createdSolidVolumeTotal_) <= solidTolerance;
}

void BPSWorld::refreshDiagnostics() noexcept {
    diagnostics_.activeParticles = activeParticleCount();
    diagnostics_.sleepingParticles = sleepingParticleCount();
    diagnostics_.inactiveHierarchyNodes = particles_.size() -
        diagnostics_.activeParticles;
    diagnostics_.dustParticles = dust_.size();
    diagnostics_.totalMass = totalMass();
}

} // namespace yw::physics::bps
