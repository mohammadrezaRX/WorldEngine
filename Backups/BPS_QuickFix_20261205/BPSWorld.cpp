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
    sand.staticFriction = 0.74f;
    sand.dynamicFriction = 0.58f;
    sand.restitution = 0.045f;
    // Soft-sphere contact stiffness for the current 0.21 m bulk proxies.
    // These are starting calibration values, not a measured sand law.
    sand.normalStiffness = 180000.0f;
    sand.damping = 0.22f;
    sand.rollingResistance = 0.80f;

    // Each representative is a coarse-grained DEM body, not a visible sand grain.
    constexpr float radius = 0.21f;
    // A small initial overlap creates a connected force-bearing contact network.
    // Gravity and contact forces, rather than a pre-set Sleeping state, must
    // establish the actual equilibrium.
    constexpr float packingRatio = 0.985f;
    constexpr float packingDiameter = 2.0f * radius * packingRatio;
    constexpr float horizontalStep = packingDiameter;
    constexpr float depthStep = packingDiameter * 0.86602540378f;
    constexpr float verticalStep = packingDiameter;
    constexpr float moundRadius = 4.15f;
    constexpr float crestHeight = 2.85f;
    constexpr float reposeGradient = 0.61f;
    const int maximumRows = static_cast<int>(std::ceil(moundRadius / depthStep));
    const int maximumColumns = static_cast<int>(std::ceil(moundRadius / horizontalStep));
    const int maximumLayers = static_cast<int>(
        std::ceil((crestHeight - radius) / verticalStep)) + 1;

    for (int iz = -maximumRows; iz <= maximumRows; ++iz) {
        const float z = static_cast<float>(iz) * depthStep;
        for (int ix = -maximumColumns; ix <= maximumColumns; ++ix) {
            const float stagger = (iz & 1) != 0 ? horizontalStep * 0.5f : 0.0f;
            const float x = static_cast<float>(ix) * horizontalStep + stagger;
            const float radial = std::sqrt(x * x + z * z);
            if (radial > moundRadius) continue;

            const float targetHeight = crestHeight - radial * reposeGradient;
            for (int layer = 0; layer < maximumLayers; ++layer) {
                const float y = settings_.groundHeight + radius * packingRatio +
                    static_cast<float>(layer) * verticalStep;
                if (y > targetHeight) break;
                // Particle mass comes from true material density times solid
                // proxy volume. Represented bulk volume is tracked separately
                // using bulk density, including the packing voids.
                const float mass = sand.trueDensity * sphereVolume(radius);
                (void)addParticle({x, y, z}, {}, mass, radius, sand);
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
    const float inertia = 0.4f * particle.mass *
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

    float maximumDiameter = 0.0f;
    for (const Particle& particle : particles_) {
        if (isLeaf(particle)) {
            maximumDiameter = std::max(
                maximumDiameter, particle.collisionRadius * 2.0f);
        }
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
                        const Vec3 delta = b.position - a.position;
                        const float radiusSum = a.collisionRadius + b.collisionRadius;
                        const float distanceSquared = delta.lengthSquared();
                        if (distanceSquared >= radiusSum * radiusSum) continue;

                        const float distance = std::sqrt(std::max(distanceSquared, 1.0e-12f));
                        Vec3 normal = distance > 1.0e-6f
                            ? delta / distance
                            : Vec3{((a.id ^ b.id) & 1U) ? 1.0f : -1.0f, 0.0f, 0.0f};
                        const float penetration = radiusSum - distance;
                        const float normalizedOverlap = penetration /
                            std::max(radiusSum, 1.0e-6f);
                        // Geometric overlap is a strain-like measure;
                        // physical contact stress is calculated later from
                        // normal force divided by the contact area.
                        a.internal.strain = std::max(a.internal.strain, normalizedOverlap);
                        b.internal.strain = std::max(b.internal.strain, normalizedOverlap);
                        const float closingSpeed = dot(b.velocity - a.velocity, normal);
                        // Refinement is triggered by a dynamic crushing event,
                        // not by the static preload needed to support a heap.
                        if (normalizedOverlap > 0.28f && closingSpeed < -1.0f) {
                            if (a.level < settings_.maximumLevel)
                                a.internal.branchRequested = true;
                            if (b.level < settings_.maximumLevel)
                                b.internal.branchRequested = true;
                        }
                        const ContactKey key{a.id, b.id, 0U};
                        ContactHistory& history = contactHistory_[key];
                        history.lastSeenStep = contactStep_;
                        contacts.push_back(Contact{i, j, normal, penetration});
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
        const Vec3 armA = normal * a.collisionRadius;
        const Vec3 armB = -normal * b.collisionRadius;
        const Vec3 velocityA = a.velocity + cross(a.angularVelocity, armA);
        const Vec3 velocityB = b.velocity + cross(b.angularVelocity, armB);
        const Vec3 relativeVelocity = velocityB - velocityA;
        const float normalSpeed = dot(relativeVelocity, normal);
        const Vec3 tangentialVelocity =
            relativeVelocity - normal * normalSpeed;
        const float tangentialSpeed = tangentialVelocity.length();

        const float inverseEffectiveMass = inverseMass(a) + inverseMass(b);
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

        const ContactKey key{a.id, b.id, 0U};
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

        const float inverseMassA = inverseMass(a);
        const float inverseMassB = inverseMass(b);
        const float inverseInertiaA = inverseInertia(a);
        const float inverseInertiaB = inverseInertia(b);
        const float inverseTangentialMass = inverseMassA + inverseMassB +
            a.collisionRadius * a.collisionRadius * inverseInertiaA +
            b.collisionRadius * b.collisionRadius * inverseInertiaB;
        const Vec3 accelerationA = forces[contact.a] * inverseMassA +
            cross(torques[contact.a] * inverseInertiaA, armA);
        const Vec3 accelerationB = forces[contact.b] * inverseMassB +
            cross(torques[contact.b] * inverseInertiaB, armB);
        const Vec3 relativeTangentialAcceleration =
            (accelerationB - accelerationA) -
            normal * dot(accelerationB - accelerationA, normal);

        // Choose stick or slip from the force required to make the contact
        // point's tangential relative velocity zero at the end of this step.
        // This lets static friction carry a constant gravity load even when
        // the contact begins with zero tangential velocity.
        const Vec3 requiredTangentialForce = inverseTangentialMass > 1.0e-9f
            ? -(tangentialVelocity / std::max(dt, 1.0e-8f) +
                relativeTangentialAcceleration) / inverseTangentialMass
            : Vec3{};
        const float requiredForceMagnitude = requiredTangentialForce.length();
        const float staticFriction = std::sqrt(
            std::max(a.material.staticFriction, 0.0f) *
            std::max(b.material.staticFriction, 0.0f));
        const float dynamicFriction = std::sqrt(
            effectiveFriction(a) * effectiveFriction(b));
        const float staticLimit = staticFriction * normalForceMagnitude;
        Vec3 tangentialForce = requiredTangentialForce;

        if (requiredForceMagnitude > staticLimit) {
            const float dynamicLimit = dynamicFriction * normalForceMagnitude;
            tangentialForce = requiredForceMagnitude > 1.0e-8f
                ? requiredTangentialForce * (dynamicLimit / requiredForceMagnitude)
                : Vec3{};
        }

        // Retain the contact shear as history while keeping the spring state
        // consistent with the selected static/kinetic friction force.
        if (tangentialStiffness > 1.0e-6f) {
            history.tangentialDisplacement =
                -(tangentialForce + tangentialVelocity * tangentialDamping) /
                tangentialStiffness;
        }

        const Vec3 totalForce = normalForce + tangentialForce;
        forces[contact.a] -= totalForce;
        forces[contact.b] += totalForce;
        torques[contact.a] += cross(armA, -tangentialForce);
        torques[contact.b] += cross(armB, tangentialForce);

        // A small rolling-resistance couple dissipates relative rolling while
        // leaving spin about the contact normal untouched.
        const Vec3 relativeAngular = b.angularVelocity - a.angularVelocity;
        const Vec3 rollingAngular = relativeAngular -
            normal * dot(relativeAngular, normal);
        const float rollingSpeed = rollingAngular.length();
        if (rollingSpeed > 1.0e-6f && normalForceMagnitude > 0.0f) {
            const float rollingRadius = std::min(
                a.collisionRadius, b.collisionRadius);
            const float rollingResistance = std::clamp(
                std::sqrt(std::max(a.material.rollingResistance, 0.0f) *
                          std::max(b.material.rollingResistance, 0.0f)),
                0.0f, 0.8f);
            const Vec3 rollingTorque = rollingAngular *
                (-rollingResistance * normalForceMagnitude *
                 rollingRadius / rollingSpeed);
            torques[contact.a] -= rollingTorque;
            torques[contact.b] += rollingTorque;
        }

        const float effectiveRadius = (a.collisionRadius * b.collisionRadius) /
            std::max(a.collisionRadius + b.collisionRadius, 1.0e-6f);
        const float contactArea = kPi * effectiveRadius * effectiveRadius;
        const float stress = normalForceMagnitude / std::max(contactArea, 1.0e-8f);
        a.internal.contactStress = std::max(a.internal.contactStress, stress);
        b.internal.contactStress = std::max(b.internal.contactStress, stress);
        const float normalizedOverlap = contact.penetration /
            std::max(a.collisionRadius + b.collisionRadius, 1.0e-6f);
        a.internal.strain = std::max(a.internal.strain, normalizedOverlap);
        b.internal.strain = std::max(b.internal.strain, normalizedOverlap);
        const float dissipatedImpact = normalForceMagnitude *
            std::max(-normalSpeed, 0.0f) * dt;
        a.internal.impactEnergy += dissipatedImpact * 0.5f;
        b.internal.impactEnergy += dissipatedImpact * 0.5f;
    }
}

void BPSWorld::solveEnvironmentContacts(
    float dt, std::vector<Vec3>& forces, std::vector<Vec3>& torques) noexcept {
    (void)dt;
    for (std::size_t particleIndex = 0; particleIndex < particles_.size(); ++particleIndex) {
        Particle& particle = particles_[particleIndex];
        if (!isLeaf(particle)) continue;

        const float mass = std::max(particle.mass, 1.0e-8f);
        constexpr float referenceRadius = 0.21f;
        const float scale = std::pow(
            std::max(particle.collisionRadius / referenceRadius, 0.01f), 3.0f);
        float stiffness = std::max(particle.material.normalStiffness * scale * 1.8f, 1.0f);
        const float stableStiffnessLimit =
            0.25f * mass / std::max(dt * dt, 1.0e-8f);
        stiffness = std::min(stiffness, stableStiffnessLimit);
        const float materialDamping = std::clamp(
            particle.material.damping, 0.0f, 0.95f);

        for (std::size_t planeIndex = 0;
             planeIndex < environmentPlanes_.size(); ++planeIndex) {
            const CollisionPlane& plane = environmentPlanes_[planeIndex];
            const float dampingRatio = std::max(
                materialDamping, dampingRatioFromRestitution(plane.restitution));
            const float normalDamping = 2.0f * dampingRatio *
                std::sqrt(stiffness * mass);
            const Vec3 normal = plane.normal;
            const float signedDistance = dot(particle.position - plane.point, normal);
            const float penetration = particle.collisionRadius - signedDistance;
            if (penetration <= kMinimumContactOverlap) continue;

            const Vec3 arm = -normal * particle.collisionRadius;
            const Vec3 contactVelocity =
                particle.velocity + cross(particle.angularVelocity, arm);
            const float normalSpeed = dot(contactVelocity, normal);
            const float normalForceMagnitude = std::max(
                0.0f, stiffness * penetration - normalDamping * normalSpeed);
            if (normalForceMagnitude <= 0.0f) continue;
            diagnostics_.totalNormalContactForce += normalForceMagnitude;
            diagnostics_.maximumNormalContactForce = std::max(
                diagnostics_.maximumNormalContactForce, normalForceMagnitude);

            const Vec3 tangentialVelocity =
                contactVelocity - normal * normalSpeed;
            const float tangentialSpeed = tangentialVelocity.length();
            const ContactKey key{
                particle.id, 0U, static_cast<std::uint32_t>(planeIndex + 1U)};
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
                std::sqrt(tangentialStiffness * mass);
            const float inverseParticleMass = inverseMass(particle);
            const float inverseParticleInertia = inverseInertia(particle);
            const float inverseTangentialMass = inverseParticleMass +
                particle.collisionRadius * particle.collisionRadius *
                    inverseParticleInertia;
            const Vec3 centerAcceleration =
                forces[particleIndex] * inverseParticleMass;
            const Vec3 tangentialAcceleration = centerAcceleration -
                normal * dot(centerAcceleration, normal);

            // Static friction prevents translation of the grain. Rolling is
            // a separate rotational degree of freedom and is resisted by a
            // bounded contact moment below.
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
                    ? requiredTangentialForce * (dynamicLimit / requiredForceMagnitude)
                    : Vec3{};
            }

            if (tangentialStiffness > 1.0e-6f) {
                history.tangentialDisplacement =
                    -(tangentialForce + tangentialVelocity * tangentialDamping) /
                    tangentialStiffness;
            }

            const Vec3 totalForce = normal * normalForceMagnitude + tangentialForce;
            forces[particleIndex] += totalForce;

            // Static rolling resistance is a bounded contact moment, not only
            // velocity-proportional angular drag. It can therefore hold a
            // grain at rest when the required moment is inside the material limit.
            const Vec3 frictionTorque = cross(arm, tangentialForce);
            const Vec3 requiredRollingTorque =
                -(torques[particleIndex] + frictionTorque);
            const float rollingResistance = std::clamp(
                particle.material.rollingResistance, 0.0f, 0.8f);
            const float rollingTorqueLimit = rollingResistance *
                normalForceMagnitude * particle.collisionRadius;
            const float requiredRollingTorqueMagnitude =
                requiredRollingTorque.length();
            Vec3 rollingTorque{};
            if (requiredRollingTorqueMagnitude <= rollingTorqueLimit) {
                rollingTorque = requiredRollingTorque;
            } else if (requiredRollingTorqueMagnitude > 1.0e-8f) {
                rollingTorque = requiredRollingTorque *
                    (rollingTorqueLimit / requiredRollingTorqueMagnitude);
            }
            torques[particleIndex] += frictionTorque + rollingTorque;
            particle.internal.contactStress = std::max(
                particle.internal.contactStress,
                normalForceMagnitude /
                    std::max(kPi * particle.collisionRadius * particle.collisionRadius,
                             1.0e-8f));
            particle.internal.impactEnergy += normalForceMagnitude *
                std::max(-normalSpeed, 0.0f) * dt;
            ++diagnostics_.contactCount;
        }
    }
}

void BPSWorld::stepFixed(float dt) noexcept {
    const auto start = std::chrono::steady_clock::now();
    ++contactStep_;

    diagnostics_.contactCount = 0;
    diagnostics_.totalNormalContactForce = 0.0f;
    diagnostics_.maximumNormalContactForce = 0.0f;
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
    solveContacts(contacts, dt, forceScratch_, torqueScratch_);
    solveEnvironmentContacts(dt, forceScratch_, torqueScratch_);

    // Semi-implicit Euler integrates the net gravity and contact forces. No
    // artificial world-space velocity damping is applied to resting material.
    for (std::size_t i = 0; i < particles_.size(); ++i) {
        Particle& particle = particles_[i];
        if (!isLeaf(particle)) continue;
        const float inverseParticleMass = inverseMass(particle);
        const float inverseParticleInertia = inverseInertia(particle);
        particle.acceleration = forceScratch_[i] * inverseParticleMass;
        particle.velocity += particle.acceleration * dt;
        particle.angularVelocity +=
            torqueScratch_[i] * (inverseParticleInertia * dt);
        particle.position += particle.velocity * dt;
        particle.rotation += particle.angularVelocity * dt;
    }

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
    for (const ParticleId id : branchRequests) {
        Particle* particle = findParticle(id);
        if (particle != nullptr) particle->internal.branchRequested = false;
        (void)branchParticle(id);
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
    // This radius/offset ratio makes the eight children tangent along the
    // coordinate axes and preserves the parent's spherical moment of inertia:
    // I_parent = 0.4 M R^2 = I_orbital + sum(I_child).
    const float offsetMagnitude =
        snapshot.collisionRadius * 0.408248290463863f; // 1 / sqrt(6)
    const float childRadius = offsetMagnitude;
    std::array<ParticleId, kBranchFactor> childIds{};
    std::size_t childIndex = 0;
    for (int z : {-1, 1}) {
        for (int y : {-1, 1}) {
            for (int x : {-1, 1}) {
                const Vec3 offset{
                    static_cast<float>(x) * offsetMagnitude,
                    static_cast<float>(y) * offsetMagnitude,
                    static_cast<float>(z) * offsetMagnitude
                };
                Particle child;
                child.id = nextParticleId_++;
                child.parentId = snapshot.id;
                child.level = snapshot.level + 1U;
                child.position = snapshot.position + offset;
                child.velocity = snapshot.velocity +
                    cross(snapshot.angularVelocity, offset);
                child.rotation = snapshot.rotation;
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
        const float childInertia = 0.4f * child->mass *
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

    Vec3 angularMomentum{};
    for (const Particle* child : children) {
        const Vec3 relativePosition = child->position - centerOfMass;
        const Vec3 relativeVelocity = child->velocity - centerVelocity;
        const float childInertia = 0.4f * child->mass *
            child->collisionRadius * child->collisionRadius;
        angularMomentum += cross(relativePosition,
            relativeVelocity * child->mass);
        angularMomentum += child->angularVelocity * childInertia;
    }

    const float mergedInertia = 0.4f * mass *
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
            particle.collisionRadius * particle.collisionRadius;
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
    const float oldInertia = 0.4f * particle->mass *
        particle->collisionRadius * particle->collisionRadius;
    const float newRadius = particle->collisionRadius * std::cbrt(1.0f - fraction);
    const float newInertia = 0.4f * remainingMass * newRadius * newRadius;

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
        if (particle.position.y + particle.collisionRadius <= settings_.groundHeight) continue;
        output.push_back({particle.position, particle.collisionRadius});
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
        const float inertia = 0.4f * particle.mass *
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
        const float inertia = 0.4f * particle.mass *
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
