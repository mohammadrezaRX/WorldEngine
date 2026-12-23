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
constexpr float kPositionSlop = 0.0015f;
constexpr float kPositionCorrection = 0.42f;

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
    settings_.solverIterations = std::max(settings_.solverIterations, 1U);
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
    sand.normalStiffness = 22000.0f;
    sand.damping = 0.22f;

    constexpr float radius = 0.42f;
    constexpr float horizontalStep = 0.84f;
    constexpr float depthStep = 0.72746f;
    constexpr float verticalStep = 0.815f;
    constexpr float moundRadius = 4.15f;
    constexpr float crestHeight = 2.85f;
    constexpr float reposeGradient = 0.61f;

    for (int iz = -6; iz <= 6; ++iz) {
        const float z = static_cast<float>(iz) * depthStep;
        for (int ix = -6; ix <= 6; ++ix) {
            const float stagger = (iz & 1) != 0 ? horizontalStep * 0.5f : 0.0f;
            const float x = static_cast<float>(ix) * horizontalStep + stagger;
            const float radial = std::sqrt(x * x + z * z);
            if (radial > moundRadius) continue;

            const float targetHeight = crestHeight - radial * reposeGradient;
            for (int layer = 0; layer < 5; ++layer) {
                const float y = settings_.groundHeight + radius +
                    static_cast<float>(layer) * verticalStep;
                if (y > targetHeight) break;
                (void)addParticle({x, y, z}, {}, sand.bulkDensity * sphereVolume(radius),
                    radius, sand);
            }
        }
    }

    // The test mound is placed in a settled initial state; later impacts wake
    // only the particles in the affected neighborhood.
    for (Particle& particle : particles_) {
        particle.state = ParticleState::Sleeping;
        particle.internal.stableTime = settings_.sleepDelay;
    }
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

float BPSWorld::effectiveRestitution(
    const Particle& a, const Particle& b) const noexcept {
    const float base = 0.5f * (a.material.restitution + b.material.restitution);
    const float dampingRatio = 0.5f *
        (std::max(a.material.damping, 0.0f) +
         std::max(b.material.damping, 0.0f));
    return std::clamp(base * std::exp(-1.5f * dampingRatio), 0.0f, 0.95f);
}

void BPSWorld::applyContactImpulse(
    Particle& particle, const Vec3& impulse, const Vec3& arm) noexcept {
    particle.velocity += impulse * inverseMass(particle);
    particle.angularVelocity += cross(arm, impulse) * inverseInertia(particle);
    if (impulse.lengthSquared() > 1.0e-6f) particle.state = ParticleState::Active;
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
                        const float effectiveStiffness = std::sqrt(
                            std::max(a.material.normalStiffness, 1.0f) *
                            std::max(b.material.normalStiffness, 1.0f));
                        const float contactStress = effectiveStiffness * normalizedOverlap;
                        a.internal.contactStress = std::max(
                            a.internal.contactStress, contactStress);
                        b.internal.contactStress = std::max(
                            b.internal.contactStress, contactStress);
                        a.internal.strain = std::max(a.internal.strain, normalizedOverlap);
                        b.internal.strain = std::max(b.internal.strain, normalizedOverlap);
                        if (normalizedOverlap > 0.12f) {
                            if (a.level < settings_.maximumLevel)
                                a.internal.branchRequested = true;
                            if (b.level < settings_.maximumLevel)
                                b.internal.branchRequested = true;
                        }
                        contacts.push_back(Contact{
                            i, j, normal, penetration, 0.0f, {}
                        });
                    }
                }
            }
        }
    }

    diagnostics_.candidatePairs = candidates;
    diagnostics_.contactCount = contacts.size();
}

void BPSWorld::solveContacts(std::vector<Contact>& contacts, float dt) noexcept {
    (void)dt;
    for (Contact& contact : contacts) {
        Particle& a = particles_[contact.a];
        Particle& b = particles_[contact.b];
        const float invA = inverseMass(a);
        const float invB = inverseMass(b);
        const float inverseMassSum = invA + invB;
        if (inverseMassSum <= 1.0e-9f) continue;

        const float correction = std::max(contact.penetration - kPositionSlop, 0.0f) *
            kPositionCorrection / inverseMassSum;
        a.position -= contact.normal * (correction * invA);
        b.position += contact.normal * (correction * invB);
    }

    for (std::uint32_t iteration = 0; iteration < settings_.solverIterations; ++iteration) {
        for (Contact& contact : contacts) {
            Particle& a = particles_[contact.a];
            Particle& b = particles_[contact.b];
            const float invA = inverseMass(a);
            const float invB = inverseMass(b);
            const float invMassSum = invA + invB;
            if (invMassSum <= 1.0e-9f) continue;

            const Vec3 normal = contact.normal;
            const Vec3 armA = normal * a.collisionRadius;
            const Vec3 armB = -normal * b.collisionRadius;
            const Vec3 velocityA = a.velocity + cross(a.angularVelocity, armA);
            const Vec3 velocityB = b.velocity + cross(b.angularVelocity, armB);
            const Vec3 relativeVelocity = velocityB - velocityA;
            const float normalSpeed = dot(relativeVelocity, normal);

            const float restitution = effectiveRestitution(a, b);
            const float bias = iteration == 0U && normalSpeed < -0.5f
                ? restitution : 0.0f;
            float deltaNormalImpulse = -(1.0f + bias) * normalSpeed / invMassSum;
            const float oldNormalImpulse = contact.accumulatedNormalImpulse;
            contact.accumulatedNormalImpulse = std::max(
                oldNormalImpulse + deltaNormalImpulse, 0.0f);
            deltaNormalImpulse =
                contact.accumulatedNormalImpulse - oldNormalImpulse;

            if (deltaNormalImpulse > 0.0f) {
                const Vec3 impulse = normal * deltaNormalImpulse;
                applyContactImpulse(a, -impulse, armA);
                applyContactImpulse(b, impulse, armB);
                const float impact = deltaNormalImpulse *
                    std::max(-normalSpeed, 0.0f);
                a.internal.contactStress = std::max(a.internal.contactStress, impact);
                b.internal.contactStress = std::max(b.internal.contactStress, impact);
                a.internal.impactEnergy += impact * 0.5f;
                b.internal.impactEnergy += impact * 0.5f;
            }

            const Vec3 updatedRelative =
                (b.velocity + cross(b.angularVelocity, armB)) -
                (a.velocity + cross(a.angularVelocity, armA));
            const Vec3 tangentVelocity =
                updatedRelative - normal * dot(updatedRelative, normal);
            const float tangentSpeed = tangentVelocity.length();
            if (tangentSpeed <= 1.0e-5f ||
                contact.accumulatedNormalImpulse <= 0.0f) continue;

            const Vec3 tangent = tangentVelocity / tangentSpeed;
            const Vec3 crossA = cross(armA, tangent);
            const Vec3 crossB = cross(armB, tangent);
            const float tangentMass = invMassSum +
                crossA.lengthSquared() * inverseInertia(a) +
                crossB.lengthSquared() * inverseInertia(b);
            if (tangentMass <= 1.0e-9f) continue;

            Vec3 candidate = contact.accumulatedFrictionImpulse -
                tangent * (tangentSpeed / tangentMass);
            const float dynamicFriction = std::sqrt(
                effectiveFriction(a) * effectiveFriction(b));
            const float staticFriction = std::sqrt(
                std::max(a.material.staticFriction, 0.0f) *
                std::max(b.material.staticFriction, 0.0f));
            const float candidateLength = candidate.length();
            const float staticLimit = staticFriction *
                contact.accumulatedNormalImpulse;
            const float frictionLimit = candidateLength <= staticLimit
                ? staticLimit : dynamicFriction * contact.accumulatedNormalImpulse;
            if (candidateLength > frictionLimit && candidateLength > 1.0e-8f) {
                candidate *= frictionLimit / candidateLength;
            }

            const Vec3 frictionDelta = candidate - contact.accumulatedFrictionImpulse;
            contact.accumulatedFrictionImpulse = candidate;
            if (frictionDelta.lengthSquared() > 1.0e-12f) {
                applyContactImpulse(a, -frictionDelta, armA);
                applyContactImpulse(b, frictionDelta, armB);
            }
        }
    }
}

void BPSWorld::solveEnvironmentContacts(float dt) noexcept {
    (void)dt;
    for (Particle& particle : particles_) {
        if (!isLeaf(particle)) continue;
        const float invMass = inverseMass(particle);
        if (invMass <= 0.0f) continue;

        for (const CollisionPlane& plane : environmentPlanes_) {
            const Vec3 normal = plane.normal;
            const float signedDistance = dot(particle.position - plane.point, normal);
            const float penetration = particle.collisionRadius - signedDistance;
            if (penetration <= 0.0f) continue;

            particle.position += normal * penetration;
            const Vec3 arm = -normal * particle.collisionRadius;
            Vec3 contactVelocity =
                particle.velocity + cross(particle.angularVelocity, arm);
            const float normalSpeed = dot(contactVelocity, normal);
            const float impactImpulse = normalSpeed < 0.0f
                ? -(1.0f + plane.restitution) * normalSpeed / invMass : 0.0f;
            const float supportImpulse = std::max(
                0.0f, -dot(settings_.gravity, normal)) *
                particle.mass * dt;
            const float normalImpulse = impactImpulse + supportImpulse;
            if (impactImpulse > 0.0f) {
                applyContactImpulse(particle, normal * impactImpulse, arm);
            }

            contactVelocity =
                particle.velocity + cross(particle.angularVelocity, arm);
            const Vec3 tangentVelocity =
                contactVelocity - normal * dot(contactVelocity, normal);
            const float tangentSpeed = tangentVelocity.length();
            if (tangentSpeed > 1.0e-5f && normalImpulse > 0.0f) {
                const Vec3 tangent = tangentVelocity / tangentSpeed;
                const Vec3 angularArm = cross(arm, tangent);
                const float effectiveMass = invMass +
                    angularArm.lengthSquared() * inverseInertia(particle);
                const float requested = tangentSpeed /
                    std::max(effectiveMass, 1.0e-9f);
                const float staticLimit = plane.staticFriction * normalImpulse;
                const float maximum = requested <= staticLimit
                    ? staticLimit : plane.dynamicFriction * normalImpulse;
                const float frictionImpulse = std::min(requested, maximum);
                applyContactImpulse(particle, -tangent * frictionImpulse, arm);
            }

            if (penetration > 0.015f) {
                particle.internal.contactStress = std::max(
                    particle.internal.contactStress, penetration *
                    particle.material.normalStiffness);
            }
        }
    }
}

void BPSWorld::stepFixed(float dt) noexcept {
    const auto start = std::chrono::steady_clock::now();

    for (Particle& particle : particles_) {
        if (particle.state != ParticleState::Active || !isLeaf(particle)) continue;
        particle.acceleration = settings_.gravity;
        particle.velocity += particle.acceleration * dt;
        particle.velocity *= std::exp(-0.012f * dt);
        particle.angularVelocity *= std::exp(-0.035f * dt);
        particle.position += particle.velocity * dt;
        particle.rotation += particle.angularVelocity * dt;
    }

    std::vector<Contact> contacts;
    contacts.reserve(particles_.size() * 3U);
    buildContacts(contacts);
    solveContacts(contacts, dt);
    solveEnvironmentContacts(dt);
    updateParticleStates(dt);
    updateDust(dt);
    evaluateAdaptiveResolution();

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
        particle.internal.strain = std::max(
            particle.internal.strain * std::exp(-0.45f * dt),
            particle.internal.contactStress /
                std::max(particle.material.normalStiffness, 1.0f));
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
            if (particle.internal.stableTime >= settings_.sleepDelay) {
                particle.state = ParticleState::Sleeping;
                particle.velocity = {};
                particle.angularVelocity = {};
            }
        } else {
            particle.internal.stableTime = 0.0f;
            particle.state = ParticleState::Active;
        }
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
        parent->collisionRadius < 0.06f ||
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
    parent->state = settledState ? ParticleState::Sleeping : ParticleState::Active;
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
            settled.state = ParticleState::Sleeping;
            settled.internal.stableTime = settings_.sleepDelay;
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
