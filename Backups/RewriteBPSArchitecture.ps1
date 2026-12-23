$ErrorActionPreference = 'Stop'
$root = 'E:\World Engine'
$path = Join-Path $root 'Engine\src\Core\Engine.cpp'
$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
$backupDir = Join-Path $root "Backups\BPS-ArchitectureRewrite-$stamp"
New-Item -ItemType Directory -Force -Path $backupDir | Out-Null
Copy-Item -LiteralPath $path -Destination (Join-Path $backupDir 'Engine.cpp') -Force
$docPath = Join-Path $root 'Docs\BPSNextArchitecture.md'
if (Test-Path -LiteralPath $docPath) {
  Copy-Item -LiteralPath $docPath -Destination (Join-Path $backupDir 'BPSNextArchitecture.md') -Force
}
$text = [System.IO.File]::ReadAllText($path)
function Replace-Region([string]$source, [string]$startMarker, [string]$endMarker, [string]$replacement) {
  $start = $source.IndexOf($startMarker, [System.StringComparison]::Ordinal)
  if ($start -lt 0) { throw "Start marker not found: $startMarker" }
  $end = $source.IndexOf($endMarker, $start + $startMarker.Length, [System.StringComparison]::Ordinal)
  if ($end -lt 0) { throw "End marker not found: $endMarker" }
  return $source.Substring(0, $start) + $replacement + $source.Substring($end)
}
$text = $text.Replace('#include "YourWorld/Physics/BPSNext/GrainPopulation.hpp"' + [Environment]::NewLine, '')
$oldConstants = @'
constexpr std::size_t maximumSandParticleCount = 400U;
constexpr std::size_t maximumSandBaseParticleCount = 10U;
constexpr std::size_t maximumSandImpactDetailParticles = 50U;
constexpr std::size_t maximumSandGrainPatchParticles = 384U;
constexpr std::size_t impactSandDetailTarget = 50U;
constexpr std::size_t initialSandSupportParticleCount = 10U;
constexpr std::size_t minimumSandSupportParticleCount = 4U;
'@
$newConstants = @'
constexpr std::size_t maximumSandBaseParticleCount = 10U;
constexpr std::size_t maximumSandImpactDetailParticles = 50U;
constexpr std::size_t maximumSandParticleCount =
    maximumSandBaseParticleCount + maximumSandImpactDetailParticles;
constexpr std::size_t impactSandDetailTarget = maximumSandImpactDetailParticles;
constexpr std::size_t initialSandSupportParticleCount = 10U;
constexpr std::size_t minimumSandSupportParticleCount = 4U;
'@
if (-not $text.Contains($oldConstants)) { throw 'Constants block did not match.' }
$text = $text.Replace($oldConstants, $newConstants)
$oldNode = @'
    struct SandSupportNode final {
        Vec3 referencePosition{};
        float influenceRadius = 0.85f;
        float solidVolumeM3 = 0.0f;
        bool isGrain = false;
    };
'@
$newNode = @'
    struct SandSupportNode final {
        Vec3 referencePosition{};
        Vec3 lastObservedVelocity{};
        float influenceRadius = 0.45f;
        bool isAnchor = false;
    };
'@
if (-not $text.Contains($oldNode)) { throw 'SandSupportNode block did not match.' }
$text = $text.Replace($oldNode, $newNode)
$text = [regex]::Replace($text, '(?m)^\s*bool sandSupportRefinementEnabled = false;\r?\n', '')
$text = [regex]::Replace($text, '(?m)^\s*bool sandGrainPatchActive = false;\r?\n', '')
$text = [regex]::Replace($text, '(?m)^(\s*float sandSupportDetailCooldown = 0\.0f;)\r?$', '$1' + [Environment]::NewLine + '    bool sandSupportMonitoringArmed = false;')
if (-not $text.Contains('bool sandSupportMonitoringArmed = false;')) { throw 'Could not add BPS monitor state.' }
$newDebug = @'
    void updateBpsDebugTitle() {
        if (!bpsDebugEnabled) return;
        const auto& network = sandParticles.network();
        const auto& simulation = sandBridge.simulationWorld();
        std::size_t dynamicBodies = 0U;
        std::size_t staticBodies = 0U;
        std::size_t sleepingBodies = 0U;
        std::size_t anchorCount = 0U;
        std::size_t branchCount = 0U;
        for (const auto& [id, node] : sandSupportNodes) {
            (void)id;
            if (node.isAnchor) ++anchorCount;
            else ++branchCount;
        }
        for (std::size_t i = 0; i < simulation.bodyCount(); ++i) {
            const auto* body = simulation.bodyAt(i);
            if (body == nullptr) continue;
            if (body->isStatic) ++staticBodies;
            else {
                ++dynamicBodies;
                if (body->isSleeping) ++sleepingBodies;
            }
        }
        std::ostringstream title;
        title << "BPS AGGREGATE | Nodes " << network.particleCount()
              << '/' << sandMaximumActiveParticles
              << " | Anchors " << anchorCount
              << " | Branches " << branchCount
              << " | Links " << network.linkCount()
              << " | DEM " << dynamicBodies << '+' << staticBodies
              << " | Sleep " << sleepingBodies
              << " | Geo " << sandGeometryById.size()
              << " | Dust " << dustRenderInstances.size()
              << " | Tri " << sandSurfaceVertices.size() / 3U
              << " | Contact " << sandLastStepDiagnostics.confirmedContacts
              << " | Pairs " << sandLastStepDiagnostics.solvedPairs;
        window.setTitle(title.str());
    }

'@
$text = Replace-Region $text '    void updateBpsDebugTitle() {' '    void updateCameraMovement(' $newDebug
$newInit = @'
    [[nodiscard]] bool initializeBpsNextSand() {
        using namespace ::yw::physics::bpsnext;
        (void)sandArena.clear(sandBridge);
        sandBridge.clear();
        sandSurfaceColliderIds.clear();
        sandSurfaceColliderGeneration = 0U;
        sandParticles.clear();
        sandGeometryById.clear();
        sandSupportNodes.clear();
        sandBranchRestLengths.clear();
        sandCommittedHeightField.clear();
        sandWorkingHeightField.clear();
        sandSupportQuietSeconds = 0.0f;
        sandSupportDetailCooldown = 0.0f;
        sandSupportMonitoringArmed = false;
        sandCollisionRefinementActive = false;
        sandCollisionPatchCenter = {};
        sandGranularFlowCenter = {};
        sandGranularFlowRadius = 0.0f;
        sandGranularFlowRemainingSeconds = 0.0f;
        sandPhysicsAccumulator = 0.0f;
        debugTitleAccumulator = 0.0f;
        sandLastStepDiagnostics = {};
        nextSandParticleId = 1U;
        sandMaximumActiveParticles = maximumSandParticleCount;
        if (!makeIcosahedronGeometry(sandSupportGeometry)) {
            std::cerr << "[BPSNext] Could not build invisible BPS marker geometry.\n";
            return false;
        }
        constexpr float moundHeight = 3.00f;
        constexpr float moundSigma = 2.90f;
        const std::size_t sampleCount =
            static_cast<std::size_t>(sandSurfaceGridSizeX * sandSurfaceGridSizeZ);
        sandCommittedHeightField.assign(sampleCount, 0.0f);
        const float stepX = (sandSurfaceMaxX - sandSurfaceMinX) /
            static_cast<float>(sandSurfaceGridSizeX - 1);
        const float stepZ = (sandSurfaceMaxZ - sandSurfaceMinZ) /
            static_cast<float>(sandSurfaceGridSizeZ - 1);
        // Sand owns its continuous geometry and volume. This initial shape is
        // generated directly into the sand heightfield, never from BPS nodes.
        for (int z = 0; z < sandSurfaceGridSizeZ; ++z) {
            const float worldZ = sandSurfaceMinZ + static_cast<float>(z) * stepZ;
            for (int x = 0; x < sandSurfaceGridSizeX; ++x) {
                const float worldX = sandSurfaceMinX + static_cast<float>(x) * stepX;
                const float radiusSquared = worldX * worldX + worldZ * worldZ;
                sandCommittedHeightField[static_cast<std::size_t>(
                    z * sandSurfaceGridSizeX + x)] =
                    moundHeight * std::exp(
                        -0.5f * radiusSquared / (moundSigma * moundSigma));
            }
        }
        sandWorkingHeightField = sandCommittedHeightField;
        BPSSandArenaSettings arenaSettings;
        arenaSettings.firstStaticBodyId = 1000000000ULL;
        arenaSettings.floorHeight = 0.0f;
        arenaSettings.halfWidthX = 9.0f;
        arenaSettings.halfDepthZ = 9.0f;
        arenaSettings.floorThickness = 0.4f;
        arenaSettings.wallThickness = 0.4f;
        arenaSettings.wallHeight = 5.0f;
        if (sandArena.createRectangularArena(sandBridge, arenaSettings) !=
            BPSSandWorldError::None) {
            std::cerr << "[BPSNext] Static sand arena construction failed.\n";
            return false;
        }
        if (!addSandSupportNodes(
                {0.0f, 0.0f, 0.0f},
                initialSandSupportParticleCount, {1.0f, 0.0f, 0.0f})) {
            std::cerr << "[BPSNext] Initial BPS anchor network creation failed.\n";
            return false;
        }
        rebuildSandSurface();
        if (!updateSandSurfaceCollision()) {
            std::cerr << "[BPSNext] Initial continuous sand collider construction failed.\n";
            return false;
        }
        updateSandDustRenderData();
        std::cout << "[BPSNext] Independent continuous sand mound initialized"
                     " | height=" << moundHeight << " m\n";
        std::cout << "[BPSNext] BPS monitoring anchors="
                  << sandSupportNodes.size()
                  << " | local branch budget=" << maximumSandImpactDetailParticles
                  << " | maximum active BPS nodes=" << maximumSandParticleCount
                  << " | sand geometry independent from BPS\n";
        std::cout << "[BPSNext] DEM bodies=" << sandBridge.bodyCount()
                  << " | static arena bodies=" << sandArena.obstacleCount()
                  << " | fixed step=120 Hz\n";
        return true;
    }

'@
$text = Replace-Region $text '    [[nodiscard]] bool initializeBpsNextSand() {' '    [[nodiscard]] float sampleSandHeight(' $newInit
$newBpsCore = @'
    [[nodiscard]] bool connectSandSupportBranch(
        std::uint64_t idA, std::uint64_t idB) {
        if (idA == idB) return false;
        const auto* aParticle = sandParticles.network().findParticle(idA);
        const auto* bParticle = sandParticles.network().findParticle(idB);
        if (aParticle == nullptr || bParticle == nullptr) return false;
        const bool alreadyConnected = std::find(
            aParticle->neighborIds.begin(), aParticle->neighborIds.end(), idB) !=
            aParticle->neighborIds.end();
        if (!alreadyConnected && !sandParticles.network().connect(idA, idB)) {
            return false;
        }
        const auto a = sandSupportNodes.find(idA);
        const auto b = sandSupportNodes.find(idB);
        if (a == sandSupportNodes.end() || b == sandSupportNodes.end()) return false;
        const auto key = std::minmax(idA, idB);
        sandBranchRestLengths[{key.first, key.second}] =
            (b->second.referencePosition - a->second.referencePosition).length();
        return true;
    }

    [[nodiscard]] bool addSandSupportNodes(
        const Vec3& center, std::size_t requestedCount, const Vec3& preferredAxis) {
        using namespace ::yw::physics::bpsnext;
        const std::size_t currentCount = sandSupportNodes.size();
        const bool creatingAnchors = currentCount == 0U;
        if (requestedCount == 0U ||
            (creatingAnchors && requestedCount < minimumSandSupportParticleCount) ||
            (creatingAnchors && requestedCount > maximumSandBaseParticleCount) ||
            currentCount >= maximumSandParticleCount ||
            requestedCount > maximumSandParticleCount - currentCount ||
            sandCommittedHeightField.empty() ||
            !std::isfinite(center.x) || !std::isfinite(center.y) ||
            !std::isfinite(center.z)) return false;

        Vec3 axis{preferredAxis.x, 0.0f, preferredAxis.z};
        if (axis.lengthSquared() <= 1.0e-8f) axis = {1.0f, 0.0f, 0.0f};
        axis = axis.normalized();
        Vec3 side = cross({0.0f, 1.0f, 0.0f}, axis).normalized();
        if (side.lengthSquared() <= 1.0e-8f) side = {0.0f, 0.0f, 1.0f};

        std::vector<Vec3> positions;
        positions.reserve(requestedCount);
        if (creatingAnchors) {
            // Derive principal axes from the actual sand footprint.
            const float stepX = (sandSurfaceMaxX - sandSurfaceMinX) /
                static_cast<float>(sandSurfaceGridSizeX - 1);
            const float stepZ = (sandSurfaceMaxZ - sandSurfaceMinZ) /
                static_cast<float>(sandSurfaceGridSizeZ - 1);
            double weightSum = 0.0;
            double meanX = 0.0;
            double meanZ = 0.0;
            for (int z = 0; z < sandSurfaceGridSizeZ; ++z) {
                const float worldZ = sandSurfaceMinZ + static_cast<float>(z) * stepZ;
                for (int x = 0; x < sandSurfaceGridSizeX; ++x) {
                    const float worldX = sandSurfaceMinX + static_cast<float>(x) * stepX;
                    const float weight = std::max(0.0f, sandCommittedHeightField[
                        static_cast<std::size_t>(z * sandSurfaceGridSizeX + x)]);
                    weightSum += weight;
                    meanX += static_cast<double>(worldX) * weight;
                    meanZ += static_cast<double>(worldZ) * weight;
                }
            }
            if (weightSum <= 1.0e-8) return false;
            meanX /= weightSum;
            meanZ /= weightSum;
            double xx = 0.0;
            double zz = 0.0;
            double xz = 0.0;
            for (int z = 0; z < sandSurfaceGridSizeZ; ++z) {
                const float worldZ = sandSurfaceMinZ + static_cast<float>(z) * stepZ;
                for (int x = 0; x < sandSurfaceGridSizeX; ++x) {
                    const float worldX = sandSurfaceMinX + static_cast<float>(x) * stepX;
                    const double dx = worldX - meanX;
                    const double dz = worldZ - meanZ;
                    const double weight = std::max(0.0f, sandCommittedHeightField[
                        static_cast<std::size_t>(z * sandSurfaceGridSizeX + x)]);
                    xx += dx * dx * weight;
                    zz += dz * dz * weight;
                    xz += dx * dz * weight;
                }
            }
            xx /= weightSum;
            zz /= weightSum;
            xz /= weightSum;
            const double anisotropy = std::sqrt(
                std::max(0.0, (xx - zz) * (xx - zz) + 4.0 * xz * xz));
            const double angle = anisotropy > 1.0e-6
                ? 0.5 * std::atan2(2.0 * xz, xx - zz) : 0.0;
            axis = {static_cast<float>(std::cos(angle)), 0.0f,
                    static_cast<float>(std::sin(angle))};
            side = {-axis.z, 0.0f, axis.x};
            const double majorVariance = 0.5 * (xx + zz + anisotropy);
            const float footprintRadius = std::clamp(
                2.0f * static_cast<float>(std::sqrt(std::max(majorVariance, 0.01))),
                0.8f, 5.5f);
            const Vec3 centroid{
                static_cast<float>(meanX), 0.0f, static_cast<float>(meanZ)};
            const std::array<std::array<float, 2>, 10> anchorPattern{{
                {{0.00f, 0.00f}},
                {{-0.38f, 0.00f}}, {{0.38f, 0.00f}},
                {{0.00f, -0.38f}}, {{0.00f, 0.38f}},
                {{-0.70f, -0.70f}}, {{0.70f, -0.70f}},
                {{-0.70f, 0.70f}}, {{0.70f, 0.70f}},
                {{0.95f, 0.00f}}
            }};
            for (std::size_t i = 0; i < requestedCount; ++i) {
                positions.push_back(centroid +
                    axis * (anchorPattern[i][0] * footprintRadius) +
                    side * (anchorPattern[i][1] * footprintRadius));
            }
        } else {
            // Local branches are concentrated around the disturbed region.
            constexpr float goldenAngle = 2.39996323f;
            constexpr float innerRadius = 0.16f;
            constexpr float outerRadius = 1.20f;
            for (std::size_t i = 0U; i < requestedCount; ++i) {
                const float t = (static_cast<float>(i) + 0.5f) /
                    static_cast<float>(requestedCount);
                const float radius = innerRadius +
                    (outerRadius - innerRadius) * std::sqrt(t);
                const float angle = goldenAngle * static_cast<float>(i);
                positions.push_back(center +
                    axis * (radius * std::cos(angle)) +
                    side * (radius * std::sin(angle)));
            }
        }

        constexpr float helperRadiusMeters = 0.04f;
        constexpr float helperMassKg = 0.12f;
        constexpr float helperVolumeM3 =
            4.0f / 3.0f * 3.14159265358979323846f *
            helperRadiusMeters * helperRadiusMeters * helperRadiusMeters;
        const std::vector<std::uint64_t> existingIds =
            sandParticles.network().particleIds();
        std::vector<BPSParticleSeed> seeds;
        std::vector<std::uint64_t> newIds;
        seeds.reserve(requestedCount);
        newIds.reserve(requestedCount);
        for (const Vec3& markerPosition : positions) {
            const float x = markerPosition.x;
            const float z = markerPosition.z;
            const float y = sampleSandHeight(sandWorkingHeightField, x, z) + 0.13f;
            BPSParticleState state;
            state.position = {x, y, z};
            state.orientation = {};
            state.massKg = helperMassKg;
            state.solidVolumeM3 = helperVolumeM3;
            const std::uint64_t id = nextSandParticleId++;
            seeds.push_back({id, state});
            newIds.push_back(id);
        }
        if (!sandParticles.addInitialParticles(seeds)) {
            std::cerr << "[BPSNext] Could not add BPS support/branch nodes.\n";
            return false;
        }

        bool registrationOk = true;
        for (const BPSParticleSeed& seed : seeds) {
            if (!sandBridge.registerParticleGeometry(
                    sandParticles, seed.id, sandSupportGeometry)) {
                registrationOk = false;
                break;
            }
            sandGeometryById.emplace(seed.id, sandSupportGeometry);
            sandSupportNodes.emplace(seed.id, SandSupportNode{
                seed.state.position, seed.state.linearVelocity,
                creatingAnchors ? 0.55f : 0.24f, creatingAnchors});
        }
        if (registrationOk) {
            std::vector<std::uint64_t> candidates = existingIds;
            for (std::size_t i = 0; i < newIds.size(); ++i) {
                if (creatingAnchors && i == 0U) {
                    candidates.push_back(newIds[i]);
                    continue;
                }
                std::uint64_t nearestId = 0U;
                float nearestDistanceSquared = std::numeric_limits<float>::max();
                const Vec3 p = sandSupportNodes.at(newIds[i]).referencePosition;
                for (const std::uint64_t candidateId : candidates) {
                    const auto candidate = sandSupportNodes.find(candidateId);
                    if (candidate == sandSupportNodes.end()) continue;
                    const float distanceSquared =
                        (candidate->second.referencePosition - p).lengthSquared();
                    if (distanceSquared < nearestDistanceSquared) {
                        nearestDistanceSquared = distanceSquared;
                        nearestId = candidateId;
                    }
                }
                if (nearestId == 0U ||
                    !connectSandSupportBranch(nearestId, newIds[i])) {
                    registrationOk = false;
                    break;
                }
                candidates.push_back(newIds[i]);
            }
        }
        const auto rollbackNodes = [&]() {
            for (const std::uint64_t id : newIds) {
                (void)sandParticles.network().removeParticle(id);
                sandSupportNodes.erase(id);
                sandGeometryById.erase(id);
            }
            for (auto it = sandBranchRestLengths.begin();
                 it != sandBranchRestLengths.end();) {
                const bool touchesNew =
                    std::find(newIds.begin(), newIds.end(), it->first.first) != newIds.end() ||
                    std::find(newIds.begin(), newIds.end(), it->first.second) != newIds.end();
                if (touchesNew) it = sandBranchRestLengths.erase(it);
                else ++it;
            }
            (void)sandBridge.synchronize(sandParticles);
        };
        if (!registrationOk) {
            rollbackNodes();
            std::cerr << "[BPSNext] BPS anchor/branch topology construction failed.\n";
            return false;
        }
        const BPSDemBridgeError syncError = sandBridge.synchronize(sandParticles);
        if (syncError != BPSDemBridgeError::None) {
            rollbackNodes();
            std::cerr << "[BPSNext] BPS marker DEM synchronization failed; error="
                      << static_cast<int>(syncError) << '\n';
            return false;
        }
        sandSupportQuietSeconds = 0.0f;
        sandSupportDetailCooldown = 0.30f;
        return true;
    }

    void rebaseSandAnchorReferences() {
        for (auto& [id, node] : sandSupportNodes) {
            if (!node.isAnchor) continue;
            const auto* body = sandBridge.findBody(id);
            if (body == nullptr) continue;
            node.referencePosition = body->motion.position;
            node.lastObservedVelocity = body->motion.linearVelocity;
        }
    }

    void removeSandSupportBranches() {
        std::vector<std::uint64_t> branchIds;
        for (const auto& [id, node] : sandSupportNodes) {
            if (!node.isAnchor) branchIds.push_back(id);
        }
        for (const std::uint64_t id : branchIds) {
            (void)sandParticles.network().removeParticle(id);
            sandSupportNodes.erase(id);
            sandGeometryById.erase(id);
        }
        for (auto it = sandBranchRestLengths.begin();
             it != sandBranchRestLengths.end();) {
            const bool endpointRemoved =
                std::find(branchIds.begin(), branchIds.end(), it->first.first) != branchIds.end() ||
                std::find(branchIds.begin(), branchIds.end(), it->first.second) != branchIds.end();
            if (endpointRemoved) it = sandBranchRestLengths.erase(it);
            else ++it;
        }
        const auto syncError = sandBridge.synchronize(sandParticles);
        if (syncError != ::yw::physics::bpsnext::BPSDemBridgeError::None) {
            std::cerr << "[BPSNext] Could not prune temporary BPS branches; simulation paused.\n";
            simulationPaused = true;
            return;
        }
        rebaseSandAnchorReferences();
        sandCollisionRefinementActive = false;
        sandSupportQuietSeconds = 0.0f;
        sandSupportDetailCooldown = 0.0f;
    }

    void updateSandSupportLifecycle(float deltaTime) {
        if (sandSupportNodes.empty()) return;
        const float safeDelta = std::max(deltaTime, 1.0e-4f);
        sandSupportDetailCooldown = std::max(
            0.0f, sandSupportDetailCooldown - safeDelta);
        float maximumSpeed = 0.0f;
        float maximumAcceleration = 0.0f;
        float maximumDisplacement = 0.0f;
        float maximumShearSpeed = 0.0f;
        std::uint64_t fastestParticleId = 0U;
        Vec3 fastestPosition{};
        Vec3 fastestVelocity{};
        for (auto& [id, node] : sandSupportNodes) {
            const auto* body = sandBridge.findBody(id);
            if (body == nullptr) continue;
            const Vec3 velocity = body->motion.linearVelocity;
            const float speed = velocity.length();
            const float acceleration =
                (velocity - node.lastObservedVelocity).length() / safeDelta;
            const float displacement =
                (body->motion.position - node.referencePosition).length();
            node.lastObservedVelocity = velocity;
            maximumAcceleration = std::max(maximumAcceleration, acceleration);
            maximumDisplacement = std::max(maximumDisplacement, displacement);
            if (speed > maximumSpeed) {
                maximumSpeed = speed;
                fastestParticleId = id;
                fastestPosition = body->motion.position;
                fastestVelocity = velocity;
            }
        }
        const auto& network = sandParticles.network();
        for (const std::uint64_t id : network.particleIds()) {
            const auto* particle = network.findParticle(id);
            const auto* bodyA = sandBridge.findBody(id);
            if (particle == nullptr || bodyA == nullptr) continue;
            for (const std::uint64_t neighborId : particle->neighborIds) {
                if (neighborId <= id) continue;
                const auto* bodyB = sandBridge.findBody(neighborId);
                if (bodyB == nullptr) continue;
                const Vec3 relative =
                    bodyA->motion.linearVelocity - bodyB->motion.linearVelocity;
                maximumShearSpeed = std::max(
                    maximumShearSpeed, std::sqrt(
                        relative.x * relative.x + relative.z * relative.z));
            }
        }

        constexpr float stableSpeedThreshold = 0.055f;
        constexpr float stableDurationSeconds = 3.50f;
        if (!sandSupportMonitoringArmed) {
            if (maximumSpeed <= stableSpeedThreshold) {
                sandSupportQuietSeconds += safeDelta;
            } else {
                sandSupportQuietSeconds = 0.0f;
            }
            if (sandSupportQuietSeconds >= 0.85f) {
                sandSupportMonitoringArmed = true;
                sandSupportQuietSeconds = 0.0f;
                rebaseSandAnchorReferences();
            }
            return;
        }

        const bool disturbed =
            maximumSpeed >= 0.10f ||
            maximumAcceleration >= 2.0f ||
            maximumShearSpeed >= 0.10f ||
            (maximumDisplacement >= 0.035f && maximumSpeed >= 0.035f);
        if (disturbed) {
            sandSupportQuietSeconds = 0.0f;
            const std::size_t anchorCount = static_cast<std::size_t>(
                std::count_if(sandSupportNodes.begin(), sandSupportNodes.end(),
                    [](const auto& item) { return item.second.isAnchor; }));
            const std::size_t branchCount = sandSupportNodes.size() - anchorCount;
            if (branchCount < impactSandDetailTarget &&
                sandSupportDetailCooldown <= 0.0f &&
                fastestParticleId != 0U) {
                Vec3 branchAxis{fastestVelocity.x, 0.0f, fastestVelocity.z};
                if (branchAxis.lengthSquared() <= 1.0e-8f) {
                    branchAxis = {fastestPosition.x, 0.0f, fastestPosition.z};
                }
                if (branchAxis.lengthSquared() <= 1.0e-8f)
                    branchAxis = {1.0f, 0.0f, 0.0f};
                const std::size_t count = std::min<std::size_t>(
                    8U, impactSandDetailTarget - branchCount);
                if (addSandSupportNodes(fastestPosition, count, branchAxis)) {
                    std::cout << "[BPSNext] Local BPS branching"
                              << " | anchors=" << anchorCount
                              << " | branches="
                              << sandSupportNodes.size() - anchorCount
                              << " | shear=" << maximumShearSpeed
                              << " | acceleration=" << maximumAcceleration
                              << '\n';
                }
            }
        } else {
            sandSupportQuietSeconds += safeDelta;
        }

        if (sandSupportQuietSeconds >= stableDurationSeconds) {
            if (sandSupportNodes.size() > maximumSandBaseParticleCount) {
                rebuildSandSurface();
                sandCommittedHeightField = sandWorkingHeightField;
                removeSandSupportBranches();
                if (!simulationPaused) {
                    rebuildSandSurface();
                    (void)updateSandSurfaceCollision();
                    std::cout << "[BPSNext] Stable again | temporary branches removed"
                              << " | anchors retained=" << sandSupportNodes.size()
                              << " | sand geometry preserved\n";
                }
            } else {
                rebaseSandAnchorReferences();
                sandSupportQuietSeconds = 0.0f;
            }
        }
    }

'@
$text = Replace-Region $text '    [[nodiscard]] bool addSandSupportNodes(' '    void rebuildSandSurface() {' $newBpsCore
$grainStart = '            if (node.isGrain) {'
$grainEnd = '            const Vec3 reference = node.referencePosition;'
$gs = $text.IndexOf($grainStart, [System.StringComparison]::Ordinal)
if ($gs -lt 0) { throw 'Grain-specific rebuild block not found.' }
$ge = $text.IndexOf($grainEnd, $gs, [System.StringComparison]::Ordinal)
if ($ge -lt 0) { throw 'Grain-specific rebuild block end not found.' }
$text = $text.Substring(0, $gs) + $grainEnd + $text.Substring($ge + $grainEnd.Length)
$rebuildStart = $text.IndexOf('    void rebuildSandSurface() {', [System.StringComparison]::Ordinal)
$nodeLoop = $text.IndexOf('for (const auto& [id, node] : sandSupportNodes)', $rebuildStart, [System.StringComparison]::Ordinal)
if ($rebuildStart -lt 0 -or $nodeLoop -lt 0) { throw 'Surface probe loop not found.' }
$openBrace = $text.IndexOf('{', $nodeLoop, [System.StringComparison]::Ordinal)
$insertAt = $openBrace + 1
$text = $text.Substring(0, $insertAt) + [Environment]::NewLine + '            if (!sandSupportMonitoringArmed) continue;' + $text.Substring($insertAt)
$newImpact = @'
    [[nodiscard]] bool trySandImpact() {
        using namespace ::yw::physics::bpsnext;
        const Vec3 direction = screenRay(
            static_cast<float>(windowWidth) * 0.5f,
            static_cast<float>(windowHeight) * 0.5f);
        Vec3 hitPoint{};
        if (!findSandSurfaceHit(camera.position, direction, hitPoint)) return false;
        if (sandSupportNodes.empty() &&
            !addSandSupportNodes(
                {0.0f, 0.0f, 0.0f},
                initialSandSupportParticleCount, {1.0f, 0.0f, 0.0f})) return false;

        sandSupportMonitoringArmed = true;
        rebaseSandAnchorReferences();
        applyGranularImpactCrater(hitPoint, 0.85f);
        sandWorkingHeightField = sandCommittedHeightField;
        sandCollisionPatchCenter = hitPoint;
        sandCollisionRefinementActive = true;
        if (!updateSandSurfaceCollision()) {
            sandCollisionRefinementActive = false;
            std::cerr << "[BPSNext] Local sand collision refinement failed.\n";
            return false;
        }

        const Vec3 impactAxis{direction.x, 0.0f, direction.z};
        const std::size_t anchorCount = static_cast<std::size_t>(
            std::count_if(sandSupportNodes.begin(), sandSupportNodes.end(),
                [](const auto& item) { return item.second.isAnchor; }));
        const std::size_t branchCount = sandSupportNodes.size() - anchorCount;
        if (branchCount < impactSandDetailTarget) {
            const std::size_t addCount = impactSandDetailTarget - branchCount;
            if (!addSandSupportNodes(hitPoint, addCount, impactAxis)) {
                std::cerr << "[BPSNext] Could not allocate local BPS impact branches.\n";
            }
        }

        const Vec3 anchorImpulse{
            direction.x * 0.06f, -0.10f, direction.z * 0.06f};
        float anchorWeightSum = 0.0f;
        std::vector<std::pair<std::uint64_t, float>> anchors;
        for (const auto& [id, node] : sandSupportNodes) {
            if (!node.isAnchor) continue;
            const auto* body = sandBridge.findBody(id);
            if (body == nullptr) continue;
            const float dx = body->motion.position.x - hitPoint.x;
            const float dz = body->motion.position.z - hitPoint.z;
            const float weight = std::exp(
                -0.5f * (dx * dx + dz * dz) / 9.0f);
            anchors.emplace_back(id, weight);
            anchorWeightSum += weight;
        }
        if (anchorWeightSum > 1.0e-6f) {
            for (const auto& [id, weight] : anchors) {
                const auto* body = sandBridge.findBody(id);
                if (body == nullptr) continue;
                const Vec3 point = body->motion.position - Vec3{0.0f, 0.015f, 0.0f};
                (void)sandBridge.applyImpulseAtPoint(
                    id, anchorImpulse * (weight / anchorWeightSum), point);
            }
        }

        const Vec3 branchImpulse{
            direction.x * 0.22f, -0.90f, direction.z * 0.22f};
        std::vector<std::pair<std::uint64_t, float>> affectedBranches;
        float branchWeightSum = 0.0f;
        for (const auto& [id, node] : sandSupportNodes) {
            if (node.isAnchor) continue;
            const auto* body = sandBridge.findBody(id);
            if (body == nullptr) continue;
            const float dx = body->motion.position.x - hitPoint.x;
            const float dz = body->motion.position.z - hitPoint.z;
            const float distanceSquared = dx * dx + dz * dz;
            if (distanceSquared > 1.65f * 1.65f) continue;
            const float weight = std::exp(
                -0.5f * distanceSquared / (0.72f * 0.72f));
            affectedBranches.emplace_back(id, weight);
            branchWeightSum += weight;
        }
        if (branchWeightSum > 1.0e-6f) {
            for (const auto& [id, weight] : affectedBranches) {
                const auto* body = sandBridge.findBody(id);
                if (body == nullptr) continue;
                const Vec3 radial{
                    body->motion.position.x - hitPoint.x,
                    0.0f,
                    body->motion.position.z - hitPoint.z};
                const Vec3 outward = radial.lengthSquared() > 1.0e-8f
                    ? radial.normalized() : Vec3{};
                const Vec3 impulse =
                    branchImpulse * (weight / branchWeightSum) +
                    outward * (0.12f * weight / branchWeightSum);
                const Vec3 applicationPoint = body->motion.position +
                    outward * 0.035f - Vec3{0.0f, 0.015f, 0.0f};
                (void)sandBridge.applyImpulseAtPoint(id, impulse, applicationPoint);
            }
        }

        sandSupportQuietSeconds = 0.0f;
        sandSurfaceRebuildAccumulator = 0.10f;
        rebuildSandSurface();
        updateSandDustRenderData();
        std::cout << "[BPSNext] Impact activated BPS locally"
                  << " | anchors=" << anchorCount
                  << " | local branches=" << sandSupportNodes.size() - anchorCount
                  << " | affected probes=" << affectedBranches.size()
                  << " | continuous sand field retained\n";
        return true;
    }

'@
$text = Replace-Region $text '    [[nodiscard]] bool trySandImpact() {' '    [[nodiscard]] GameObject3D& createBoxObject(' $newImpact
$text = [regex]::Replace($text, 'const float diameter = node\.isGrain\s*\?\s*std::max\(0\.012f, node\.influenceRadius \* 2\.0f\)\s*:\s*0\.12f;', 'const float diameter = node.isAnchor ? 0.14f : 0.09f;')
$text = $text.Replace('[Scene] Legacy SandLab scene + BPSNext convex-grain DEM backend.',
'[Scene] Continuous sand field + adaptive BPS support network.')
$text = $text.Replace('[Input] LMB: localized BPSNext impact/refinement | Free-fly camera: WASD + mouse.',
'[Input] LMB: localized sand impact + adaptive BPS branching | Free-fly camera: WASD + mouse.')
$text = [regex]::Replace($text, '(?m)^.*sandGrainPatchActive.*\r?\n', '')
$forbidden = @('sandGrainPatchActive','maximumSandGrainPatchParticles','spawnSandGrainPatch','retireSandSupportHelpers','removeSandSupportNetwork','node.isGrain','maximumSandParticleCount = 400U','sandSupportRefinementEnabled')
foreach ($token in $forbidden) {
  if ($text.Contains($token)) { throw "Stale architecture token remains: $token" }
}
[System.IO.File]::WriteAllText($path, $text, [System.Text.UTF8Encoding]::new($false))
Write-Output "BACKUP=$backupDir"
Write-Output "ENGINE_BYTES=$((Get-Item -LiteralPath $path).Length)"
Write-Output "ANCHOR_BRANCH_ARCHITECTURE_REWRITTEN=True"
Write-Output "SAND_GEOMETRY_INITIALIZED_INDEPENDENTLY=True"
Write-Output "GRAIN_PATCH_PATH_REMOVED=True"
