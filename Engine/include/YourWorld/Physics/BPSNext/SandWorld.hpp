#pragma once
#include "YourWorld/Physics/BPSNext/BPSDemBridge.hpp"
#include <cstddef>
#include <cstdint>
#include <unordered_set>
#include <vector>
namespace yw::physics::bpsnext {
struct BPSSandArenaSettings final {
    std::uint64_t firstStaticBodyId=1000000000ULL;
    Vec3 horizontalCenter{};
    float floorHeight=0.0f;
    float halfWidthX=4.0f;
    float halfDepthZ=4.0f;
    float floorThickness=0.2f;
    float wallThickness=0.2f;
    float wallHeight=3.0f;
};
enum class BPSSandWorldError : std::uint8_t {
    None=0U, InvalidSettings, StaticIdRangeOverflow,
    DuplicateObstacleId, InvalidBoxDimensions, InvalidGeometry,
    BridgeRegistrationFailed, StaticBodyRemovalFailed,
    ArenaConstructionFailed
};
// Manages fixed environment geometry. BPSDemBridge owns the mesh copies and
// SimulationWorld bodies; this class owns only their static IDs and layout.
class BPSSandWorld final {
public:
    [[nodiscard]] bool addBoxObstacle(
        BPSDemBridge& bridge,std::uint64_t bodyId,
        const Vec3& center,const Vec3& halfExtents,
        const Quaternion& orientation={});
    [[nodiscard]] bool addConvexObstacle(
        BPSDemBridge& bridge,std::uint64_t bodyId,
        const ParticleGeometry& geometry,const Vec3& position,
        float solidVolumeM3,const Quaternion& orientation={});
    [[nodiscard]] bool removeObstacle(
        BPSDemBridge& bridge,std::uint64_t bodyId) noexcept;
    [[nodiscard]] BPSSandWorldError createRectangularArena(
        BPSDemBridge& bridge,const BPSSandArenaSettings& settings);
    [[nodiscard]] bool clear(BPSDemBridge& bridge) noexcept;
    [[nodiscard]] bool contains(std::uint64_t bodyId) const noexcept {
        return obstacleIds_.contains(bodyId);
    }
    [[nodiscard]] std::size_t obstacleCount() const noexcept {
        return obstacleIds_.size();
    }
    [[nodiscard]] std::vector<std::uint64_t> obstacleIds() const;
private:
    std::unordered_set<std::uint64_t> obstacleIds_;
};
} // namespace yw::physics::bpsnext
