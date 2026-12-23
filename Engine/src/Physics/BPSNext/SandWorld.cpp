#include "YourWorld/Physics/BPSNext/SandWorld.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>
namespace yw::physics::bpsnext {
namespace {
constexpr std::array<Triangle,12> kBoxFaces{{
    {0,2,1},{0,3,2},{4,5,6},{4,6,7},{0,4,7},{0,7,3},
    {1,2,6},{1,6,5},{0,1,5},{0,5,4},{3,7,6},{3,6,2}
}};
bool finite(const Vec3& value) noexcept {
    return std::isfinite(value.x)&&std::isfinite(value.y)&&
        std::isfinite(value.z);
}
bool finite(const Quaternion& value) noexcept {
    return std::isfinite(value.w)&&std::isfinite(value.x)&&
        std::isfinite(value.y)&&std::isfinite(value.z);
}
bool makeBoxGeometry(
    const Vec3& halfExtents,ParticleGeometry& geometry) {
    const float x=halfExtents.x,y=halfExtents.y,z=halfExtents.z;
    std::vector<Vec3> vertices{
        {-x,-y,-z},{x,-y,-z},{x,y,-z},{-x,y,-z},
        {-x,-y,z},{x,-y,z},{x,y,z},{-x,y,z}
    };
    return geometry.buildConvex(std::move(vertices),
        std::vector<Triangle>(kBoxFaces.begin(),kBoxFaces.end()));
}
bool validArenaSettings(const BPSSandArenaSettings& s) noexcept {
    return std::isfinite(s.floorHeight)&&
        std::isfinite(s.halfWidthX)&&s.halfWidthX>0.0f&&
        std::isfinite(s.halfDepthZ)&&s.halfDepthZ>0.0f&&
        std::isfinite(s.floorThickness)&&s.floorThickness>0.0f&&
        std::isfinite(s.wallThickness)&&s.wallThickness>0.0f&&
        std::isfinite(s.wallHeight)&&s.wallHeight>0.0f&&
        finite(s.horizontalCenter)&&s.firstStaticBodyId!=0U;
}
}
bool BPSSandWorld::addBoxObstacle(
    BPSDemBridge& bridge,std::uint64_t bodyId,
    const Vec3& center,const Vec3& halfExtents,
    const Quaternion& orientation) {
    if(bodyId==0U||obstacleIds_.contains(bodyId)||
       !finite(center)||!finite(halfExtents)||
       halfExtents.x<=0.0f||halfExtents.y<=0.0f||
       halfExtents.z<=0.0f||!finite(orientation)) return false;
    const double volume=8.0*static_cast<double>(halfExtents.x)*
        halfExtents.y*halfExtents.z;
    if(!std::isfinite(volume)||volume<=0.0||
       volume>std::numeric_limits<float>::max()) return false;
    ParticleGeometry geometry;
    if(!makeBoxGeometry(halfExtents,geometry)) return false;
    if(!bridge.registerStaticBody(
        bodyId,geometry,center,static_cast<float>(volume),orientation))
        return false;
    obstacleIds_.insert(bodyId);
    return true;
}
bool BPSSandWorld::addConvexObstacle(
    BPSDemBridge& bridge,std::uint64_t bodyId,
    const ParticleGeometry& geometry,const Vec3& position,
    float solidVolumeM3,const Quaternion& orientation) {
    if(bodyId==0U||obstacleIds_.contains(bodyId)||
       !geometry.valid()||!finite(position)||!finite(orientation)||
       !std::isfinite(solidVolumeM3)||solidVolumeM3<=0.0f) return false;
    if(!bridge.registerStaticBody(
        bodyId,geometry,position,solidVolumeM3,orientation)) return false;
    obstacleIds_.insert(bodyId);
    return true;
}
bool BPSSandWorld::removeObstacle(
    BPSDemBridge& bridge,std::uint64_t bodyId) noexcept {
    if(!obstacleIds_.contains(bodyId)) return false;
    if(!bridge.removeStaticBody(bodyId)) return false;
    obstacleIds_.erase(bodyId);
    return true;
}
BPSSandWorldError BPSSandWorld::createRectangularArena(
    BPSDemBridge& bridge,const BPSSandArenaSettings& s) {
    if(!validArenaSettings(s)) return BPSSandWorldError::InvalidSettings;
    if(s.firstStaticBodyId>
       std::numeric_limits<std::uint64_t>::max()-4U)
        return BPSSandWorldError::StaticIdRangeOverflow;
    for(std::uint64_t i=0U;i<5U;++i)
        if(obstacleIds_.contains(s.firstStaticBodyId+i)||
           bridge.findBody(s.firstStaticBodyId+i)!=nullptr)
            return BPSSandWorldError::DuplicateObstacleId;

    const float floorY=s.floorHeight;
    const float t=s.wallThickness;
    const Vec3 floorCenter{
        s.horizontalCenter.x,floorY-s.floorThickness*0.5f,
        s.horizontalCenter.z};
    const Vec3 floorHalf{
        s.halfWidthX+t,s.floorThickness*0.5f,s.halfDepthZ+t};
    const float wallCenterY=floorY+s.wallHeight*0.5f;
    const Vec3 leftCenter{
        s.horizontalCenter.x-(s.halfWidthX+t*0.5f),
        wallCenterY,s.horizontalCenter.z};
    const Vec3 rightCenter{
        s.horizontalCenter.x+(s.halfWidthX+t*0.5f),
        wallCenterY,s.horizontalCenter.z};
    const Vec3 frontCenter{
        s.horizontalCenter.x,wallCenterY,
        s.horizontalCenter.z-(s.halfDepthZ+t*0.5f)};
    const Vec3 backCenter{
        s.horizontalCenter.x,wallCenterY,
        s.horizontalCenter.z+(s.halfDepthZ+t*0.5f)};
    const std::array<Vec3,5> centers{{
        floorCenter,leftCenter,rightCenter,frontCenter,backCenter
    }};
    const std::array<Vec3,5> extents{{
        floorHalf,
        {t*0.5f,s.wallHeight*0.5f,s.halfDepthZ},
        {t*0.5f,s.wallHeight*0.5f,s.halfDepthZ},
        {s.halfWidthX,s.wallHeight*0.5f,t*0.5f},
        {s.halfWidthX,s.wallHeight*0.5f,t*0.5f}
    }};
    std::vector<std::uint64_t> added;
    added.reserve(5U);
    for(std::size_t i=0U;i<5U;++i) {
        const std::uint64_t id=s.firstStaticBodyId+i;
        if(!addBoxObstacle(bridge,id,centers[i],extents[i])) {
            for(auto it=added.rbegin();it!=added.rend();++it)
                (void)removeObstacle(bridge,*it);
            return BPSSandWorldError::ArenaConstructionFailed;
        }
        added.push_back(id);
    }
    return BPSSandWorldError::None;
}
bool BPSSandWorld::clear(BPSDemBridge& bridge) noexcept {
    while(!obstacleIds_.empty()) {
        const std::uint64_t id=*obstacleIds_.begin();
        if(!removeObstacle(bridge,id)) return false;
    }
    return true;
}
std::vector<std::uint64_t> BPSSandWorld::obstacleIds() const {
    std::vector<std::uint64_t> result;
    result.reserve(obstacleIds_.size());
    for(const std::uint64_t id:obstacleIds_) result.push_back(id);
    std::sort(result.begin(),result.end());
    return result;
}
} // namespace yw::physics::bpsnext
