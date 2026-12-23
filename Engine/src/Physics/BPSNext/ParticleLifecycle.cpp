#include "YourWorld/Physics/BPSNext/ParticleLifecycle.hpp"
#include <algorithm>
#include <limits>
#include <unordered_set>
#include <utility>
namespace yw::physics::bpsnext {
namespace {
bool addWouldOverflow(std::size_t a,std::size_t b) noexcept {
    return b>std::numeric_limits<std::size_t>::max()-a;
}
bool subtractFloor(std::size_t& total,std::size_t value) noexcept {
    if(value>total) return false;
    total-=value;return true;
}
bool multiplyWouldOverflow(std::size_t a,std::size_t b) noexcept {
    return a!=0U&&b>std::numeric_limits<std::size_t>::max()/a;
}
bool footprintByteCount(
    const BPSGeometryFootprint& footprint,std::size_t& output) noexcept {
    if(multiplyWouldOverflow(footprint.vertexCount,sizeof(Vec3))||
       multiplyWouldOverflow(footprint.triangleCount,sizeof(Triangle)))
        return false;
    const std::size_t vertexBytes=footprint.vertexCount*sizeof(Vec3);
    const std::size_t triangleBytes=footprint.triangleCount*sizeof(Triangle);
    if(addWouldOverflow(vertexBytes,triangleBytes)) return false;
    const std::size_t minimum=vertexBytes+triangleBytes;
    output=footprint.estimatedBytes==0U?minimum:footprint.estimatedBytes;
    return output>=minimum;
}
}
BPSParticleLifecycleManager::BPSParticleLifecycleManager(
    const BPSParticleLifecycleSettings& settings)
    :settings_(settings),nextParticleId_(settings.firstGeneratedParticleId) {}
bool BPSParticleLifecycleManager::validSettings() const noexcept {
    return settings_.firstGeneratedParticleId!=0U&&
        settings_.maximumActiveParticles>0U&&
        settings_.maximumGeometryVertices>0U&&
        settings_.maximumGeometryTriangles>0U&&
        settings_.maximumEstimatedGeometryBytes>0U&&
        settings_.maximumSplitsPerFrame>0U&&
        settings_.maximumMergesPerFrame>0U&&
        settings_.maximumChildrenPerBranch>=2U&&
        settings_.maximumChildrenPerBranch<=64U;
}
bool BPSParticleLifecycleManager::validFootprint(
    const BPSGeometryFootprint& footprint) const noexcept {
    if(footprint.particleId==0U||footprint.vertexCount<4U||
       footprint.triangleCount<4U) return false;
    std::size_t bytes=0U;
    return footprintByteCount(footprint,bytes);
}
BPSLifecycleError BPSParticleLifecycleManager::checkTotals(
    std::size_t particles,std::size_t vertices,
    std::size_t triangles,std::size_t bytes) const noexcept {
    if(particles>settings_.maximumActiveParticles)
        return BPSLifecycleError::ParticleBudgetExceeded;
    if(vertices>settings_.maximumGeometryVertices)
        return BPSLifecycleError::GeometryVertexBudgetExceeded;
    if(triangles>settings_.maximumGeometryTriangles)
        return BPSLifecycleError::GeometryTriangleBudgetExceeded;
    if(bytes>settings_.maximumEstimatedGeometryBytes)
        return BPSLifecycleError::GeometryMemoryBudgetExceeded;
    return BPSLifecycleError::None;
}
BPSLifecycleError BPSParticleLifecycleManager::initialize(
    const BPSParticleSystem& particleSystem,
    const std::vector<BPSGeometryFootprint>& activeGeometry) {
    if(initialized_) return BPSLifecycleError::AlreadyInitialized;
    if(!validSettings()) return BPSLifecycleError::InvalidSettings;
    const auto networkStats=particleSystem.network().inspect();
    if(!networkStats.valid||!particleSystem.lineage().inspect())
        return BPSLifecycleError::InvalidNetwork;
    const auto activeIds=particleSystem.network().particleIds();
    if(activeIds.size()!=activeGeometry.size())
        return BPSLifecycleError::InvalidGeometryFootprint;
    std::unordered_map<std::uint64_t,Footprint> newActive;
    std::unordered_set<std::uint64_t> newKnown;
    newActive.reserve(activeGeometry.size());
    const auto lineageIds=particleSystem.lineage().knownParticleIds();
    newKnown.reserve(lineageIds.size()+activeGeometry.size());
    for(const std::uint64_t id:lineageIds) newKnown.insert(id);
    std::size_t vertices=0U,triangles=0U,bytes=0U;
    for(const auto& item:activeGeometry) {
        if(!validFootprint(item)||!newKnown.contains(item.particleId)||
           !newActive.emplace(item.particleId,Footprint{
                item.vertexCount,item.triangleCount,
                item.estimatedBytes==0U?
                    item.vertexCount*sizeof(Vec3)+
                    item.triangleCount*sizeof(Triangle):
                    item.estimatedBytes}).second) {
            return BPSLifecycleError::InvalidGeometryFootprint;
        }
        if(addWouldOverflow(vertices,item.vertexCount)||
           addWouldOverflow(triangles,item.triangleCount)||
           addWouldOverflow(bytes,newActive.at(item.particleId).bytes))
            return BPSLifecycleError::GeometryMemoryBudgetExceeded;
        vertices+=item.vertexCount;
        triangles+=item.triangleCount;
        bytes+=newActive.at(item.particleId).bytes;
    }
    for(const std::uint64_t id:activeIds)
        if(!newActive.contains(id)) return BPSLifecycleError::InvalidGeometryFootprint;
    const auto budget=checkTotals(newActive.size(),vertices,triangles,bytes);
    if(budget!=BPSLifecycleError::None) return budget;

    active_=std::move(newActive);
    knownIds_=std::move(newKnown);
    geometryVertices_=vertices;
    geometryTriangles_=triangles;
    estimatedGeometryBytes_=bytes;

    std::uint64_t maximumKnown=0U;
    for(const std::uint64_t id:lineageIds) maximumKnown=std::max(maximumKnown,id);
    if(maximumKnown>=nextParticleId_) {
        if(maximumKnown==std::numeric_limits<std::uint64_t>::max())
            idSpaceExhausted_=true;
        else
            nextParticleId_=maximumKnown+1U;
    }
    initialized_=true;
    return BPSLifecycleError::None;
}
bool BPSParticleLifecycleManager::beginFrame(
    std::uint64_t frameIndex) noexcept {
    if(!initialized_||frameIndex<frameIndex_) return false;
    if(frameIndex>frameIndex_) {
        frameIndex_=frameIndex;
        splitsThisFrame_=0U;
        mergesThisFrame_=0U;
    }
    return true;
}
bool BPSParticleLifecycleManager::allocateParticleIds(
    std::size_t count,std::vector<std::uint64_t>& outputIds) {
    outputIds.clear();
    if(!initialized_||count==0U||idSpaceExhausted_) return false;
    std::vector<std::uint64_t> allocated;
    allocated.reserve(count);
    std::uint64_t candidate=nextParticleId_;
    bool exhaustedAfter=false;
    for(std::size_t i=0;i<count;++i) {
        while(knownIds_.contains(candidate)||reservedIds_.contains(candidate)) {
            if(candidate==std::numeric_limits<std::uint64_t>::max()) {
                return false;
            }
            ++candidate;
        }
        allocated.push_back(candidate);
        if(candidate==std::numeric_limits<std::uint64_t>::max()) {
            exhaustedAfter=true;
            if(i+1U<count) return false;
        } else {
            ++candidate;
        }
    }
    reservedIds_.reserve(reservedIds_.size()+allocated.size());
    for(const auto id:allocated) reservedIds_.insert(id);
    nextParticleId_=candidate;
    idSpaceExhausted_=exhaustedAfter;
    outputIds=std::move(allocated);
    return true;
}
bool BPSParticleLifecycleManager::abandonReservedParticleIds(
    const std::vector<std::uint64_t>& particleIds) {
    if(!initialized_||particleIds.empty()) return false;
    std::unordered_set<std::uint64_t> unique;
    unique.reserve(particleIds.size());
    for(const std::uint64_t id:particleIds) {
        if(id==0U||!reservedIds_.contains(id)||!unique.insert(id).second)
            return false;
    }
    knownIds_.reserve(knownIds_.size()+particleIds.size());
    for(const std::uint64_t id:particleIds) {
        reservedIds_.erase(id);
        knownIds_.insert(id);
    }
    return true;
}
BPSLifecycleError BPSParticleLifecycleManager::checkBranch(
    std::uint64_t parentId,
    const std::vector<BPSGeometryFootprint>& children) const {
    if(!initialized_) return BPSLifecycleError::NotInitialized;
    if(parentId==0U||!active_.contains(parentId))
        return BPSLifecycleError::UnknownParticle;
    if(children.size()<2U||children.size()>settings_.maximumChildrenPerBranch)
        return BPSLifecycleError::InvalidBranchRequest;
    if(splitsThisFrame_>=settings_.maximumSplitsPerFrame)
        return BPSLifecycleError::SplitBudgetExceeded;

    std::unordered_set<std::uint64_t> ids;
    std::size_t addVertices=0U,addTriangles=0U,addBytes=0U;
    for(const auto& child:children) {
        if(!validFootprint(child)||child.particleId==parentId||
           knownIds_.contains(child.particleId)&&
             !reservedIds_.contains(child.particleId)||
           active_.contains(child.particleId)||
           !ids.insert(child.particleId).second)
            return BPSLifecycleError::InvalidBranchRequest;
        const std::size_t bytes=child.estimatedBytes==0U?
            child.vertexCount*sizeof(Vec3)+child.triangleCount*sizeof(Triangle):
            child.estimatedBytes;
        if(addWouldOverflow(addVertices,child.vertexCount)||
           addWouldOverflow(addTriangles,child.triangleCount)||
           addWouldOverflow(addBytes,bytes))
            return BPSLifecycleError::GeometryMemoryBudgetExceeded;
        addVertices+=child.vertexCount;
        addTriangles+=child.triangleCount;
        addBytes+=bytes;
    }
    const auto& parent=active_.at(parentId);
    std::size_t vertices=geometryVertices_,triangles=geometryTriangles_,
        bytes=estimatedGeometryBytes_;
    if(!subtractFloor(vertices,parent.vertices)||
       !subtractFloor(triangles,parent.triangles)||
       !subtractFloor(bytes,parent.bytes))
        return BPSLifecycleError::InvalidNetwork;
    if(addWouldOverflow(vertices,addVertices)||
       addWouldOverflow(triangles,addTriangles)||
       addWouldOverflow(bytes,addBytes))
        return BPSLifecycleError::GeometryMemoryBudgetExceeded;
    return checkTotals(active_.size()-1U+children.size(),
        vertices+addVertices,triangles+addTriangles,bytes+addBytes);
}
bool BPSParticleLifecycleManager::canCommitBranch(
    std::uint64_t parentId,
    const std::vector<BPSGeometryFootprint>& children,
    BPSLifecycleError* error) const {
    const auto result=checkBranch(parentId,children);
    if(error!=nullptr) *error=result;
    return result==BPSLifecycleError::None;
}
BPSLifecycleError BPSParticleLifecycleManager::commitBranch(
    std::uint64_t parentId,
    const std::vector<BPSGeometryFootprint>& children) {
    const auto check=checkBranch(parentId,children);
    if(check!=BPSLifecycleError::None) return check;
    auto candidate=active_;
    const Footprint parent=candidate.at(parentId);
    candidate.erase(parentId);
    for(const auto& child:children) {
        const std::size_t bytes=child.estimatedBytes==0U?
            child.vertexCount*sizeof(Vec3)+child.triangleCount*sizeof(Triangle):
            child.estimatedBytes;
        candidate.emplace(child.particleId,Footprint{
            child.vertexCount,child.triangleCount,bytes});
    }
    std::size_t vertices=geometryVertices_-parent.vertices;
    std::size_t triangles=geometryTriangles_-parent.triangles;
    std::size_t bytes=estimatedGeometryBytes_-parent.bytes;
    for(const auto& child:children) {
        vertices+=child.vertexCount;triangles+=child.triangleCount;
        bytes+=child.estimatedBytes==0U?
            child.vertexCount*sizeof(Vec3)+child.triangleCount*sizeof(Triangle):
            child.estimatedBytes;
    }
    active_=std::move(candidate);
    geometryVertices_=vertices;geometryTriangles_=triangles;
    estimatedGeometryBytes_=bytes;++splitsThisFrame_;
    for(const auto& child:children) {
        knownIds_.insert(child.particleId);
        reservedIds_.erase(child.particleId);
    }
    return BPSLifecycleError::None;
}
BPSLifecycleError BPSParticleLifecycleManager::checkMerge(
    std::uint64_t sourceAId,std::uint64_t sourceBId,
    const BPSGeometryFootprint& merged) const noexcept {
    if(!initialized_) return BPSLifecycleError::NotInitialized;
    if(sourceAId==0U||sourceBId==0U||sourceAId==sourceBId||
       !active_.contains(sourceAId)||!active_.contains(sourceBId))
        return BPSLifecycleError::UnknownParticle;
    if(!validFootprint(merged)||merged.particleId==sourceAId||
       merged.particleId==sourceBId||
       (knownIds_.contains(merged.particleId)&&
         !reservedIds_.contains(merged.particleId))||
       active_.contains(merged.particleId))
        return BPSLifecycleError::InvalidMergeRequest;
    if(mergesThisFrame_>=settings_.maximumMergesPerFrame)
        return BPSLifecycleError::MergeBudgetExceeded;
    const auto& a=active_.at(sourceAId);const auto& b=active_.at(sourceBId);
    std::size_t vertices=geometryVertices_,triangles=geometryTriangles_,
        bytes=estimatedGeometryBytes_;
    if(!subtractFloor(vertices,a.vertices)||!subtractFloor(vertices,b.vertices)||
       !subtractFloor(triangles,a.triangles)||!subtractFloor(triangles,b.triangles)||
       !subtractFloor(bytes,a.bytes)||!subtractFloor(bytes,b.bytes))
        return BPSLifecycleError::InvalidNetwork;
    const std::size_t mergedBytes=merged.estimatedBytes==0U?
        merged.vertexCount*sizeof(Vec3)+merged.triangleCount*sizeof(Triangle):
        merged.estimatedBytes;
    if(addWouldOverflow(vertices,merged.vertexCount)||
       addWouldOverflow(triangles,merged.triangleCount)||
       addWouldOverflow(bytes,mergedBytes))
        return BPSLifecycleError::GeometryMemoryBudgetExceeded;
    return checkTotals(active_.size()-1U,vertices+merged.vertexCount,
        triangles+merged.triangleCount,bytes+mergedBytes);
}
bool BPSParticleLifecycleManager::canCommitMerge(
    std::uint64_t sourceAId,std::uint64_t sourceBId,
    const BPSGeometryFootprint& merged,BPSLifecycleError* error) const noexcept {
    const auto result=checkMerge(sourceAId,sourceBId,merged);
    if(error!=nullptr) *error=result;
    return result==BPSLifecycleError::None;
}
BPSLifecycleError BPSParticleLifecycleManager::commitMerge(
    std::uint64_t sourceAId,std::uint64_t sourceBId,
    const BPSGeometryFootprint& merged) {
    const auto check=checkMerge(sourceAId,sourceBId,merged);
    if(check!=BPSLifecycleError::None) return check;
    auto candidate=active_;
    candidate.erase(sourceAId);candidate.erase(sourceBId);
    const std::size_t mergedBytes=merged.estimatedBytes==0U?
        merged.vertexCount*sizeof(Vec3)+merged.triangleCount*sizeof(Triangle):
        merged.estimatedBytes;
    candidate.emplace(merged.particleId,Footprint{
        merged.vertexCount,merged.triangleCount,mergedBytes});
    const auto& a=active_.at(sourceAId);const auto& b=active_.at(sourceBId);
    const std::size_t vertices=geometryVertices_-a.vertices-b.vertices+
        merged.vertexCount;
    const std::size_t triangles=geometryTriangles_-a.triangles-b.triangles+
        merged.triangleCount;
    const std::size_t bytes=estimatedGeometryBytes_-a.bytes-b.bytes+
        mergedBytes;
    active_=std::move(candidate);
    geometryVertices_=vertices;geometryTriangles_=triangles;
    estimatedGeometryBytes_=bytes;++mergesThisFrame_;
    knownIds_.insert(merged.particleId);
    reservedIds_.erase(merged.particleId);
    return BPSLifecycleError::None;
}
bool BPSParticleLifecycleManager::isActive(
    std::uint64_t particleId) const noexcept {
    return active_.contains(particleId);
}
bool BPSParticleLifecycleManager::wasAllocated(
    std::uint64_t particleId) const noexcept {
    return knownIds_.contains(particleId)||reservedIds_.contains(particleId);
}
bool BPSParticleLifecycleManager::validateAgainst(
    const BPSParticleSystem& particleSystem) const {
    if(!initialized_||!particleSystem.network().inspect().valid||
       !particleSystem.lineage().inspect()) return false;
    const auto ids=particleSystem.network().particleIds();
    if(ids.size()!=active_.size()) return false;
    for(const std::uint64_t id:ids) {
        if(!active_.contains(id)||!knownIds_.contains(id)) return false;
    }
    for(const auto& [id,footprint]:active_) {
        (void)footprint;
        if(particleSystem.findParticle(id)==nullptr) return false;
    }
    return true;
}
BPSParticleLifecycleStats BPSParticleLifecycleManager::inspect() const noexcept {
    BPSParticleLifecycleStats result;
    result.activeParticleCount=active_.size();
    result.geometryVertexCount=geometryVertices_;
    result.geometryTriangleCount=geometryTriangles_;
    result.estimatedGeometryBytes=estimatedGeometryBytes_;
    result.splitsThisFrame=splitsThisFrame_;
    result.mergesThisFrame=mergesThisFrame_;
    result.reservedParticleIdCount=reservedIds_.size();
    result.frameIndex=frameIndex_;
    if(!initialized_) {
        result.error=BPSLifecycleError::NotInitialized;return result;
    }
    const auto budget=checkTotals(active_.size(),geometryVertices_,
        geometryTriangles_,estimatedGeometryBytes_);
    result.error=budget;result.valid=budget==BPSLifecycleError::None;
    return result;
}
void BPSParticleLifecycleManager::clear() noexcept {
    active_.clear();knownIds_.clear();reservedIds_.clear();
    geometryVertices_=0U;geometryTriangles_=0U;estimatedGeometryBytes_=0U;
    splitsThisFrame_=0U;mergesThisFrame_=0U;frameIndex_=0U;
    nextParticleId_=settings_.firstGeneratedParticleId;
    idSpaceExhausted_=false;initialized_=false;
}
} // namespace yw::physics::bpsnext
