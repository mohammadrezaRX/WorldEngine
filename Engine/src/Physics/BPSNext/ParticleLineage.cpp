#include "YourWorld/Physics/BPSNext/ParticleLineage.hpp"
#include <algorithm>
#include <unordered_set>
#include <utility>
#include <vector>
namespace yw::physics::bpsnext {
bool BPSParticleLineage::registerInitialParticle(std::uint64_t id) {
    return registerInitialParticles({id});
}
bool BPSParticleLineage::registerInitialParticles(
    const std::vector<std::uint64_t>& ids) {
    std::unordered_set<std::uint64_t> pending;
    pending.reserve(ids.size());
    for(const std::uint64_t id:ids) {
        if(id==0U||knownIds_.contains(id)||!pending.insert(id).second)
            return false;
    }
    initialIds_.reserve(initialIds_.size()+ids.size());
    knownIds_.reserve(knownIds_.size()+ids.size());
    for(const std::uint64_t id:ids) {
        initialIds_.push_back(id); knownIds_.insert(id);
    }
    return true;
}
bool BPSParticleLineage::canRecordBranch(
    std::uint64_t parentId,const std::vector<std::uint64_t>& childIds) const noexcept {
    if(parentId==0U||!knownIds_.contains(parentId)||
       childrenByParent_.contains(parentId)||childIds.size()<2U) return false;
    for(std::size_t i=0;i<childIds.size();++i) {
        const auto child=childIds[i];
        if(child==0U||child==parentId||knownIds_.contains(child)) return false;
        for(std::size_t j=i+1U;j<childIds.size();++j)
            if(child==childIds[j]) return false;
    }
    return true;
}
bool BPSParticleLineage::recordBranch(
    std::uint64_t parentId,const std::vector<std::uint64_t>& childIds) {
    if(!canRecordBranch(parentId,childIds)) return false;
    auto stored=childIds;
    knownIds_.reserve(knownIds_.size()+childIds.size());
    parentByParticle_.reserve(parentByParticle_.size()+childIds.size());
    childrenByParent_.reserve(childrenByParent_.size()+1U);
    childrenByParent_.emplace(parentId,std::move(stored));
    for(const auto child:childIds) {
        knownIds_.insert(child); parentByParticle_.emplace(child,parentId);
    }
    return true;
}
bool BPSParticleLineage::canRecordMerge(
    std::uint64_t sourceAId,std::uint64_t sourceBId,
    std::uint64_t mergedId) const noexcept {
    return sourceAId!=0U&&sourceBId!=0U&&sourceAId!=sourceBId&&
        mergedId!=0U&&mergedId!=sourceAId&&mergedId!=sourceBId&&
        knownIds_.contains(sourceAId)&&knownIds_.contains(sourceBId)&&
        !knownIds_.contains(mergedId);
}
bool BPSParticleLineage::recordMerge(
    std::uint64_t sourceAId,std::uint64_t sourceBId,
    std::uint64_t mergedId) {
    if(!canRecordMerge(sourceAId,sourceBId,mergedId)) return false;
    std::vector<std::uint64_t> parents{sourceAId,sourceBId};
    std::sort(parents.begin(),parents.end());
    knownIds_.reserve(knownIds_.size()+1U);
    mergeParentsByParticle_.reserve(mergeParentsByParticle_.size()+1U);
    mergeParentsByParticle_.emplace(mergedId,std::move(parents));
    knownIds_.insert(mergedId);
    return true;
}
bool BPSParticleLineage::knows(std::uint64_t id) const noexcept {
    return knownIds_.contains(id);
}
std::optional<std::uint64_t> BPSParticleLineage::parentOf(
    std::uint64_t particleId) const noexcept {
    const auto found=parentByParticle_.find(particleId);
    if(found==parentByParticle_.end()) return std::nullopt;
    return found->second;
}
std::vector<std::uint64_t> BPSParticleLineage::parentsOf(
    std::uint64_t particleId) const {
    const auto merge=mergeParentsByParticle_.find(particleId);
    if(merge!=mergeParentsByParticle_.end()) return merge->second;
    const auto branch=parentByParticle_.find(particleId);
    if(branch==parentByParticle_.end()) return {};
    return {branch->second};
}
std::vector<std::uint64_t> BPSParticleLineage::knownParticleIds() const {
    std::vector<std::uint64_t> result;
    result.reserve(knownIds_.size());
    for (const std::uint64_t id : knownIds_) result.push_back(id);
    std::sort(result.begin(), result.end());
    return result;
}
std::vector<std::uint64_t> BPSParticleLineage::childrenOf(
    std::uint64_t parentId) const {
    const auto found=childrenByParent_.find(parentId);
    return found==childrenByParent_.end()?std::vector<std::uint64_t>{}:found->second;
}
bool BPSParticleLineage::inspect() const {
    if(knownIds_.size()!=initialIds_.size()+parentByParticle_.size()+
       mergeParentsByParticle_.size()) return false;
    std::unordered_set<std::uint64_t> roots;
    roots.reserve(initialIds_.size());
    for(const auto id:initialIds_) {
        if(id==0U||!knownIds_.contains(id)||parentByParticle_.contains(id)||
           mergeParentsByParticle_.contains(id)||!roots.insert(id).second)
            return false;
    }
    std::size_t childCount=0U;
    for(const auto& [parentId,children]:childrenByParent_) {
        if(!knownIds_.contains(parentId)||children.size()<2U) return false;
        std::unordered_set<std::uint64_t> unique;
        unique.reserve(children.size());
        for(const auto childId:children) {
            const auto parent=parentByParticle_.find(childId);
            if(!knownIds_.contains(childId)||mergeParentsByParticle_.contains(childId)||
               parent==parentByParticle_.end()||parent->second!=parentId||
               !unique.insert(childId).second) return false;
            ++childCount;
        }
    }
    if(childCount!=parentByParticle_.size()) return false;
    for(const auto& [mergedId,parents]:mergeParentsByParticle_) {
        if(!knownIds_.contains(mergedId)||parents.size()!=2U||
           parentByParticle_.contains(mergedId)||parents[0]==parents[1]||
           !knownIds_.contains(parents[0])||!knownIds_.contains(parents[1])||
           parents[0]==mergedId||parents[1]==mergedId) return false;
    }
    // Validate the lineage DAG iteratively. Every source path must terminate
    // at an initial particle; gray-to-gray edges indicate a cycle.
    std::unordered_map<std::uint64_t,std::uint8_t> color;
    color.reserve(knownIds_.size());
    for(const auto start:knownIds_) {
        std::vector<std::pair<std::uint64_t,bool>> stack;
        stack.emplace_back(start,false);
        while(!stack.empty()) {
            const auto [id,exiting]=stack.back(); stack.pop_back();
            if(exiting) { color[id]=2U; continue; }
            if(roots.contains(id)) continue;
            const auto state=color.find(id);
            if(state!=color.end()) {
                if(state->second==1U) return false;
                if(state->second==2U) continue;
            }
            color[id]=1U;
            stack.emplace_back(id,true);
            const auto branch=parentByParticle_.find(id);
            if(branch!=parentByParticle_.end()) {
                if(!knownIds_.contains(branch->second)) return false;
                stack.emplace_back(branch->second,false);
                continue;
            }
            const auto merge=mergeParentsByParticle_.find(id);
            if(merge==mergeParentsByParticle_.end()||merge->second.size()!=2U)
                return false;
            stack.emplace_back(merge->second[0],false);
            stack.emplace_back(merge->second[1],false);
        }
    }
    return true;
}
void BPSParticleLineage::clear() noexcept {
    initialIds_.clear(); knownIds_.clear(); parentByParticle_.clear();
    childrenByParent_.clear(); mergeParentsByParticle_.clear();
}
} // namespace yw::physics::bpsnext
