#include "YourWorld/Physics/BPSNext/GrainPopulation.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <random>
#include <unordered_map>
#include <utility>
#include <vector>
namespace yw::physics::bpsnext {
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr std::array<Triangle, 12> kBoxFaces{{
    {0,2,1},{0,3,2},{4,5,6},{4,6,7},{0,4,7},{0,7,3},
    {1,2,6},{1,6,5},{0,1,5},{0,5,4},{3,7,6},{3,6,2}
}};
bool finite(const Vec3& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
Quaternion normalized(Quaternion q) noexcept {
    const double n = static_cast<double>(q.w)*q.w +
        static_cast<double>(q.x)*q.x + static_cast<double>(q.y)*q.y +
        static_cast<double>(q.z)*q.z;
    if (!std::isfinite(n) || n <= 1.0e-20) return {};
    const float inv = static_cast<float>(1.0/std::sqrt(n));
    q.w*=inv; q.x*=inv; q.y*=inv; q.z*=inv; return q;
}
Vec3 rotate(const Vec3& v, const Quaternion& q) noexcept {
    const Vec3 u{q.x,q.y,q.z};
    const Vec3 twice = yw::cross(u,v)*2.0f;
    return v + twice*q.w + yw::cross(u,twice);
}
Vec3 inverseRotate(const Vec3& v, const Quaternion& q) noexcept {
    return rotate(v, Quaternion{q.w,-q.x,-q.y,-q.z});
}
bool makeBox(ParticleGeometry& geometry) {
    std::vector<Vec3> v{{-.5f,-.5f,-.5f},{.5f,-.5f,-.5f},
        {.5f,.5f,-.5f},{-.5f,.5f,-.5f},{-.5f,-.5f,.5f},
        {.5f,-.5f,.5f},{.5f,.5f,.5f},{-.5f,.5f,.5f}};
    return geometry.buildConvex(std::move(v),
        std::vector<Triangle>(kBoxFaces.begin(),kBoxFaces.end()));
}
bool makeFacetedPebble(std::mt19937_64& rng,
    const ParticleGeometry& base, ParticleGeometry& output) {
    if (!base.valid()) return false;
    std::uniform_real_distribution<float> axisScale(0.90f, 1.10f);
    std::uniform_real_distribution<float> radialJitter(-0.018f, 0.018f);
    std::vector<Vec3> vertices = base.vertices();
    const auto& triangles = base.triangles();
    const float sx = axisScale(rng);
    const float sy = axisScale(rng);
    const float sz = axisScale(rng);
    for (Vec3& vertex : vertices) {
        const float radial = 1.0f + radialJitter(rng);
        vertex = {vertex.x * sx * radial,
                  vertex.y * sy * radial,
                  vertex.z * sz * radial};
    }
    if (output.buildConvex(std::move(vertices), triangles)) return true;

    // Radial perturbations can make a very thin triangular face non-supporting.
    // The affine-only fallback remains irregular and is guaranteed to preserve
    // convexity of the source icosahedron.
    vertices = base.vertices();
    for (Vec3& vertex : vertices) {
        vertex = {vertex.x * sx, vertex.y * sy, vertex.z * sz};
    }
    return output.buildConvex(std::move(vertices), triangles);
}
bool makeOrientation(std::mt19937_64& rng, Quaternion& q) {
    std::uniform_real_distribution<double> u(0.0,1.0);
    const double a=u(rng), b=u(rng), c=u(rng);
    const double r0=std::sqrt(1.0-a), r1=std::sqrt(a);
    q=normalized({static_cast<float>(r1*std::cos(2*kPi*c)),
        static_cast<float>(r0*std::sin(2*kPi*b)),
        static_cast<float>(r0*std::cos(2*kPi*b)),
        static_cast<float>(r1*std::sin(2*kPi*c))});
    return std::isfinite(q.w)&&std::isfinite(q.x)&&
        std::isfinite(q.y)&&std::isfinite(q.z);
}
bool validSettings(const BPSGrainPopulationSettings& s) noexcept {
    const double sum=static_cast<double>(s.boxShapeWeight)+
        s.icosahedronShapeWeight+s.facetedPebbleShapeWeight;
    return s.particleCount>0U && s.placementAttemptsPerParticle>0U &&
        s.firstParticleId!=0U && std::isfinite(s.materialDensityKgPerM3) &&
        s.materialDensityKgPerM3>0.0f &&
        std::isfinite(s.meanEquivalentDiameterMeters) &&
        s.meanEquivalentDiameterMeters>0.0f &&
        std::isfinite(s.diameterCoefficientOfVariation) &&
        s.diameterCoefficientOfVariation>=0.0f &&
        std::isfinite(s.minimumDiameterMeters) &&
        std::isfinite(s.maximumDiameterMeters) &&
        s.minimumDiameterMeters>0.0f &&
        s.minimumDiameterMeters<=s.meanEquivalentDiameterMeters &&
        s.meanEquivalentDiameterMeters<=s.maximumDiameterMeters &&
        std::isfinite(s.boxShapeWeight)&&s.boxShapeWeight>=0.0f &&
        std::isfinite(s.icosahedronShapeWeight)&&s.icosahedronShapeWeight>=0.0f &&
        std::isfinite(s.facetedPebbleShapeWeight)&&s.facetedPebbleShapeWeight>=0.0f &&
        std::isfinite(sum)&&sum>0.0 && finite(s.regionCenter) &&
        finite(s.regionHalfExtents) && s.regionHalfExtents.x>0.0f &&
        s.regionHalfExtents.y>0.0f && s.regionHalfExtents.z>0.0f &&
        std::isfinite(s.minimumSurfaceGapMeters)&&
        s.minimumSurfaceGapMeters>=0.0f&&finite(s.initialLinearVelocity)&&
        finite(s.initialAngularVelocity);
}
float sampleDiameter(std::mt19937_64& rng,const BPSGrainPopulationSettings& s) {
    if (s.diameterCoefficientOfVariation<=1.0e-8f)
        return s.meanEquivalentDiameterMeters;
    const double cv=s.diameterCoefficientOfVariation;
    const double variance=std::log1p(cv*cv), sigma=std::sqrt(variance);
    const double mu=std::log(s.meanEquivalentDiameterMeters)-0.5*variance;
    std::lognormal_distribution<double> distribution(mu,sigma);
    return static_cast<float>(std::clamp(distribution(rng),
        static_cast<double>(s.minimumDiameterMeters),
        static_cast<double>(s.maximumDiameterMeters)));
}
struct Cell final {
    std::int64_t x=0,y=0,z=0;
    bool operator==(const Cell&) const noexcept=default;
};
struct CellHash final {
    std::size_t operator()(const Cell& c) const noexcept {
        const auto mix=[](std::uint64_t v) {
            v^=v>>30U; v*=0xbf58476d1ce4e5b9ULL;
            v^=v>>27U; v*=0x94d049bb133111ebULL; v^=v>>31U; return v;
        };
        const auto x=mix(static_cast<std::uint64_t>(c.x));
        const auto y=mix(static_cast<std::uint64_t>(c.y));
        const auto z=mix(static_cast<std::uint64_t>(c.z));
        return static_cast<std::size_t>(x^(y+0x9e3779b97f4a7c15ULL+(x<<6U)+(x>>2U))^
            (z+0x517cc1b727220a95ULL+(y<<6U)+(y>>2U)));
    }
};
bool toCell(const Vec3& p,double size,Cell& out) noexcept {
    if (!finite(p)||!std::isfinite(size)||size<=0.0) return false;
    const auto cvt=[size](float v,std::int64_t& r) {
        const double n=std::floor(static_cast<double>(v)/size);
        const double lo=static_cast<double>(std::numeric_limits<std::int64_t>::min())+2.0;
        const double hi=static_cast<double>(std::numeric_limits<std::int64_t>::max())-2.0;
        if (!std::isfinite(n)||n<lo||n>hi) return false;
        r=static_cast<std::int64_t>(n); return true;
    };
    return cvt(p.x,out.x)&&cvt(p.y,out.y)&&cvt(p.z,out.z);
}
}
std::vector<BPSParticleSeed> BPSGrainPopulation::makeParticleSeeds() const {
    std::vector<BPSParticleSeed> result;
    if (!valid) return result;
    result.reserve(grains.size());
    for (const auto& grain:grains) result.push_back({grain.id,grain.state});
    return result;
}
BPSGrainPopulation BPSGrainPopulationGenerator::generate(
    const BPSGrainPopulationSettings& s) const {
    BPSGrainPopulation out;
    if (!validSettings(s)) { out.error=BPSGrainPopulationError::InvalidSettings; return out; }
    if (s.particleCount-1U>std::numeric_limits<std::uint64_t>::max()-s.firstParticleId) {
        out.error=BPSGrainPopulationError::ParticleIdRangeOverflow; return out;
    }
    ParticleGeometry box,ico;
    if (!makeBox(box)||!makeIcosahedronGeometry(ico)) {
        out.error=BPSGrainPopulationError::GeometryBuildFailed; return out;
    }
    const double volumeFactor=kPi/6.0;
    const double maxVolume=volumeFactor*std::pow(s.maximumDiameterMeters,3.0);
    const auto boxMax=box.makeMassProperties(1.0f,static_cast<float>(maxVolume));
    const auto icoMax=ico.makeMassProperties(1.0f,static_cast<float>(maxVolume));
    if (!boxMax.valid||!icoMax.valid) {
        out.error=BPSGrainPopulationError::InvalidMassProperties; return out;
    }
    // Faceted pebbles use the same convex icosahedral topology with mild
    // per-particle affine/radial variation. Reserve placement space for the
    // largest allowed shape deformation.
    const double maxRadius=std::max(boxMax.boundingRadiusM,icoMax.boundingRadiusM)*1.12;
    const double cellSize=2.0*maxRadius+s.minimumSurfaceGapMeters;
    std::mt19937_64 rng(s.randomSeed);
    std::uniform_real_distribution<double> unit(0.0,1.0);
    std::unordered_map<Cell,std::vector<std::size_t>,CellHash> grid;
    grid.reserve(s.particleCount*2U);
    out.grains.reserve(s.particleCount);
    double diameterSum=0.0;
    out.stats.minimumEquivalentDiameterMeters=std::numeric_limits<float>::max();

    for (std::size_t i=0;i<s.particleCount;++i) {
        BPSGeneratedGrain g;
        g.id=s.firstParticleId+static_cast<std::uint64_t>(i);
        g.equivalentDiameterMeters=sampleDiameter(rng,s);
        const double d=g.equivalentDiameterMeters;
        const double volume=volumeFactor*d*d*d;
        const double mass=volume*s.materialDensityKgPerM3;
        if (!std::isfinite(volume)||volume<=0.0||
            volume>std::numeric_limits<float>::max()||
            !std::isfinite(mass)||mass<=0.0||
            mass>std::numeric_limits<float>::max()) {
            out.error=BPSGrainPopulationError::InvalidMassProperties;
            out.failedParticleIndex=i; out.grains.clear(); return out;
        }
        const double choice=unit(rng)*(s.boxShapeWeight+
            s.icosahedronShapeWeight+s.facetedPebbleShapeWeight);
        if (choice < s.boxShapeWeight) {
            g.shape=BPSGrainShape::Box;
            g.geometry=box;
        } else if (choice < s.boxShapeWeight+s.icosahedronShapeWeight) {
            g.shape=BPSGrainShape::Icosahedron;
            g.geometry=ico;
        } else {
            g.shape=BPSGrainShape::FacetedPebble;
            if (!makeFacetedPebble(rng,ico,g.geometry)) {
                out.error=BPSGrainPopulationError::GeometryBuildFailed;
                out.failedParticleIndex=i; out.grains.clear(); return out;
            }
        }
        g.state.massKg=static_cast<float>(mass);
        g.state.solidVolumeM3=static_cast<float>(volume);
        g.state.linearVelocity=s.initialLinearVelocity;
        if (!makeOrientation(rng,g.state.orientation)) {
            out.error=BPSGrainPopulationError::InvalidMassProperties;
            out.failedParticleIndex=i; out.grains.clear(); return out;
        }
        const auto props=g.geometry.makeMassProperties(g.state.massKg,g.state.solidVolumeM3);
        if (!props.valid) {
            out.error=BPSGrainPopulationError::InvalidMassProperties;
            out.failedParticleIndex=i; out.grains.clear(); return out;
        }
        g.boundingRadiusMeters=props.boundingRadiusM;
        const Vec3 localOmega=inverseRotate(s.initialAngularVelocity,g.state.orientation);
        g.state.angularMomentum=rotate(props.angularMomentum(localOmega),g.state.orientation);
        const float r=g.boundingRadiusMeters;
        const Vec3 lo{s.regionCenter.x-s.regionHalfExtents.x+r,
            s.regionCenter.y-s.regionHalfExtents.y+r,s.regionCenter.z-s.regionHalfExtents.z+r};
        const Vec3 hi{s.regionCenter.x+s.regionHalfExtents.x-r,
            s.regionCenter.y+s.regionHalfExtents.y-r,s.regionCenter.z+s.regionHalfExtents.z-r};
        if (lo.x>hi.x||lo.y>hi.y||lo.z>hi.z) {
            out.error=BPSGrainPopulationError::PlacementFailed;
            out.failedParticleIndex=i; out.grains.clear(); return out;
        }
        bool placed=false;
        for (std::uint32_t attempt=0;attempt<s.placementAttemptsPerParticle;++attempt) {
            g.state.position={static_cast<float>(lo.x+unit(rng)*(hi.x-lo.x)),
                static_cast<float>(lo.y+unit(rng)*(hi.y-lo.y)),
                static_cast<float>(lo.z+unit(rng)*(hi.z-lo.z))};
            Cell cell;
            if (!toCell(g.state.position,cellSize,cell)) {
                out.error=BPSGrainPopulationError::PlacementFailed; break;
            }
            bool collision=false;
            for (std::int64_t x=-1;x<=1&&!collision;++x)
             for (std::int64_t y=-1;y<=1&&!collision;++y)
              for (std::int64_t z=-1;z<=1&&!collision;++z) {
                const auto found=grid.find({cell.x+x,cell.y+y,cell.z+z});
                if (found==grid.end()) continue;
                for (std::size_t j:found->second) {
                    const auto& other=out.grains[j];
                    const double dx=static_cast<double>(g.state.position.x)-other.state.position.x;
                    const double dy=static_cast<double>(g.state.position.y)-other.state.position.y;
                    const double dz=static_cast<double>(g.state.position.z)-other.state.position.z;
                    const double reach=static_cast<double>(g.boundingRadiusMeters)+
                        other.boundingRadiusMeters+s.minimumSurfaceGapMeters;
                    if (dx*dx+dy*dy+dz*dz<reach*reach) { collision=true; break; }
                }
              }
            if (!collision) { grid[cell].push_back(out.grains.size()); placed=true; break; }
        }
        if (!placed) {
            if (out.error==BPSGrainPopulationError::None)
                out.error=BPSGrainPopulationError::PlacementFailed;
            out.failedParticleIndex=i; out.grains.clear(); return out;
        }
        diameterSum+=g.equivalentDiameterMeters;
        out.stats.totalSolidVolumeM3+=g.state.solidVolumeM3;
        out.stats.totalMassKg+=g.state.massKg;
        out.stats.minimumEquivalentDiameterMeters=std::min(
            out.stats.minimumEquivalentDiameterMeters,g.equivalentDiameterMeters);
        out.stats.maximumEquivalentDiameterMeters=std::max(
            out.stats.maximumEquivalentDiameterMeters,g.equivalentDiameterMeters);
        out.grains.push_back(std::move(g));
    }
    out.stats.particleCount=out.grains.size();
    out.stats.meanEquivalentDiameterMeters=static_cast<float>(diameterSum/out.grains.size());
    out.error=BPSGrainPopulationError::None; out.valid=true; return out;
}
} // namespace yw::physics::bpsnext
