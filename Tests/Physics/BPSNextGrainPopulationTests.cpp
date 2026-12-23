#include "YourWorld/Physics/BPSNext/GrainPopulation.hpp"
#include "YourWorld/Physics/BPSNext/BPSDemBridge.hpp"
#include <cmath>
#include <iostream>
#include <limits>
using yw::Vec3;
using namespace yw::physics::bpsnext;
namespace {
int fail(const char* message) {
    std::cerr << "FAIL: " << message << '\n';
    return 1;
}
bool near(double a,double b,double e) { return std::abs(a-b)<=e; }
}
int main() {
    BPSGrainPopulationSettings settings;
    settings.firstParticleId=500U;
    settings.randomSeed=123456789ULL;
    settings.particleCount=60U;
    settings.placementAttemptsPerParticle=512U;
    settings.materialDensityKgPerM3=1620.0f;
    settings.meanEquivalentDiameterMeters=0.035f;
    settings.diameterCoefficientOfVariation=0.3f;
    settings.minimumDiameterMeters=0.018f;
    settings.maximumDiameterMeters=0.052f;
    settings.boxShapeWeight=0.45f;
    settings.icosahedronShapeWeight=0.55f;
    settings.regionCenter={1.0f,2.0f,-1.0f};
    settings.regionHalfExtents={0.6f,0.6f,0.6f};
    settings.minimumSurfaceGapMeters=0.0002f;
    settings.initialLinearVelocity={0.1f,0.2f,-0.3f};
    settings.initialAngularVelocity={0.4f,-0.2f,0.1f};

    BPSGrainPopulationGenerator generator;
    const auto population=generator.generate(settings);
    if (!population.valid||population.error!=BPSGrainPopulationError::None||
        population.grains.size()!=settings.particleCount||
        population.stats.particleCount!=settings.particleCount||
        population.stats.totalMassKg<=0.0||
        population.stats.totalSolidVolumeM3<=0.0)
        return fail("mixed-size non-overlapping population is generated");

    bool sawBox=false,sawIco=false;
    for (std::size_t i=0;i<population.grains.size();++i) {
        const auto& g=population.grains[i];
        const double q2=static_cast<double>(g.state.orientation.w)*g.state.orientation.w+
            static_cast<double>(g.state.orientation.x)*g.state.orientation.x+
            static_cast<double>(g.state.orientation.y)*g.state.orientation.y+
            static_cast<double>(g.state.orientation.z)*g.state.orientation.z;
        if (g.id!=settings.firstParticleId+i||!g.geometry.valid()||
            !near(g.state.massKg,settings.materialDensityKgPerM3*g.state.solidVolumeM3,2e-5)||
            !near(g.state.densityKgPerM3(),settings.materialDensityKgPerM3,2e-2)||
            g.equivalentDiameterMeters<settings.minimumDiameterMeters||
            g.equivalentDiameterMeters>settings.maximumDiameterMeters||
            g.boundingRadiusMeters<=0.0f||!near(q2,1.0,2e-5)||
            (g.state.linearVelocity-settings.initialLinearVelocity).length()>1e-6f)
            return fail("grain state, volume, mass, orientation and geometry remain consistent");
        const Vec3 delta=g.state.position-settings.regionCenter;
        if (std::abs(delta.x)+g.boundingRadiusMeters>settings.regionHalfExtents.x||
            std::abs(delta.y)+g.boundingRadiusMeters>settings.regionHalfExtents.y||
            std::abs(delta.z)+g.boundingRadiusMeters>settings.regionHalfExtents.z)
            return fail("each grain bounding sphere remains within the requested region");
        sawBox=sawBox||g.shape==BPSGrainShape::Box;
        sawIco=sawIco||g.shape==BPSGrainShape::Icosahedron;
        const auto mass=g.geometry.makeMassProperties(g.state.massKg,g.state.solidVolumeM3);
        if (!mass.valid) return fail("generated grain has valid geometry mass properties");
    }
    if (!sawBox||!sawIco) return fail("both configured convex grain families are generated");

    for (std::size_t i=0;i<population.grains.size();++i) {
        for (std::size_t j=i+1;j<population.grains.size();++j) {
            const auto& a=population.grains[i];
            const auto& b=population.grains[j];
            const Vec3 d=a.state.position-b.state.position;
            const double required=a.boundingRadiusMeters+b.boundingRadiusMeters+
                settings.minimumSurfaceGapMeters;
            if (static_cast<double>(d.lengthSquared())<
                required*required-1e-7)
                return fail("conservative bounding spheres have no overlap");
        }
    }

    BPSGrainPopulationSettings facetedSettings=settings;
    facetedSettings.firstParticleId=2000U;
    facetedSettings.particleCount=24U;
    facetedSettings.boxShapeWeight=0.0f;
    facetedSettings.icosahedronShapeWeight=0.0f;
    facetedSettings.facetedPebbleShapeWeight=1.0f;
    facetedSettings.regionCenter={0.0f,0.0f,0.0f};
    facetedSettings.regionHalfExtents={0.55f,0.55f,0.55f};
    const auto facetedPopulation=generator.generate(facetedSettings);
    if (!facetedPopulation.valid ||
        facetedPopulation.grains.size()!=facetedSettings.particleCount)
        return fail("faceted pebble population generates successfully");
    for (const auto& grain:facetedPopulation.grains) {
        if (grain.shape!=BPSGrainShape::FacetedPebble ||
            !grain.geometry.valid() ||
            grain.geometry.vertices().size()!=12U)
            return fail("faceted pebble mode produces closed convex icosahedral grains");
    }
    bool sawGeometryVariation=false;
    const auto& referenceVertices=facetedPopulation.grains.front().geometry.vertices();
    for (std::size_t i=1;i<facetedPopulation.grains.size()&&!sawGeometryVariation;++i) {
        const auto& vertices=facetedPopulation.grains[i].geometry.vertices();
        for (std::size_t v=0;v<vertices.size();++v) {
            if ((vertices[v]-referenceVertices[v]).length()>1.0e-4f) {
                sawGeometryVariation=true;
                break;
            }
        }
    }
    if (!sawGeometryVariation)
        return fail("per-grain faceted geometry is not a repeated identical template");

    const auto repeat=generator.generate(settings);
    if (!repeat.valid||repeat.grains.size()!=population.grains.size())
        return fail("same seed deterministically generates a second population");
    for (std::size_t i=0;i<population.grains.size();++i) {
        const auto& a=population.grains[i]; const auto& b=repeat.grains[i];
        if (a.id!=b.id||a.shape!=b.shape||
            a.equivalentDiameterMeters!=b.equivalentDiameterMeters||
            (a.state.position-b.state.position).length()!=0.0f||
            a.state.orientation.w!=b.state.orientation.w||
            a.state.orientation.x!=b.state.orientation.x||
            a.state.orientation.y!=b.state.orientation.y||
            a.state.orientation.z!=b.state.orientation.z)
            return fail("seeded population generation is reproducible");
    }

    BPSParticleSystem system;
    const auto seeds=population.makeParticleSeeds();
    if (seeds.size()!=settings.particleCount||
        !system.addInitialParticles(seeds)||
        system.network().particleCount()!=settings.particleCount||
        system.lineage().particleCount()!=settings.particleCount||
        !system.network().inspect().valid||!system.lineage().inspect())
        return fail("generated grains insert into BPS in one batch");

    BPSDemBridge bridge;
    for (const auto& grain:population.grains) {
        if (!bridge.registerParticleGeometry(system,grain.id,grain.geometry))
            return fail("generated grain geometry registers with BPS-DEM bridge");
    }
    if (bridge.synchronize(system)!=BPSDemBridgeError::None||
        bridge.bodyCount()!=settings.particleCount)
        return fail("generated population synchronizes to DEM bodies");

    BPSGrainPopulationSettings invalid=settings;
    invalid.meanEquivalentDiameterMeters=0.0f;
    if (generator.generate(invalid).error!=BPSGrainPopulationError::InvalidSettings)
        return fail("invalid generation settings are rejected");
    invalid=settings;
    invalid.firstParticleId=std::numeric_limits<std::uint64_t>::max();
    invalid.particleCount=2U;
    if (generator.generate(invalid).error!=BPSGrainPopulationError::ParticleIdRangeOverflow)
        return fail("particle ID overflow is rejected");
    invalid=settings;
    invalid.particleCount=3U;
    invalid.regionHalfExtents={0.001f,0.001f,0.001f};
    if (generator.generate(invalid).error!=BPSGrainPopulationError::PlacementFailed)
        return fail("impossible region reports placement failure transactionally");

    std::cout<<"GRAINS count="<<population.stats.particleCount
        <<" totalMassKg="<<population.stats.totalMassKg
        <<" totalVolumeM3="<<population.stats.totalSolidVolumeM3
        <<" meanDiameterM="<<population.stats.meanEquivalentDiameterMeters<<'\n';
    std::cout<<"PASS: BPSNext grain population generator tests.\n";
    return 0;
}
