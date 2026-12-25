#include "YourWorld/Renderer/MeshDisplacement3D.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>

namespace {
bool near(float a, float b, float tolerance = 0.03f) {
    return std::abs(a - b) <= tolerance;
}
}

int main() {
    using namespace yw::renderer;
    Mesh3D source;
    source.vertices = {
        {{0.0f,0.0f,0.0f},{0.0f,0.0f,1.0f},{0.25f,0.25f},{1.0f,0.0f,0.0f},1.0f},
        {{1.0f,0.0f,0.0f},{0.0f,0.0f,1.0f},{0.75f,0.25f},{1.0f,0.0f,0.0f},1.0f},
        {{0.0f,1.0f,0.0f},{0.0f,0.0f,1.0f},{0.25f,0.75f},{1.0f,0.0f,0.0f},1.0f}
    };
    source.indices = {0,1,2};
    source.materials.resize(1);
    source.submeshes.push_back({0,3,0,"test-submesh","test-material"});
    if (!source.isValid()) {
        std::cerr << "Source fixture must be valid.\n";
        return 1;
    }

    const std::uint8_t heightMap[] = {
        0,0,0,255, 64,64,64,255,
        128,128,128,255, 255,255,255,255
    };
    GeometryDisplacementOptions3D options;
    options.subdivisions = 2;
    options.heightScale = 1.0f;
    options.midlevel = 0.0f;

    Mesh3D displaced;
    std::string error;
    if (!applyHeightDisplacement3D(
            source,heightMap,2,2,options,displaced,&error)) {
        std::cerr << "Geometry displacement failed: " << error << '\n';
        return 1;
    }
    if (!displaced.isValid() || displaced.indices.size()!=12U ||
        displaced.vertices.size()!=6U || displaced.submeshes.size()!=1U ||
        displaced.submeshes[0].materialIndex!=0U ||
        displaced.submeshes[0].materialName!="test-material") {
        std::cerr << "Displaced mesh topology/material metadata is incorrect.\n";
        return 1;
    }
    float minimumHeight=1.0e9f,maximumHeight=-1.0e9f;
    for(const MeshVertex3D& vertex:displaced.vertices) {
        minimumHeight=std::min(minimumHeight,vertex.position.z);
        maximumHeight=std::max(maximumHeight,vertex.position.z);
        if(!near(vertex.normal.length(),1.0f,0.05f) ||
           !near(vertex.tangent.length(),1.0f,0.05f)) {
            std::cerr << "Displacement must produce normalized tangent frames.\n";
            return 1;
        }
    }
    if(maximumHeight-minimumHeight<0.2f) {
        std::cerr << "Height map must change actual geometry vertex positions.\n";
        return 1;
    }

    GeometryDisplacementOptions3D transformedOptions = options;
    transformedOptions.textureTransform.scale = {0.5f, 1.0f};
    Mesh3D transformedDisplacement;
    if (!applyHeightDisplacement3D(
            source, heightMap, 2, 2, transformedOptions,
            transformedDisplacement, &error)) {
        std::cerr << "Transformed height-field sampling failed: " << error << '\n';
        return 1;
    }
    if (transformedDisplacement.vertices.size() != displaced.vertices.size()) {
        std::cerr << "Texture transforms must preserve displaced topology.\n";
        return 1;
    }
    bool transformChangedGeometry = false;
    for (std::size_t i = 0; i < displaced.vertices.size(); ++i) {
        if (std::abs(displaced.vertices[i].position.z -
                     transformedDisplacement.vertices[i].position.z) > 0.01f) {
            transformChangedGeometry = true;
            break;
        }
    }
    if (!transformChangedGeometry) {
        std::cerr << "Height-map UV transforms must affect actual geometry displacement.\n";
        return 1;
    }

    if(!near(source.vertices[0].position.z,0.0f)) {
        std::cerr << "Source mesh must remain unchanged.\n";
        return 1;
    }

    GeometryDisplacementOptions3D invalid=options;
    invalid.subdivisions=0;
    Mesh3D invalidOutput;
    if(applyHeightDisplacement3D(source,heightMap,2,2,invalid,invalidOutput,&error) ||
       applyHeightDisplacement3D(source,nullptr,2,2,options,invalidOutput,&error)) {
        std::cerr << "Invalid displacement inputs must be rejected.\n";
        return 1;
    }
    std::cout << "Geometry height displacement tests passed.\n";
    return 0;
}
