# 3D Renderer: Models, Materials and Textures

## Load a glTF model

The renderer accepts glTF 2.0 JSON (.gltf) and binary glTF (.glb) files. The loader
flattens the selected scene into one Mesh3D while preserving primitive boundaries
and material assignments.

~~~cpp
#include "YourWorld/Renderer/ModelLoader3D.hpp"
#include "YourWorld/Renderer/Renderer3D.hpp"

#include <iostream>
#include <string>

yw::renderer::Mesh3D model;
std::string error;
if (!yw::renderer::loadGLTF3D("Assets/Models/vehicle.glb", model, &error)) {
    std::cerr << "Model load failed: " << error << '\n';
    return;
}

const yw::renderer::MeshHandle vehicle = renderer.createMesh(model);
if (vehicle == 0) {
    std::cerr << "GPU mesh creation failed.\n";
    return;
}

// In the frame loop:
renderer.beginFrame();
renderer.drawMesh(vehicle, vehicleTransform); // Uses each submesh's own material.
renderer.endFrame();

// When the asset is no longer needed:
renderer.destroyMesh(vehicle);
~~~

The previous overload remains supported:

~~~cpp
renderer.drawMesh(meshHandle, transform, oneMaterial);
~~~

It intentionally applies the supplied material to the whole mesh for compatibility.

## Material workflow

Material3D supports the glTF metallic-roughness material model:

- Base color factor and base-color texture.
- Metallic and roughness factors and combined metallic-roughness texture.
- Tangent-space normal texture and normal scale.
- Occlusion texture and occlusion strength.
- Emissive factor, emissive texture and emissive strength.
- Opaque, alpha-mask and alpha-blend modes with alpha cutoff.
- Double-sided and unlit materials.
- Transmission and IOR-driven Fresnel transparency approximation for glTF glass materials.

Texture slots can be set using a filesystem path or shared encoded image bytes. The
glTF loader resolves external image paths relative to the model file and keeps embedded
GLB/data-URI images available to the renderer.

The GPU path decodes supported raster images through stb_image, caches uploaded
textures, uses sRGB formats for color/emissive maps and linear formats for data maps,
creates mip levels, and uses filtered sampling. Large images are reduced to a maximum
dimension of 4096 pixels with bilinear filtering. Normal maps are renormalized after
resampling.

Material textures are prepared during createMesh so the model's first draw does not
need to perform texture upload work in the middle of a render pass.

## Rendering behavior

Opaque materials use the PBR pipeline. Alpha-mask materials discard fragments below
their cutoff and write opaque depth. Alpha-blend materials use a blend pipeline, retain
depth testing, disable depth writes and are sorted back-to-front by submesh object
origin. Emissive values affect the surface's self-illumination. glTF transmission materials
are routed through alpha blending and use IOR-based Fresnel opacity, providing a
transparent/tinted glass approximation without refracted scene sampling.

## Local point and spot lights

The PBR path includes up to eight local point/spot lights in addition to the directional
sun. Point lights illuminate nearby surfaces with range-based attenuation. Spot lights
also use a direction and inner/outer cone cosines, which is suitable for headlamps,
flashlights and focused fixtures.

~~~cpp
#include <vector>

std::vector<yw::renderer::LocalLight3D> lights;
yw::renderer::LocalLight3D headlamp;
headlamp.position = vehicleHeadlampPosition;
headlamp.direction = vehicleForward;
headlamp.color = {0.82f, 0.90f, 1.0f};
headlamp.intensity = 900.0f;
headlamp.range = 65.0f;
headlamp.innerConeCos = 0.94f;
headlamp.outerConeCos = 0.78f;
headlamp.type = yw::renderer::LocalLightType3D::Spot;
lights.push_back(headlamp);

// Update when vehicle/light transforms change.
renderer.setLights(lights);
~~~

## Current importer and renderer boundaries

This is a core real-time material renderer, not a complete offline/AAA rendering stack.
The importer supports the core glTF 2.0 geometry/material path, KHR_materials_transmission,
KHR_materials_ior, KHR_materials_emissive_strength, KHR_materials_unlit and
KHR_texture_transform for TEXCOORD_0. Texture transforms are applied independently to
base-color, normal, metallic-roughness, occlusion and emissive map sampling.

The importer supports EXT_meshopt_compression for attribute, triangle-index and index
sequence buffer views, including the extension's octahedral, quaternion and exponential
filters. It also supports WebP raster images supplied through EXT_texture_webp; standard
glTF fallback images remain preferred when both are present. BasisU/KTX2-only images,
Draco-compressed geometry, KHR_materials_variants, unsupported KHR_materials extensions
(clearcoat, sheen, specular, volume, iridescence, anisotropy, diffuse transmission and
dispersion) are not supported. The importer also rejects skinning, morph targets, animations,
EXT_mesh_gpu_instancing, unknown required extensions and additional texture-coordinate sets.
A texture transform that selects TEXCOORD_1 or another channel is rejected with a clear
import error rather than silently sampling the wrong UVs.

Transmission and IOR are preserved as material metadata; screen-space refraction and
volumetric glass are not implemented. Emissive surfaces are self-lit, but do not yet
produce bloom. Environment-map IBL, reflection probes, shadow maps and a multi-light
point/spot-light system are also outside this implementation. The current lighting uses one directional sun, up to eight point/spot lights and a
hemispherical ambient approximation. Local lights do not cast shadows yet.

Transparent sorting is object-origin based. Intersecting or deeply layered transparent
surfaces may require a more advanced order-independent transparency technique.
