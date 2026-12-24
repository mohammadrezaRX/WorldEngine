# 3D Model Assets

WorldEngine owns the model import and runtime path. Game projects should not
implement their own GLB parser or repeat per-primitive texture and mesh upload
code.

## Load and draw a model

After the renderer has been initialized, a project can load one model resource:

```cpp
yw::renderer::Renderer3D& renderer = context.renderer();

std::string error;
const auto carModel = renderer.loadModel(
    "Assets/Vehicles/car.glb", 1024, &error);

if (carModel == 0) {
    SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
        "Could not load car model: %s", error.c_str());
    return false;
}
```

Draw as many instances as required by using independent transforms:

```cpp
renderer.drawModel(carModel, carTransform);
renderer.drawModel(carModel, parkedCarTransform);
```

The model handle owns the uploaded meshes and textures. Destroy it once when
the owning project no longer needs it:

```cpp
renderer.destroyModel(carModel);
```

Do not destroy a model handle while any scene instance still uses it.

For models that need a size constraint or validation, use
`ModelLoadOptions3D` with the overload of `loadModel`. The engine can fit a
model uniformly to target bounds and optionally require at least one
base-color texture. These are import options; project code still decides the
world-space dimensions that make sense for its gameplay.

## Imported data

The GLB 2.0 importer currently reads the active scene (or root meshes when no
scene is declared), node transforms, triangle primitives, positions, normals,
the selected UV channel, PBR material factors, and embedded or relative image
files. It understands base-color, normal, metallic-roughness, occlusion and
emissive texture references. EXT_meshopt_compression geometry is decoded during
import.

Each primitive remains a separate model part with its own mesh, material,
source node/mesh name and material name. The renderer uploads each source image
once per model resource and resolves the material texture references to those
GPU textures. Missing or invalid image data causes model creation to fail
instead of silently substituting another asset.

The first version is focused on static GLB models. Skeletal animation, morph
targets, skinning, glTF cameras/lights, alpha masking/blending, vertex colors,
advanced material extensions and per-texture UV transforms are not part of
this importer yet.

## Per-part material access

The renderer exposes the number of parts and their imported names/material
factors. A project can inspect a part and replace its material factors:

```cpp
yw::renderer::ModelPartInfo3D part;
if (renderer.getModelPartInfo(carModel, partIndex, part)) {
    part.material.baseColor = {0.1f, 0.3f, 0.9f};
    renderer.setModelPartMaterial(carModel, partIndex, part.material);
}
```

This is the foundation for future vehicle paint, glass, wheel and trim
customization without changing the import format.
