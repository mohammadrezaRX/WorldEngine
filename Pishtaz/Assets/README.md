# Pishtaz visual assets

## Runtime PBR world materials

The CC0 installer downloads 1K ambientCG PBR maps for:
- Asphalt 033: https://ambientcg.com/view?id=Asphalt033
- Road Lines 033 A: https://ambientcg.com/view?id=RoadLines033A
- Grass 001: https://ambientcg.com/view?id=Grass001
- Plaster 001: https://ambientcg.com/view?id=Plaster001
- Concrete 034: https://ambientcg.com/view?id=Concrete034

All maps are CC0 1.0 Universal. The live world renderer samples color, tangent-space normal and roughness maps, plus ambient-occlusion maps where the source pack provides them. Materials use repeat addressing and GPU mipmaps. Asphalt is applied to the road, grass to terrain, plaster to larger building facades and concrete to sidewalks. Materials without an AO map use a neutral AO value.

## Existing assets

Kenney UI Pack is imported under Imported/UI/Kenney and is CC0. The Sand Lab atmospheric sky shader remains the active sky path.

## Model import status

The current game still creates the vehicle and city props from procedural meshes. KayKit City Builder Bits and Forest Nature Pack are CC0 sources, but the current engine does not yet include a GLTF/FBX model importer; they are not represented as active in-game assets by this texture-only change. The Peugeot 405 Sketchfab candidate is CC BY and requires creator attribution; it is not redistributed in this repository. No Samand or Pride model is included.

## Automated installation

The `Pishtaz CC0 Asset Install` GitHub Actions workflow verifies and installs the pinned Kenney CC0 UI Pack and the 1K ambientCG PBR texture sets listed above. It commits the imported files with Git LFS and dispatches the Android release build after installation. These imports do not add GLTF vehicle or environment models; those remain procedural until a supported model-import pipeline is implemented.


## Imported CC0 3D models

The asset workflow also installs six GLB models from the Kenney Racing Kit:
- Red race car for the player vehicle mesh.
- Large tree and modern streetlight for roadside dressing.
- Low billboard, grandstand and pit garage for track-side scenery.

The runtime GLB loader supports node transforms, PBR base-color factors, quantized accessors and `EXT_meshopt_compression`. Android packaging copies the imported model directory into `PishtazModels/`. The car keeps the procedural vehicle as a fallback if its model cannot be loaded.

The vehicle paint PBR maps come from ambientCG Painted Metal 004 (CC0 1.0). All model and texture source/license details are recorded beside the imported files.
