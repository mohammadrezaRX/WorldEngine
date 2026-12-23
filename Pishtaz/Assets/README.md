# Pishtaz visual assets

## CC0 texture packs

The asset installer workflow adds compact 1K JPG PBR maps from ambientCG:

- Asphalt 033: base colour, normal, roughness and any supplied supporting maps.
  Source: https://ambientcg.com/view?id=Asphalt033
  License: CC0 1.0 Universal.
- Road Lines 033 A: road marking surface maps.
  Source: https://ambientcg.com/view?id=RoadLines033A
  License: CC0 1.0 Universal.

The current renderer still uses flat materials and does not yet sample external
texture files. These maps are imported into the project for the next renderer
texture-import step; they are not yet shown in-game.

## UI pack

The installer also imports Kenney UI Pack's PNG assets and fonts under
`Pishtaz/Assets/Imported/UI/Kenney`. The pack contains 430+ sprites and is
licensed CC0 1.0 Universal. The current renderer does not yet load these PNGs,
so the existing HUD remains procedural until texture/sprite rendering is added.
Source: https://kenney.nl/assets/ui-pack.

## Verified UI and environment packs (queued)

- Kenney UI Pack (400+ sprites, CC0): https://kenney-assets.itch.io/ui-pack
- Kenney City Kit (Roads, 65+ models, CC0): https://kenney-assets.itch.io/city-kit-roads

The official download pages require an itch.io download-flow step, so those
archives are not part of the automated ambientCG download job. The current build
uses procedural scenery/UI until the GLTF and UI texture import paths are ready.
