# Vehicle model provenance

## Current game vehicle

The playable car uses the CC0 Mint Red Sedan GLB with its embedded paint, glass and
wheel textures. Its wheel geometry is integrated into the static model, so the game
does not overlay duplicate procedural wheels. Jolt continues to simulate wheel,
suspension, anti-roll-bar and tire-slip physics; visible wheel animation requires a
future rigged/separated-wheel vehicle asset.

## Generic CC0 vehicle alternatives

Six additional GLB vehicles are installed under
`Assets/Imported/Models/Vehicles/GenericCC0/`:

- White Car
- Beige Sedan Car
- Gray Station Wagon
- Red Sedan Car
- Yellow Sedan Car
- Orange Sedan Car

These are legitimate, redistributable CC0 1.0 generic vehicle assets. They are
temporary visual alternatives only. They are **not** exact Peugeot 405, Samand,
Pride, Tiba, Saina or Soren models, and the repository does not mislabel them as
such. Source pages and license details are recorded in
`Assets/Imported/Models/LICENSES.txt`.

The Mint GLBs are static single-mesh models with embedded PBR textures. Their
wheels are not separate animated nodes. Before using them as the final player
vehicle, wheel geometry must be separated/rigged so the visible wheels can follow
the game's independent wheel physics.

## Exact Iranian vehicle candidates

- Peugeot 405: a Sketchfab creator permits commercial in-game use but explicitly
  prohibits redistribution/resale of the unmodified model. It is not copied into
  this public repository.
- Samand X7 and Tiba 2: candidates were found, but their mesh weight and/or
  integration readiness need further work.
- Pride 132: a candidate exists, but its license status was not sufficiently clear.
- Saina: no correctly identified, redistributable model was verified.
- Soren: the located paid model is marked Editorial Only and is not suitable for
  a commercial game.

The current generic CC0 models are not claimed to be accurate substitutes for
these production cars. Exact models can replace them only after their identity,
downloadability, commercial-use rights and repository redistribution rights are
verified.
