# Vehicle Physics (3D)

The shared engine exposes Jolt's four-wheel vehicle constraint through
`yw::PhysicsWorld3D`. The game owns the chassis rigid body and rendering; the
physics backend owns the wheel contact queries, suspension constraints, tire
slip response, differential and transmission.

## Setup

1. Create a dynamic chassis with a box/convex collider, realistic mass, a low
   center-of-mass offset, damping and continuous collision detection.
2. Call `createVehicle(chassisId, settings)` after creating its chassis body.
3. Set the driver inputs before each fixed physics step with `setVehicleInput`.
4. Read each of the four wheel transforms with `getVehicleWheelState` and use
   those transforms for visual tire meshes. The tire visuals are not separate
   rigid bodies; Jolt computes their suspension/contact state independently.
5. Call `removeVehicle` before removing a chassis when it is not being removed
   through `removeBody`.

## Configuration

- `VehicleDriveMode3D` selects front-, rear- or all-wheel drive.
- Front/rear axle positions, track width, tire radius and width describe the
  wheel layout in chassis-local coordinates.
- Suspension frequency, damping and travel define the spring response.
- Global longitudinal and lateral grip scales adjust both axles; front/rear longitudinal and lateral scales multiply those global values independently.
- Chassis friction is combined with tire friction and the contacted surface.
- `enableSuspensionForcePoint=false` keeps forces at the real contact point,
  improving interaction with dynamic objects; enabling a fixed force point can
  improve stability at the cost of less accurate contact interaction.
- Anti-roll bars couple left/right suspension response on each axle.

## Scope

These are reusable engine-level capabilities and therefore live on `main`.
Vehicle models, handling presets, input mappings, HUD and scenery belong in the
individual game branch. The shared Engine renderer imports GLB geometry and PBR materials, including per-map UV transforms. Vehicle-specific models, handling presets, input mappings, HUD and scenery remain owned by each game.
