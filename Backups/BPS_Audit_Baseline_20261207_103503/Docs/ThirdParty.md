# Third-party components

## Box2D 3.2.0

- Project: https://github.com/erincatto/box2d
- Documentation: https://box2d.org/documentation/
- Version pinned by CMake FetchContent: `v3.2.0`
- License: zlib (see the Box2D repository `LICENSE` file)
- Role: 2D rigid-body simulation backend behind `yw::physics::Box2DWorld2D`.

Your World Engine owns the public adapter API. Box2D provides the underlying 2D
collision detection, contact constraints, solver, friction, restitution, sleeping,
and continuous-collision facilities. The adapter is deliberately isolated so a
future custom solver or a separate DEM particle solver can be integrated without
exposing Box2D types throughout the engine.