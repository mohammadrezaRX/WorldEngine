# Your World Engine — Architecture

## Runtime 3D path

The default Engine runtime now creates an SDL3 OpenGL window and initializes the OpenGL 3.3 Core renderer. SDL owns the native window and event queue. Renderer3D owns the GL context and GPU objects; the game/world layer does not expose SDL or OpenGL types.

Frame flow:

1. SDL3 polls platform events.
2. Engine updates the active camera and scene.
3. Renderer3D updates the drawable viewport and clears color/depth buffers.
4. Camera3D supplies view and perspective projection matrices.
5. World3D objects submit mesh handles, Transform3D matrices and Material3D values.
6. Renderer3D binds GPU mesh buffers, uploads per-object uniforms and issues indexed triangle draws.
7. SDL_GL_SwapWindow presents the frame.

## 3D math and scene model

- Vec3 provides three-component vector operations, dot and cross products.
- Mat4 stores 16 floats in column-major order and provides identity, translation, scale, Euler rotation, perspective and look-at matrices.
- Transform3D composes translation, Euler rotation and scale.
- Camera3D contains eye position, target, up vector, vertical field of view, aspect ratio and near/far clipping planes.
- Mesh3D stores position, normal, UV and indexed triangle data. Built-in generators currently provide a cube, horizontal plane and UV sphere.
- World3D owns GameObject3D instances. Each object references a Renderer3D mesh handle and stores its transform and material values.

## Renderer3D backend

Renderer3D requests an OpenGL 3.3 Core context through SDL3. OpenGL entry points are loaded after the context becomes current using SDL_GL_GetProcAddress. The renderer owns the shader program, VAO/VBO/EBO resources and context lifetime.

The initial shader performs directional diffuse and Blinn-Phong-style specular lighting using base color, roughness and metallic inputs. It enables depth testing and uses a perspective camera. It is a starter lit-material shader, not a complete physically based renderer.

The current renderer does not yet provide:
- texture sampling or material texture sets
- tangent-space normal mapping
- physically based Cook-Torrance BRDF / image-based lighting
- shadow maps, multiple light types or clustered lighting
- frustum culling, instancing or draw-call batching
- model import, editor gizmos or GUI overlay

## Platform and lifetime rules

- SDL3 owns the window and input events.
- Window configures the OpenGL pixel format/profile before creating an OpenGL window.
- Renderer3D creates the GL context after the window exists.
- GPU resources must be destroyed before the window/context is destroyed.
- OpenGL functions are called only while the renderer's context is current.
- Renderer internals remain private; public game headers expose engine-owned types.

## Legacy 2D subsystems

The previous Renderer2D, World2D, Box2DWorld2D and MaterialSimulation2D code remains in the project for compatibility and reference. Box2D is a 2D physics library; the granular solver and PBF/SPH water code are also 2D. They are not currently connected to World3D or Renderer3D.

## Next architecture milestones

1. Add texture/resource lifetime management and GPU texture uploads.
2. Implement a validated PBR material pipeline with tangent frames and normal maps.
3. Add a dedicated 3D physics backend and 3D collision/contact data.
4. Design 3D granular DEM and multiscale clusters as a 3D solver; do not reinterpret 2D particles as 3D.
5. Add scene serialization, selection, transform gizmos, import and profiling.

## Tests

YourWorldMath3DTests covers vector cross products, matrix composition, look-at and perspective matrices, Transform3D, generated primitive mesh topology, and World3D object management. The existing Box2D and MaterialSimulation test suites continue to test their separate 2D subsystems.
