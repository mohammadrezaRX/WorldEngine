#include "YourWorld/Renderer/Renderer3D.hpp"

#include <SDL3/SDL.h>

#include <algorithm>
#include <cstddef>
#include <iostream>
#include <unordered_map>
#include <vector>

#if defined(_WIN32)
#define YW_GL_CALL __stdcall
#else
#define YW_GL_CALL
#endif

namespace yw::renderer {
namespace gl {
using Enum = unsigned int;
using UInt = unsigned int;
using Int = int;
using Sizei = int;
using Bool = unsigned char;
using Float = float;
using SizePtr = std::ptrdiff_t;
using Char = char;

constexpr Enum ArrayBuffer = 0x8892;
constexpr Enum ElementArrayBuffer = 0x8893;
constexpr Enum StaticDraw = 0x88E4;
constexpr Enum FloatType = 0x1406;
constexpr Enum UnsignedInt = 0x1405;
constexpr Enum Triangles = 0x0004;
constexpr Enum VertexShader = 0x8B31;
constexpr Enum FragmentShader = 0x8B30;
constexpr Enum CompileStatus = 0x8B81;
constexpr Enum LinkStatus = 0x8B82;
constexpr Enum InfoLogLength = 0x8B84;
constexpr Enum DepthTest = 0x0B71;
constexpr Enum Less = 0x0201;
constexpr Enum ColorBufferBit = 0x00004000;
constexpr Enum DepthBufferBit = 0x00000100;
constexpr Bool False = 0;

struct Api final {
    void (YW_GL_CALL *GenVertexArrays)(Sizei, UInt*) = nullptr;
    void (YW_GL_CALL *BindVertexArray)(UInt) = nullptr;
    void (YW_GL_CALL *DeleteVertexArrays)(Sizei, const UInt*) = nullptr;
    void (YW_GL_CALL *GenBuffers)(Sizei, UInt*) = nullptr;
    void (YW_GL_CALL *BindBuffer)(Enum, UInt) = nullptr;
    void (YW_GL_CALL *BufferData)(Enum, SizePtr, const void*, Enum) = nullptr;
    void (YW_GL_CALL *DeleteBuffers)(Sizei, const UInt*) = nullptr;
    void (YW_GL_CALL *EnableVertexAttribArray)(UInt) = nullptr;
    void (YW_GL_CALL *VertexAttribPointer)(UInt, Int, Enum, Bool, Sizei, const void*) = nullptr;
    UInt (YW_GL_CALL *CreateShader)(Enum) = nullptr;
    void (YW_GL_CALL *ShaderSource)(UInt, Sizei, const Char* const*, const Int*) = nullptr;
    void (YW_GL_CALL *CompileShader)(UInt) = nullptr;
    void (YW_GL_CALL *GetShaderiv)(UInt, Enum, Int*) = nullptr;
    void (YW_GL_CALL *GetShaderInfoLog)(UInt, Sizei, Sizei*, Char*) = nullptr;
    void (YW_GL_CALL *DeleteShader)(UInt) = nullptr;
    UInt (YW_GL_CALL *CreateProgram)() = nullptr;
    void (YW_GL_CALL *AttachShader)(UInt, UInt) = nullptr;
    void (YW_GL_CALL *LinkProgram)(UInt) = nullptr;
    void (YW_GL_CALL *GetProgramiv)(UInt, Enum, Int*) = nullptr;
    void (YW_GL_CALL *GetProgramInfoLog)(UInt, Sizei, Sizei*, Char*) = nullptr;
    void (YW_GL_CALL *DeleteProgram)(UInt) = nullptr;
    void (YW_GL_CALL *UseProgram)(UInt) = nullptr;
    Int (YW_GL_CALL *GetUniformLocation)(UInt, const Char*) = nullptr;
    void (YW_GL_CALL *UniformMatrix4fv)(Int, Sizei, Bool, const Float*) = nullptr;
    void (YW_GL_CALL *Uniform3f)(Int, Float, Float, Float) = nullptr;
    void (YW_GL_CALL *Uniform1f)(Int, Float) = nullptr;
    void (YW_GL_CALL *DrawElements)(Enum, Sizei, Enum, const void*) = nullptr;
    void (YW_GL_CALL *Enable)(Enum) = nullptr;
    void (YW_GL_CALL *DepthFunc)(Enum) = nullptr;
    void (YW_GL_CALL *ClearColor)(Float, Float, Float, Float) = nullptr;
    void (YW_GL_CALL *Clear)(Enum) = nullptr;
    void (YW_GL_CALL *Viewport)(Int, Int, Sizei, Sizei) = nullptr;

    [[nodiscard]] bool load() {
#define YW_LOAD_GL(member) \
        member = reinterpret_cast<decltype(member)>(SDL_GL_GetProcAddress("gl" #member)); \
        if (member == nullptr) { \
            std::cerr << "[Renderer3D] Missing OpenGL entry point: gl" #member << '\n'; \
            return false; \
        }
        YW_LOAD_GL(GenVertexArrays)
        YW_LOAD_GL(BindVertexArray)
        YW_LOAD_GL(DeleteVertexArrays)
        YW_LOAD_GL(GenBuffers)
        YW_LOAD_GL(BindBuffer)
        YW_LOAD_GL(BufferData)
        YW_LOAD_GL(DeleteBuffers)
        YW_LOAD_GL(EnableVertexAttribArray)
        YW_LOAD_GL(VertexAttribPointer)
        YW_LOAD_GL(CreateShader)
        YW_LOAD_GL(ShaderSource)
        YW_LOAD_GL(CompileShader)
        YW_LOAD_GL(GetShaderiv)
        YW_LOAD_GL(GetShaderInfoLog)
        YW_LOAD_GL(DeleteShader)
        YW_LOAD_GL(CreateProgram)
        YW_LOAD_GL(AttachShader)
        YW_LOAD_GL(LinkProgram)
        YW_LOAD_GL(GetProgramiv)
        YW_LOAD_GL(GetProgramInfoLog)
        YW_LOAD_GL(DeleteProgram)
        YW_LOAD_GL(UseProgram)
        YW_LOAD_GL(GetUniformLocation)
        YW_LOAD_GL(UniformMatrix4fv)
        YW_LOAD_GL(Uniform3f)
        YW_LOAD_GL(Uniform1f)
        YW_LOAD_GL(DrawElements)
        YW_LOAD_GL(Enable)
        YW_LOAD_GL(DepthFunc)
        YW_LOAD_GL(ClearColor)
        YW_LOAD_GL(Clear)
        YW_LOAD_GL(Viewport)
#undef YW_LOAD_GL
        return true;
    }
};
} // namespace gl

namespace {
struct GpuMesh final {
    gl::UInt vao = 0;
    gl::UInt vertexBuffer = 0;
    gl::UInt indexBuffer = 0;
    gl::Sizei indexCount = 0;
};

constexpr const char* vertexShaderSource = R"GLSL(
#version 330 core
layout (location = 0) in vec3 aPosition;
layout (location = 1) in vec3 aNormal;
layout (location = 2) in vec2 aUv;

uniform mat4 uModel;
uniform mat4 uViewProjection;

out vec3 vWorldPosition;
out vec3 vWorldNormal;
out vec2 vUv;

void main() {
    vec4 worldPosition = uModel * vec4(aPosition, 1.0);
    vWorldPosition = worldPosition.xyz;
    vWorldNormal = mat3(transpose(inverse(uModel))) * aNormal;
    vUv = aUv;
    gl_Position = uViewProjection * worldPosition;
}
)GLSL";

constexpr const char* fragmentShaderSource = R"GLSL(
#version 330 core
in vec3 vWorldPosition;
in vec3 vWorldNormal;
in vec2 vUv;

uniform vec3 uBaseColor;
uniform vec3 uCameraPosition;
uniform vec3 uLightDirection;
uniform float uRoughness;
uniform float uMetallic;

out vec4 FragColor;

void main() {
    vec3 albedo = max(uBaseColor, vec3(0.0));
    vec3 normal = normalize(vWorldNormal);
    vec3 lightDir = normalize(-uLightDirection);
    vec3 viewDir = normalize(uCameraPosition - vWorldPosition);
    vec3 halfwayDir = normalize(lightDir + viewDir);

    float roughness = clamp(uRoughness, 0.04, 1.0);
    float metallic = clamp(uMetallic, 0.0, 1.0);
    float diffuseTerm = max(dot(normal, lightDir), 0.0);
    float specularPower = mix(128.0, 4.0, roughness);
    float specularTerm = pow(max(dot(normal, halfwayDir), 0.0), specularPower);
    vec3 f0 = mix(vec3(0.04), albedo, metallic);

    vec3 ambient = albedo * 0.18;
    vec3 diffuse = albedo * diffuseTerm * 0.78 * (1.0 - metallic);
    vec3 specular = f0 * specularTerm * (1.0 - roughness * 0.55);
    vec3 color = ambient + diffuse + specular;
    color = color / (color + vec3(1.0));
    color = pow(max(color, vec3(0.0)), vec3(1.0 / 2.2));
    FragColor = vec4(color, 1.0);
}
)GLSL";

[[nodiscard]] gl::UInt compileShader(gl::Api& api, gl::Enum type, const char* source) {
    const gl::UInt shader = api.CreateShader(type);
    if (shader == 0) return 0;
    api.ShaderSource(shader, 1, &source, nullptr);
    api.CompileShader(shader);

    gl::Int compiled = 0;
    api.GetShaderiv(shader, gl::CompileStatus, &compiled);
    if (compiled == 0) {
        gl::Int logLength = 0;
        api.GetShaderiv(shader, gl::InfoLogLength, &logLength);
        std::vector<char> log(static_cast<std::size_t>(std::max(logLength, 1)), '\0');
        api.GetShaderInfoLog(shader, static_cast<gl::Sizei>(log.size()), nullptr, log.data());
        std::cerr << "[Renderer3D] Shader compilation failed:\n" << log.data() << '\n';
        api.DeleteShader(shader);
        return 0;
    }
    return shader;
}

[[nodiscard]] gl::UInt createProgram(gl::Api& api) {
    const gl::UInt vertex = compileShader(api, gl::VertexShader, vertexShaderSource);
    if (vertex == 0) return 0;
    const gl::UInt fragment = compileShader(api, gl::FragmentShader, fragmentShaderSource);
    if (fragment == 0) {
        api.DeleteShader(vertex);
        return 0;
    }

    const gl::UInt program = api.CreateProgram();
    if (program == 0) {
        api.DeleteShader(vertex);
        api.DeleteShader(fragment);
        return 0;
    }
    api.AttachShader(program, vertex);
    api.AttachShader(program, fragment);
    api.LinkProgram(program);
    api.DeleteShader(vertex);
    api.DeleteShader(fragment);

    gl::Int linked = 0;
    api.GetProgramiv(program, gl::LinkStatus, &linked);
    if (linked == 0) {
        gl::Int logLength = 0;
        api.GetProgramiv(program, gl::InfoLogLength, &logLength);
        std::vector<char> log(static_cast<std::size_t>(std::max(logLength, 1)), '\0');
        api.GetProgramInfoLog(program, static_cast<gl::Sizei>(log.size()), nullptr, log.data());
        std::cerr << "[Renderer3D] Shader program linking failed:\n" << log.data() << '\n';
        api.DeleteProgram(program);
        return 0;
    }
    return program;
}
} // namespace

class Renderer3D::Impl final {
public:
    SDL_Window* window = nullptr;
    SDL_GLContext context = nullptr;
    bool vsyncEnabled = false;
    gl::Api api{};
    gl::UInt program = 0;
    gl::Int modelLocation = -1;
    gl::Int viewProjectionLocation = -1;
    gl::Int baseColorLocation = -1;
    gl::Int cameraPositionLocation = -1;
    gl::Int lightDirectionLocation = -1;
    gl::Int roughnessLocation = -1;
    gl::Int metallicLocation = -1;
    Camera3D camera{};
    int viewportWidth = 0;
    int viewportHeight = 0;
    std::unordered_map<MeshHandle, GpuMesh> meshes;
    MeshHandle nextMeshHandle = 1;
};

Renderer3D::~Renderer3D() {
    destroy();
}

bool Renderer3D::create(void* nativeWindow) {
    if (nativeWindow == nullptr) {
        std::cerr << "[Renderer3D] Cannot create renderer: window handle is null.\n";
        return false;
    }
    if (isReady()) return true;
    if (impl_ == nullptr) impl_ = new Impl{};

    impl_->window = static_cast<SDL_Window*>(nativeWindow);
    impl_->context = SDL_GL_CreateContext(impl_->window);
    if (impl_->context == nullptr) {
        std::cerr << "[Renderer3D] OpenGL context creation failed: " << SDL_GetError() << '\n';
        destroy();
        return false;
    }
    impl_->vsyncEnabled = SDL_GL_SetSwapInterval(1);

    if (!impl_->api.load()) {
        destroy();
        return false;
    }
    impl_->program = createProgram(impl_->api);
    if (impl_->program == 0) {
        destroy();
        return false;
    }

    impl_->modelLocation = impl_->api.GetUniformLocation(impl_->program, "uModel");
    impl_->viewProjectionLocation = impl_->api.GetUniformLocation(impl_->program, "uViewProjection");
    impl_->baseColorLocation = impl_->api.GetUniformLocation(impl_->program, "uBaseColor");
    impl_->cameraPositionLocation = impl_->api.GetUniformLocation(impl_->program, "uCameraPosition");
    impl_->lightDirectionLocation = impl_->api.GetUniformLocation(impl_->program, "uLightDirection");
    impl_->roughnessLocation = impl_->api.GetUniformLocation(impl_->program, "uRoughness");
    impl_->metallicLocation = impl_->api.GetUniformLocation(impl_->program, "uMetallic");

    impl_->api.Enable(gl::DepthTest);
    impl_->api.DepthFunc(gl::Less);
    std::cout << "[Renderer3D] OpenGL 3.3 core renderer initialized.\n";
    return true;
}

MeshHandle Renderer3D::createMesh(const Mesh3D& mesh) {
    if (!isReady() || !mesh.isValid()) return 0;

    GpuMesh gpu{};
    impl_->api.GenVertexArrays(1, &gpu.vao);
    impl_->api.GenBuffers(1, &gpu.vertexBuffer);
    impl_->api.GenBuffers(1, &gpu.indexBuffer);
    if (gpu.vao == 0 || gpu.vertexBuffer == 0 || gpu.indexBuffer == 0) {
        if (gpu.vao != 0) impl_->api.DeleteVertexArrays(1, &gpu.vao);
        if (gpu.vertexBuffer != 0) impl_->api.DeleteBuffers(1, &gpu.vertexBuffer);
        if (gpu.indexBuffer != 0) impl_->api.DeleteBuffers(1, &gpu.indexBuffer);
        return 0;
    }

    impl_->api.BindVertexArray(gpu.vao);
    impl_->api.BindBuffer(gl::ArrayBuffer, gpu.vertexBuffer);
    impl_->api.BufferData(gl::ArrayBuffer,
        static_cast<gl::SizePtr>(mesh.vertices.size() * sizeof(MeshVertex3D)),
        mesh.vertices.data(), gl::StaticDraw);
    impl_->api.BindBuffer(gl::ElementArrayBuffer, gpu.indexBuffer);
    impl_->api.BufferData(gl::ElementArrayBuffer,
        static_cast<gl::SizePtr>(mesh.indices.size() * sizeof(std::uint32_t)),
        mesh.indices.data(), gl::StaticDraw);

    constexpr gl::Sizei stride = static_cast<gl::Sizei>(sizeof(MeshVertex3D));
    impl_->api.EnableVertexAttribArray(0);
    impl_->api.VertexAttribPointer(0, 3, gl::FloatType, gl::False, stride,
        reinterpret_cast<const void*>(offsetof(MeshVertex3D, position)));
    impl_->api.EnableVertexAttribArray(1);
    impl_->api.VertexAttribPointer(1, 3, gl::FloatType, gl::False, stride,
        reinterpret_cast<const void*>(offsetof(MeshVertex3D, normal)));
    impl_->api.EnableVertexAttribArray(2);
    impl_->api.VertexAttribPointer(2, 2, gl::FloatType, gl::False, stride,
        reinterpret_cast<const void*>(offsetof(MeshVertex3D, uv)));
    impl_->api.BindVertexArray(0);

    gpu.indexCount = static_cast<gl::Sizei>(mesh.indices.size());
    const MeshHandle handle = impl_->nextMeshHandle++;
    impl_->meshes.emplace(handle, gpu);
    return handle;
}

void Renderer3D::destroyMesh(MeshHandle handle) noexcept {
    if (impl_ == nullptr || impl_->context == nullptr) return;
    const auto it = impl_->meshes.find(handle);
    if (it == impl_->meshes.end()) return;
    impl_->api.DeleteVertexArrays(1, &it->second.vao);
    impl_->api.DeleteBuffers(1, &it->second.vertexBuffer);
    impl_->api.DeleteBuffers(1, &it->second.indexBuffer);
    impl_->meshes.erase(it);
}

void Renderer3D::setCamera(const Camera3D& camera) noexcept {
    if (impl_ == nullptr) return;
    impl_->camera = camera;
    if (impl_->viewportHeight > 0) {
        impl_->camera.aspectRatio = static_cast<float>(impl_->viewportWidth) /
            static_cast<float>(impl_->viewportHeight);
    }
}

void Renderer3D::beginFrame(Color clearColor) noexcept {
    if (!isReady()) return;
    int width = 0;
    int height = 0;
    (void)SDL_GetWindowSizeInPixels(impl_->window, &width, &height);
    if (width <= 0 || height <= 0) return;
    impl_->viewportWidth = width;
    impl_->viewportHeight = height;
    impl_->camera.aspectRatio = static_cast<float>(width) / static_cast<float>(height);

    impl_->api.Viewport(0, 0, width, height);
    impl_->api.ClearColor(
        static_cast<float>(clearColor.r) / 255.0f,
        static_cast<float>(clearColor.g) / 255.0f,
        static_cast<float>(clearColor.b) / 255.0f,
        static_cast<float>(clearColor.a) / 255.0f);
    impl_->api.Clear(gl::ColorBufferBit | gl::DepthBufferBit);
}

void Renderer3D::drawMesh(
    MeshHandle mesh, const Transform3D& transform, const Material3D& material) noexcept {
    if (!isReady()) return;
    const auto it = impl_->meshes.find(mesh);
    if (it == impl_->meshes.end()) return;

    const Mat4 model = transform.matrix();
    const Mat4 viewProjection = impl_->camera.viewProjectionMatrix();
    impl_->api.UseProgram(impl_->program);
    impl_->api.UniformMatrix4fv(impl_->modelLocation, 1, gl::False, model.data());
    impl_->api.UniformMatrix4fv(
        impl_->viewProjectionLocation, 1, gl::False, viewProjection.data());
    impl_->api.Uniform3f(
        impl_->baseColorLocation, material.baseColor.x, material.baseColor.y, material.baseColor.z);
    impl_->api.Uniform3f(
        impl_->cameraPositionLocation,
        impl_->camera.position.x, impl_->camera.position.y, impl_->camera.position.z);
    impl_->api.Uniform3f(impl_->lightDirectionLocation, -0.45f, -1.0f, -0.35f);
    impl_->api.Uniform1f(impl_->roughnessLocation, std::clamp(material.roughness, 0.04f, 1.0f));
    impl_->api.Uniform1f(impl_->metallicLocation, std::clamp(material.metallic, 0.0f, 1.0f));
    impl_->api.BindVertexArray(it->second.vao);
    impl_->api.DrawElements(gl::Triangles, it->second.indexCount, gl::UnsignedInt, nullptr);
    impl_->api.BindVertexArray(0);
}

void Renderer3D::endFrame() noexcept {
    if (impl_ != nullptr && impl_->context != nullptr && impl_->window != nullptr) {
        SDL_GL_SwapWindow(impl_->window);
    }
}

void Renderer3D::destroy() noexcept {
    if (impl_ == nullptr) return;
    if (impl_->context != nullptr) {
        for (auto& [handle, mesh] : impl_->meshes) {
            (void)handle;
            if (impl_->api.DeleteVertexArrays != nullptr && mesh.vao != 0) {
                impl_->api.DeleteVertexArrays(1, &mesh.vao);
            }
            if (impl_->api.DeleteBuffers != nullptr && mesh.vertexBuffer != 0) {
                impl_->api.DeleteBuffers(1, &mesh.vertexBuffer);
            }
            if (impl_->api.DeleteBuffers != nullptr && mesh.indexBuffer != 0) {
                impl_->api.DeleteBuffers(1, &mesh.indexBuffer);
            }
        }
        impl_->meshes.clear();
        if (impl_->program != 0 && impl_->api.DeleteProgram != nullptr) {
            impl_->api.DeleteProgram(impl_->program);
        }
        SDL_GL_DestroyContext(impl_->context);
        impl_->context = nullptr;
    }
    delete impl_;
    impl_ = nullptr;
}

bool Renderer3D::isReady() const noexcept {
    return impl_ != nullptr && impl_->context != nullptr && impl_->program != 0;
}

bool Renderer3D::isVSyncEnabled() const noexcept {
    return impl_ != nullptr && impl_->vsyncEnabled;
}

} // namespace yw::renderer
