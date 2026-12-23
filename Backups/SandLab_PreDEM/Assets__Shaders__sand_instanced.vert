#version 450

layout(location = 0) in vec3 inPosition;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec2 inUv;
layout(location = 3) in vec4 inInstancePosition;
layout(location = 4) in vec4 inInstanceScaleTiling;
layout(location = 5) in vec4 inInstanceTint;

layout(set = 1, binding = 0, std140) uniform SandVertexUniforms {
    mat4 viewProjection;
} frame;

layout(location = 0) out vec3 worldPosition;
layout(location = 1) out vec3 worldNormal;
layout(location = 2) out vec2 uv;
layout(location = 3) out vec3 tint;

void main() {
    vec3 scale = max(inInstanceScaleTiling.xyz, vec3(0.0001));
    vec3 localPosition = inPosition * scale;
    worldPosition = inInstancePosition.xyz + localPosition;
    worldNormal = normalize(inNormal / scale);
    uv = inUv * inInstanceScaleTiling.w;
    tint = inInstanceTint.rgb;
    gl_Position = frame.viewProjection * vec4(worldPosition, 1.0);
}
