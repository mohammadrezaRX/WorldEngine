#version 450

layout(location = 0) in vec3 inPosition;
layout(location = 2) in vec2 inUv;

layout(set = 1, binding = 0, std140) uniform ShadowVertexUniforms {
    mat4 model;
    mat4 lightViewProjection;
} ubo;

layout(location = 0) out vec2 shadowUv;

void main() {
    gl_Position = ubo.lightViewProjection * ubo.model * vec4(inPosition, 1.0);
    shadowUv = inUv;
}
