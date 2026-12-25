#version 450

layout(location = 0) in vec3 inPosition;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec2 inUv;
layout(location = 3) in vec3 inTangent;
layout(location = 4) in float inTangentSign;

layout(set = 1, binding = 0, std140) uniform VertexUniforms {
    mat4 model;
    mat4 viewProjection;
    mat4 lightViewProjection;
} ubo;

layout(location = 0) out vec3 worldPosition;
layout(location = 1) out vec3 worldNormal;
layout(location = 2) out vec2 uv;
layout(location = 3) out vec3 worldTangent;
layout(location = 4) out float tangentSign;
layout(location = 5) out vec4 shadowPosition;

void main() {
    vec4 world = ubo.model * vec4(inPosition, 1.0);
    mat3 normalMatrix = transpose(inverse(mat3(ubo.model)));
    worldPosition = world.xyz;
    worldNormal = normalize(normalMatrix * inNormal);
    mat3 linearModel = mat3(ubo.model);
    worldTangent = normalize(linearModel * inTangent);
    tangentSign = inTangentSign * (determinant(linearModel) < 0.0 ? -1.0 : 1.0);
    shadowPosition = ubo.lightViewProjection * world;
    uv = inUv;
    gl_Position = ubo.viewProjection * world;
}
