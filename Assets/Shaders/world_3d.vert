#version 450

layout(location = 0) in vec3 inPosition;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec2 inUv;
layout(location = 3) in vec2 inUv1;
layout(location = 4) in vec4 inTangent;
layout(location = 5) in vec4 inColor;

layout(set = 1, binding = 0, std140) uniform VertexUniforms {
    mat4 model;
    mat4 viewProjection;
} ubo;

layout(location = 0) out vec3 worldPosition;
layout(location = 1) out vec3 worldNormal;
layout(location = 2) out vec2 uv;
layout(location = 3) out vec2 uv1;
layout(location = 4) out vec4 worldTangent;
layout(location = 5) out vec4 vertexColor;

void main() {
    mat3 modelLinear = mat3(ubo.model);
    vec4 world = ubo.model * vec4(inPosition, 1.0);
    worldPosition = world.xyz;
    worldNormal = normalize(transpose(inverse(modelLinear)) * inNormal);
    uv = inUv;
    uv1 = inUv1;
    if (abs(inTangent.w) > 0.5) {
        vec3 tangent = normalize(modelLinear * inTangent.xyz);
        float orientation = determinant(modelLinear) < 0.0 ? -1.0 : 1.0;
        worldTangent = vec4(tangent, inTangent.w * orientation);
    } else {
        worldTangent = vec4(0.0);
    }
    vertexColor = inColor;
    gl_Position = ubo.viewProjection * world;
}
