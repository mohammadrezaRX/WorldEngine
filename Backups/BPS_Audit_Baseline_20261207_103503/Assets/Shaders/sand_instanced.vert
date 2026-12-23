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

const float TAU = 6.28318530718;

vec3 rotateX(vec3 p, float a) {
    float c = cos(a);
    float s = sin(a);
    return vec3(p.x, c * p.y - s * p.z, s * p.y + c * p.z);
}
vec3 rotateY(vec3 p, float a) {
    float c = cos(a);
    float s = sin(a);
    return vec3(c * p.x + s * p.z, p.y, -s * p.x + c * p.z);
}
vec3 rotateZ(vec3 p, float a) {
    float c = cos(a);
    float s = sin(a);
    return vec3(c * p.x - s * p.y, s * p.x + c * p.y, p.z);
}
vec3 rotateGrain(vec3 p, vec3 angles) {
    return rotateZ(rotateY(rotateX(p, angles.x), angles.y), angles.z);
}

void main() {
    vec3 scale = max(inInstanceScaleTiling.xyz, vec3(0.0001));
    // A negative seed is reserved for the large static ground tile: it must
    // stay perfectly horizontal instead of receiving random grain rotation.
    bool isGroundTile = inInstancePosition.w < -0.5;
    float seed = fract(abs(inInstancePosition.w));
    vec3 angles = isGroundTile ? vec3(0.0) : vec3(
        (fract(seed * 1.61803398875) - 0.5) * 0.78,
        seed * TAU,
        (fract(seed * 2.41421356237) - 0.5) * 0.78
    );

    vec3 localPosition = rotateGrain(inPosition * scale, angles);
    // The ground's scale is non-uniform too; inverse-scale normals keep it level.
    vec3 localNormal = rotateGrain(inNormal / scale, angles);
    worldPosition = inInstancePosition.xyz + localPosition;
    worldNormal = normalize(localNormal);
    uv = inUv * inInstanceScaleTiling.w;
    tint = inInstanceTint.rgb;
    gl_Position = frame.viewProjection * vec4(worldPosition, 1.0);
}
