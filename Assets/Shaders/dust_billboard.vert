#version 450

layout(location = 0) in vec2 inCorner;
layout(location = 1) in vec2 inUv;
layout(location = 2) in vec4 inCenterSize;
layout(location = 3) in vec4 inTintAlpha;
layout(location = 4) in vec4 inRotation;

layout(set = 1, binding = 0, std140) uniform DustVertexUniforms {
    mat4 viewProjection;
    vec4 cameraRight;
    vec4 cameraUp;
} frame;

layout(location = 0) out vec2 uv;
layout(location = 1) out vec4 tintAlpha;

void main() {
    float c = cos(inRotation.x);
    float s = sin(inRotation.x);
    vec2 rotated = vec2(
        inCorner.x * c - inCorner.y * s,
        inCorner.x * s + inCorner.y * c
    );
    vec3 worldPosition = inCenterSize.xyz +
        frame.cameraRight.xyz * (rotated.x * inCenterSize.w) +
        frame.cameraUp.xyz * (rotated.y * inCenterSize.w);
    float frameIndex = clamp(floor(inRotation.y + 0.5), 0.0, 15.0);
    vec2 atlasCell = vec2(mod(frameIndex, 4.0), floor(frameIndex / 4.0));
    const float atlasSize = 4.0;
    const float inset = 0.006;
    uv = (atlasCell + mix(vec2(inset), vec2(1.0 - inset), inUv)) / atlasSize;
    tintAlpha = inTintAlpha;
    gl_Position = frame.viewProjection * vec4(worldPosition, 1.0);
}
