#version 450

layout(location = 0) in vec2 shadowUv;
layout(location = 0) out float outShadowDepth;

layout(set = 2, binding = 0) uniform sampler2D baseColorMap;

layout(set = 3, binding = 0, std140) uniform ShadowMaterialUniforms {
    vec4 alphaParameters; // mask enabled, cutoff, base alpha, reserved
    vec4 uvScaleOffset;
    vec4 uvRotation; // x: sin(rotation), y: cos(rotation)
} material;

void main() {
    if (material.alphaParameters.x > 0.5) {
        vec2 scaledUv = shadowUv * material.uvScaleOffset.xy;
        vec2 transformedUv = vec2(
            material.uvRotation.y * scaledUv.x - material.uvRotation.x * scaledUv.y,
            material.uvRotation.x * scaledUv.x + material.uvRotation.y * scaledUv.y
        ) + material.uvScaleOffset.zw;
        float alpha = texture(baseColorMap, transformedUv).a *
                      material.alphaParameters.z;
        if (alpha < material.alphaParameters.y) discard;
    }
    outShadowDepth = gl_FragCoord.z;
}
