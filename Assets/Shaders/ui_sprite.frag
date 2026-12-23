#version 450

layout(location = 0) in vec3 worldPosition;
layout(location = 1) in vec3 worldNormal;
layout(location = 2) in vec2 uv;

layout(set = 2, binding = 0) uniform sampler2D spriteTexture;
layout(set = 3, binding = 0, std140) uniform SpriteFragmentUniforms {
    vec4 tint;
} sprite;

layout(location = 0) out vec4 outColor;

void main() {
    vec4 sampled = texture(spriteTexture, uv);
    outColor = vec4(sampled.rgb * sprite.tint.rgb, sampled.a * sprite.tint.a);
}
