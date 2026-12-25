#version 450

layout(location = 2) in vec2 uv;
layout(set = 2, binding = 0) uniform sampler2D spriteTexture;
layout(set = 3, binding = 0, std140) uniform SpriteFragmentUniforms {
    vec4 tint;
} sprite;
layout(location = 0) out vec4 outColor;

void main() {
    vec4 sampleColor = texture(spriteTexture, uv);
    outColor = vec4(sampleColor.rgb * sprite.tint.rgb,
                    sampleColor.a * sprite.tint.a);
}
