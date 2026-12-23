#version 450

layout(location = 0) in vec2 uv;
layout(location = 1) in vec4 tintAlpha;

layout(set = 2, binding = 0) uniform sampler2D smokeTexture;
layout(location = 0) out vec4 outColor;

void main() {
    vec4 smoke = texture(smokeTexture, uv);
    float alpha = smoke.a * tintAlpha.a;
    if (alpha < 0.008) discard;
    vec3 color = smoke.rgb * tintAlpha.rgb;
    outColor = vec4(color, alpha);
}
