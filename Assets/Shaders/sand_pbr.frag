#version 450

layout(location = 0) in vec3 worldPosition;
layout(location = 1) in vec3 worldNormal;
layout(location = 2) in vec2 uv;
layout(location = 3) in vec3 tint;

layout(set = 2, binding = 0) uniform sampler2D albedoMap;
layout(set = 2, binding = 1) uniform sampler2D normalMap;
layout(set = 2, binding = 2) uniform sampler2D roughnessMap;

layout(set = 3, binding = 0, std140) uniform SandFragmentUniforms {
    vec4 cameraPosition;
    vec4 lightDirection;
    vec4 lighting;
} frame;

layout(location = 0) out vec4 outColor;

const float PI = 3.14159265359;

mat3 cotangentFrame(vec3 N, vec3 P, vec2 texcoord) {
    vec3 dp1 = dFdx(P);
    vec3 dp2 = dFdy(P);
    vec2 duv1 = dFdx(texcoord);
    vec2 duv2 = dFdy(texcoord);
    vec3 T = dp1 * duv2.y - dp2 * duv1.y;
    vec3 B = -dp1 * duv2.x + dp2 * duv1.x;
    float invMax = inversesqrt(max(max(dot(T, T), dot(B, B)), 1.0e-8));
    return mat3(T * invMax, B * invMax, N);
}

float distributionGGX(vec3 N, vec3 H, float roughness) {
    float a = roughness * roughness;
    float a2 = a * a;
    float NdotH = max(dot(N, H), 0.0);
    float denominator = NdotH * NdotH * (a2 - 1.0) + 1.0;
    return a2 / max(PI * denominator * denominator, 0.0001);
}

float geometrySchlick(float NdotV, float roughness) {
    float r = roughness + 1.0;
    float k = (r * r) / 8.0;
    return NdotV / max(NdotV * (1.0 - k) + k, 0.0001);
}

vec3 fresnelSchlick(float cosine, vec3 F0) {
    return F0 + (1.0 - F0) * pow(clamp(1.0 - cosine, 0.0, 1.0), 5.0);
}

float outputDither(vec2 pixelPosition) {
    // Keep the 8-bit SDR output from forming visible rings in smooth lighting gradients.
    return fract(52.9829189 * fract(dot(pixelPosition,
        vec2(0.06711056, 0.00583715))));
}

vec3 applyOutputDither(vec3 encodedColor) {
    // Final-stage sub-LSB noise avoids visible quantization bands on ground gradients.
    float noise = fract(52.9829189 * fract(dot(gl_FragCoord.xy,
        vec2(0.06711056, 0.00583715))));
    return clamp(encodedColor + vec3((noise - 0.5) / 255.0),
                  vec3(0.0), vec3(1.0));
}

void main() {
    vec3 baseColor = pow(max(texture(albedoMap, uv).rgb, vec3(0.001)), vec3(2.2));
    baseColor *= tint;
    vec3 geometricNormal = normalize(worldNormal);
    vec3 tangentNormal = normalize(texture(normalMap, uv).xyz * 2.0 - 1.0);
    vec3 N = normalize(cotangentFrame(geometricNormal, worldPosition, uv) * tangentNormal);
    vec3 V = normalize(frame.cameraPosition.xyz - worldPosition);
    vec3 L = normalize(-frame.lightDirection.xyz);
    vec3 H = normalize(V + L);

    float roughness = clamp(texture(roughnessMap, uv).r, 0.28, 1.0);
    float NdotL = max(dot(N, L), 0.0);
    float NdotV = max(dot(N, V), 0.0);
    vec3 F0 = vec3(0.04);
    vec3 F = fresnelSchlick(max(dot(H, V), 0.0), F0);
    float D = distributionGGX(N, H, roughness);
    float G = geometrySchlick(NdotV, roughness) * geometrySchlick(NdotL, roughness);
    vec3 specular = (D * G * F) / max(4.0 * NdotV * NdotL, 0.001);
    vec3 kD = (vec3(1.0) - F);
    vec3 radiance = frame.lighting.yzw;
    vec3 direct = (kD * baseColor / PI + specular) * radiance * NdotL;
    vec3 ambient = baseColor * frame.lighting.x;
    vec3 color = ambient + direct;
    color = color / (color + vec3(1.0));
    color = applyOutputDither(pow(max(color, vec3(0.0)), vec3(1.0 / 2.2)));
    color = clamp(color + vec3((outputDither(gl_FragCoord.xy) - 0.5) / 255.0),
                   vec3(0.0), vec3(1.0));
    outColor = vec4(color, 1.0);
}
