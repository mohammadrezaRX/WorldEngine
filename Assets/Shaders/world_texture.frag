#version 450

layout(location = 0) in vec3 worldPosition;
layout(location = 1) in vec3 worldNormal;
layout(location = 2) in vec2 uv;

layout(set = 2, binding = 0) uniform sampler2D baseColorMap;
layout(set = 2, binding = 1) uniform sampler2D normalMap;
layout(set = 2, binding = 2) uniform sampler2D roughnessMap;
layout(set = 2, binding = 3) uniform sampler2D ambientOcclusionMap;
layout(set = 2, binding = 4) uniform sampler2D metallicRoughnessMap;
layout(set = 2, binding = 5) uniform sampler2D emissiveMap;

layout(set = 3, binding = 0, std140) uniform PbrTextureUniforms {
    vec4 baseColor;
    vec4 cameraPosition;
    vec4 lightDirection;
    vec4 materialParameters;
    vec4 textureScale;
    vec4 emissiveColor;
} material;

layout(location = 0) out vec4 outColor;
const float PI = 3.14159265359;

mat3 cotangentFrame(vec3 N, vec3 P, vec2 texcoord) {
    vec3 dp1 = dFdx(P), dp2 = dFdy(P);
    vec2 duv1 = dFdx(texcoord), duv2 = dFdy(texcoord);
    float determinant = duv1.x * duv2.y - duv1.y * duv2.x;
    if (abs(determinant) < 1.0e-8) {
        vec3 helper = abs(N.y) < 0.999 ? vec3(0.0, 1.0, 0.0) :
            vec3(1.0, 0.0, 0.0);
        vec3 T = normalize(cross(helper, N));
        vec3 B = normalize(cross(N, T));
        return mat3(T, B, N);
    }

    // Divide by the signed UV determinant. This preserves mirrored UV
    // islands instead of forcing every tangent frame to one handedness.
    vec3 T = (dp1 * duv2.y - dp2 * duv1.y) / determinant;
    vec3 B = (-dp1 * duv2.x + dp2 * duv1.x) / determinant;
    T = normalize(T - N * dot(N, T));
    B = normalize(B - N * dot(N, B) - T * dot(T, B));
    return mat3(T, B, N);
}

float distributionGGX(vec3 N, vec3 H, float roughness) {
    float a = roughness * roughness, a2 = a * a;
    float NdotH = max(dot(N,H),0.0);
    float denominator = NdotH * NdotH * (a2 - 1.0) + 1.0;
    return a2 / max(PI * denominator * denominator, 0.0001);
}
float geometrySchlickGGX(float NdotV, float roughness) {
    float r = roughness + 1.0, k = (r*r) / 8.0;
    return NdotV / max(NdotV * (1.0-k) + k, 0.0001);
}
vec3 fresnelSchlick(float c, vec3 F0) {
    return F0 + (1.0-F0) * pow(clamp(1.0-c,0.0,1.0),5.0);
}

void main() {
    // Flags: base color=1, normal=2, roughness=4, AO=8, metallic-roughness=16, emissive=32.
    int flags = int(material.materialParameters.w + 0.5);
    bool hasBaseColor = (flags & 1) != 0;
    bool hasNormal = (flags & 2) != 0;
    bool hasRoughness = (flags & 4) != 0;
    bool hasAmbientOcclusion = (flags & 8) != 0;
    bool hasMetallicRoughness = (flags & 16) != 0;
    bool hasEmissive = (flags & 32) != 0;

    vec2 tiledUv = uv * max(material.textureScale.xy, vec2(0.001));
    vec3 sampledColor = hasBaseColor ? texture(baseColorMap, tiledUv).rgb : vec3(1.0);
    vec3 albedo = material.baseColor.rgb *
        (hasBaseColor ? pow(max(sampledColor, vec3(0.001)), vec3(2.2)) : vec3(1.0));

    float roughnessSample = 1.0;
    float metallicSample = 1.0;
    if (hasMetallicRoughness) {
        vec4 metallicRoughness = texture(metallicRoughnessMap, tiledUv);
        roughnessSample = metallicRoughness.g;
        metallicSample = metallicRoughness.b;
    } else if (hasRoughness) {
        roughnessSample = texture(roughnessMap, tiledUv).r;
    }
    float roughness = clamp(material.materialParameters.x * roughnessSample, 0.045, 1.0);
    float metallic = clamp(material.materialParameters.y * metallicSample, 0.0, 1.0);
    float ao = hasAmbientOcclusion
        ? clamp(texture(ambientOcclusionMap, tiledUv).r, 0.0, 1.0) : 1.0;

    vec3 geometricNormal = normalize(worldNormal);
    vec3 N = geometricNormal;
    if (hasNormal) {
        vec3 tangentNormal = normalize(texture(normalMap, tiledUv).xyz * 2.0 - 1.0);
        N = normalize(cotangentFrame(geometricNormal, worldPosition, tiledUv) * tangentNormal);
    }
    vec3 V = normalize(material.cameraPosition.xyz-worldPosition);
    vec3 L = normalize(-material.lightDirection.xyz);
    vec3 H = normalize(V+L);
    float NdotL = max(dot(N,L),0.0), NdotV = max(dot(N,V),0.0);
    vec3 F0 = mix(vec3(0.04),albedo,metallic);
    vec3 F = fresnelSchlick(max(dot(H,V),0.0),F0);
    float D = distributionGGX(N,H,roughness);
    float G = geometrySchlickGGX(NdotV,roughness) *
              geometrySchlickGGX(NdotL,roughness);
    vec3 specular = (D*G*F)/max(4.0*NdotV*NdotL,0.001);
    vec3 kD = (vec3(1.0)-F)*(1.0-metallic);
    vec3 radiance = vec3(2.0,1.92,1.78);
    vec3 direct = (kD*albedo/PI+specular)*radiance*NdotL;
    vec3 ambient = albedo*material.materialParameters.z*ao;
    vec3 emissiveSample = hasEmissive
        ? pow(max(texture(emissiveMap, tiledUv).rgb, vec3(0.0)), vec3(2.2))
        : vec3(1.0);
    vec3 emissive = material.emissiveColor.rgb * emissiveSample;
    vec3 color = ambient + direct + emissive;
    color = color/(color+vec3(1.0));
    color = pow(max(color,vec3(0.0)),vec3(1.0/2.2));
    outColor = vec4(color,material.baseColor.a);
}
