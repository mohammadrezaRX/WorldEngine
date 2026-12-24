#version 450

layout(location = 0) in vec3 worldPosition;
layout(location = 1) in vec3 worldNormal;
layout(location = 2) in vec2 uv;
layout(location = 3) in vec2 uv1;
layout(location = 4) in vec4 worldTangent;
layout(location = 5) in vec4 vertexColor;

layout(set = 2, binding = 0) uniform sampler2D baseColorMap;
layout(set = 2, binding = 1) uniform sampler2D normalMap;
layout(set = 2, binding = 2) uniform sampler2D roughnessMap;
layout(set = 2, binding = 3) uniform sampler2D ambientOcclusionMap;
layout(set = 2, binding = 4) uniform sampler2D metallicRoughnessMap;
layout(set = 2, binding = 5) uniform sampler2D emissiveMap;
layout(set = 2, binding = 6) uniform sampler2D clearcoatMap;
layout(set = 2, binding = 7) uniform sampler2D clearcoatRoughnessMap;
layout(set = 2, binding = 8) uniform sampler2D clearcoatNormalMap;

struct LocalLight {
    vec4 positionRange;
    vec4 colorIntensity;
    vec4 directionType; // xyz direction, w: 1 for spot, 0 for point
    vec4 coneCosines;   // x: inner cosine, y: outer cosine
};

layout(set = 3, binding = 0, std140) uniform PbrTextureUniforms {
    vec4 baseColor;
    vec4 cameraPosition;
    vec4 lightDirection;
    vec4 materialParameters;
    vec4 textureScale;
    vec4 emissiveColor;
    vec4 clearcoatParameters;
    vec4 textureUv[18];
    vec4 lightCounts;
    LocalLight localLights[8];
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

vec2 textureCoordinates(int slot) {
    vec4 offsetScale = material.textureUv[slot * 2];
    vec4 rotationSet = material.textureUv[slot * 2 + 1];
    vec2 sourceUv = rotationSet.z > 0.5 ? uv1 : uv;
    vec2 scaledUv = sourceUv * offsetScale.zw * material.textureScale.xy;
    return vec2(
        rotationSet.x * scaledUv.x - rotationSet.y * scaledUv.y,
        rotationSet.y * scaledUv.x + rotationSet.x * scaledUv.y
    ) + offsetScale.xy;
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
    bool hasClearcoat = (flags & 64) != 0;
    bool hasClearcoatRoughness = (flags & 128) != 0;
    bool hasClearcoatNormal = (flags & 256) != 0;

    vec2 baseColorUv = textureCoordinates(0);
    vec3 sampledColor = hasBaseColor
        ? texture(baseColorMap, baseColorUv).rgb : vec3(1.0);
    vec3 albedo = material.baseColor.rgb *
        (hasBaseColor ? pow(max(sampledColor, vec3(0.001)), vec3(2.2)) : vec3(1.0)) *
        max(vertexColor.rgb, vec3(0.0));

    float roughnessSample = 1.0;
    float metallicSample = 1.0;
    if (hasMetallicRoughness) {
        vec4 metallicRoughness = texture(
            metallicRoughnessMap, textureCoordinates(4));
        roughnessSample = metallicRoughness.g;
        metallicSample = metallicRoughness.b;
    } else if (hasRoughness) {
        roughnessSample = texture(roughnessMap, textureCoordinates(2)).r;
    }
    float roughness = clamp(material.materialParameters.x * roughnessSample, 0.045, 1.0);
    float metallic = clamp(material.materialParameters.y * metallicSample, 0.0, 1.0);
    float aoSample = hasAmbientOcclusion
        ? clamp(texture(ambientOcclusionMap, textureCoordinates(3)).r, 0.0, 1.0) : 1.0;
    float ao = mix(1.0, aoSample, clamp(material.textureScale.w, 0.0, 1.0));

    vec3 geometricNormal = normalize(worldNormal);
    vec3 N = geometricNormal;
    if (hasNormal) {
        vec2 normalUv = textureCoordinates(1);
        vec3 tangentNormal = texture(normalMap, normalUv).xyz * 2.0 - 1.0;
        tangentNormal.xy *= clamp(material.textureScale.z, 0.0, 2.0);
        tangentNormal = normalize(tangentNormal);
        if (abs(worldTangent.w) > 0.5 && material.textureUv[3].w > 0.5) {
            vec3 T = normalize(worldTangent.xyz -
                geometricNormal * dot(geometricNormal, worldTangent.xyz));
            vec3 B = normalize(cross(geometricNormal, T)) * sign(worldTangent.w);
            N = normalize(mat3(T, B, geometricNormal) * tangentNormal);
        } else {
            N = normalize(cotangentFrame(
                geometricNormal, worldPosition, normalUv) * tangentNormal);
        }
    }

    float clearcoat = clamp(material.clearcoatParameters.x *
        (hasClearcoat ? texture(clearcoatMap, textureCoordinates(6)).r : 1.0), 0.0, 1.0);
    // KHR_materials_clearcoat specifies the G channel for clearcoat roughness.
    float clearcoatRoughnessSample = hasClearcoatRoughness
        ? texture(clearcoatRoughnessMap, textureCoordinates(7)).g : 1.0;
    float clearcoatRoughness = clamp(
        material.clearcoatParameters.y * clearcoatRoughnessSample, 0.045, 1.0);
    vec3 Nc = geometricNormal;
    if (hasClearcoatNormal) {
        vec2 clearcoatNormalUv = textureCoordinates(8);
        vec3 coatNormal = texture(clearcoatNormalMap, clearcoatNormalUv).xyz * 2.0 - 1.0;
        coatNormal.xy *= clamp(material.clearcoatParameters.z, 0.0, 2.0);
        if (abs(worldTangent.w) > 0.5 && material.textureUv[17].w > 0.5) {
            vec3 T = normalize(worldTangent.xyz -
                geometricNormal * dot(geometricNormal, worldTangent.xyz));
            vec3 B = normalize(cross(geometricNormal, T)) * sign(worldTangent.w);
            Nc = normalize(mat3(T, B, geometricNormal) * normalize(coatNormal));
        } else {
            Nc = normalize(cotangentFrame(
                geometricNormal, worldPosition, clearcoatNormalUv) * normalize(coatNormal));
        }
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
    vec3 directBase = (kD * albedo / PI + specular) * radiance * NdotL;
    int localLightCount = clamp(int(material.lightCounts.x + 0.5), 0, 8);
    for (int lightIndex = 0; lightIndex < localLightCount; ++lightIndex) {
        LocalLight light = material.localLights[lightIndex];
        vec3 toLight = light.positionRange.xyz - worldPosition;
        float distanceSquared = max(dot(toLight, toLight), 1.0e-4);
        float distanceToLight = sqrt(distanceSquared);
        if (distanceToLight >= light.positionRange.w) continue;
        vec3 localL = toLight / distanceToLight;
        float rangeFade = clamp(1.0 - distanceToLight /
            max(light.positionRange.w, 1.0e-3), 0.0, 1.0);
        float attenuation = rangeFade * rangeFade / max(distanceSquared, 0.01);
        if (light.directionType.w > 0.5) {
            float coneCosine = dot(-localL, normalize(light.directionType.xyz));
            attenuation *= smoothstep(light.coneCosines.y,
                light.coneCosines.x, coneCosine);
        }
        float localNdotL = max(dot(N, localL), 0.0);
        float localNdotV = max(dot(N, V), 0.0);
        if (localNdotL <= 0.0 || localNdotV <= 0.0) continue;
        vec3 localH = normalize(V + localL);
        vec3 localF = fresnelSchlick(max(dot(localH, V), 0.0), F0);
        float localD = distributionGGX(N, localH, roughness);
        float localG = geometrySchlickGGX(localNdotV, roughness) *
            geometrySchlickGGX(localNdotL, roughness);
        vec3 localSpecular = (localD * localG * localF) /
            max(4.0 * localNdotV * localNdotL, 0.001);
        vec3 localKD = (vec3(1.0) - localF) * (1.0 - metallic);
        vec3 localRadiance = max(light.colorIntensity.rgb, vec3(0.0)) *
            max(light.colorIntensity.w, 0.0) * attenuation;
        directBase += (localKD * albedo / PI + localSpecular) *
            localRadiance * localNdotL;
    }
    vec3 viewFresnel = fresnelSchlick(NdotV, F0);
    // Approximate a restrained sky reflection until image-based lighting is available.
    vec3 ambientSpecular = viewFresnel * (0.025 + 0.13 * (1.0 - roughness));
    vec3 ambient = (kD * albedo * material.materialParameters.z + ambientSpecular) * ao;

    vec3 clearcoatSpecular = vec3(0.0);
    if (clearcoat > 0.001) {
        vec3 Vc = normalize(material.cameraPosition.xyz - worldPosition);
        vec3 Lc = normalize(-material.lightDirection.xyz);
        vec3 Hc = normalize(Vc + Lc);
        float NcDotL = max(dot(Nc, Lc), 0.0);
        float NcDotV = max(dot(Nc, Vc), 0.0);
        float Dc = distributionGGX(Nc, Hc, clearcoatRoughness);
        float Gc = geometrySchlickGGX(NcDotV, clearcoatRoughness) *
            geometrySchlickGGX(NcDotL, clearcoatRoughness);
        float Fc = 0.04 + 0.96 * pow(
            clamp(1.0 - max(dot(Nc, Hc), 0.0), 0.0, 1.0), 5.0);
        clearcoatSpecular = vec3(Dc * Gc * Fc * clearcoat /
            max(4.0 * NcDotV * NcDotL, 0.001)) * radiance * NcDotL;
    }

    vec3 emissiveSample = hasEmissive
        ? pow(max(texture(emissiveMap, textureCoordinates(5)).rgb, vec3(0.0)), vec3(2.2))
        : vec3(1.0);
    vec3 emissive = material.emissiveColor.rgb * emissiveSample;
    vec3 color = ambient + directBase * (1.0 - clearcoat * 0.04) +
        clearcoatSpecular + emissive;
    color = color/(color+vec3(1.0));
    color = pow(max(color,vec3(0.0)),vec3(1.0/2.2));
    outColor = vec4(color, material.baseColor.a * clamp(vertexColor.a, 0.0, 1.0));
}
