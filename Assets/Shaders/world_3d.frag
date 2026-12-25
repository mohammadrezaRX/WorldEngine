#version 450

layout(location = 0) in vec3 worldPosition;
layout(location = 1) in vec3 worldNormal;
layout(location = 2) in vec2 uv;
layout(location = 3) in vec3 worldTangent;
layout(location = 4) in float tangentSign;

layout(set = 2, binding = 0) uniform sampler2D baseColorMap;
layout(set = 2, binding = 1) uniform sampler2D normalMap;
layout(set = 2, binding = 2) uniform sampler2D metallicRoughnessMap;
layout(set = 2, binding = 3) uniform sampler2D occlusionMap;
layout(set = 2, binding = 4) uniform sampler2D emissiveMap;
layout(set = 2, binding = 5) uniform sampler2D roughnessMap;
layout(set = 2, binding = 6) uniform sampler2D heightMap;

struct LocalLight {
    vec4 positionRange;
    vec4 colorIntensity;
    vec4 directionType; // xyz direction, w: 1 for spot, 0 for point
    vec4 coneCosines;   // x: inner cosine, y: outer cosine
};

layout(set = 3, binding = 0, std140) uniform FragmentUniforms {
    vec4 baseColor;
    vec4 cameraPosition;
    vec4 lightDirection;
    vec4 materialParameters; // roughness, metallic, AO strength, alpha cutoff
    vec4 emissive;            // RGB factor, emissive strength
    vec4 materialOptions;     // unlit, normal scale, alpha mode, double-sided
    vec4 opticalProperties;  // transmission, IOR
    vec4 textureOptions;      // x: roughness map active, y: height map active
    vec4 heightParameters;    // x: parallax depth scale
    vec4 baseColorUvScaleOffset;
    vec4 baseColorUvRotation; // x: sin(rotation), y: cos(rotation)
    vec4 normalUvScaleOffset;
    vec4 normalUvRotation;
    vec4 metallicRoughnessUvScaleOffset;
    vec4 metallicRoughnessUvRotation;
    vec4 occlusionUvScaleOffset;
    vec4 occlusionUvRotation;
    vec4 emissiveUvScaleOffset;
    vec4 emissiveUvRotation;
    vec4 roughnessUvScaleOffset;
    vec4 roughnessUvRotation;
    vec4 heightUvScaleOffset;
    vec4 heightUvRotation;
    vec4 lightCounts;         // x: active local light count
    LocalLight localLights[8];
} material;

layout(location = 0) out vec4 outColor;

const float PI = 3.14159265359;

// Lighting and tone mapping are linear; encode once for the SDR swapchain.
vec3 linearToSrgb(vec3 linearColor) {
    vec3 color = max(linearColor, vec3(0.0));
    vec3 lowRange = color * 12.92;
    vec3 highRange = 1.055 * pow(color, vec3(1.0 / 2.4)) - 0.055;
    return mix(highRange, lowRange, lessThanEqual(color, vec3(0.0031308)));
}

float distributionGGX(vec3 N, vec3 H, float roughness) {
    float a = roughness * roughness;
    float a2 = a * a;
    float NdotH = max(dot(N, H), 0.0);
    float NdotH2 = NdotH * NdotH;
    float denominator = NdotH2 * (a2 - 1.0) + 1.0;
    return a2 / max(PI * denominator * denominator, 0.0001);
}

float geometrySchlickGGX(float NdotV, float roughness) {
    float r = roughness + 1.0;
    float k = (r * r) / 8.0;
    return NdotV / max(NdotV * (1.0 - k) + k, 0.0001);
}

float geometrySmith(vec3 N, vec3 V, vec3 L, float roughness) {
    return geometrySchlickGGX(max(dot(N, V), 0.0), roughness) *
           geometrySchlickGGX(max(dot(N, L), 0.0), roughness);
}

vec3 fresnelSchlick(float cosTheta, vec3 F0) {
    return F0 + (1.0 - F0) * pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

vec3 evaluateDirectLight(
    vec3 N, vec3 V, vec3 albedo, float roughness, float metallic,
    vec3 L, vec3 radiance) {
    vec3 H = normalize(V + L);
    float NdotL = max(dot(N, L), 0.0);
    float NdotV = max(dot(N, V), 0.0);
    if (NdotL <= 0.0 || NdotV <= 0.0) return vec3(0.0);

    vec3 F0 = mix(vec3(0.04), albedo, metallic);
    vec3 F = fresnelSchlick(max(dot(H, V), 0.0), F0);
    float D = distributionGGX(N, H, roughness);
    float G = geometrySmith(N, V, L, roughness);
    vec3 specular = (D * G * F) / max(4.0 * NdotV * NdotL, 0.001);
    vec3 kD = (vec3(1.0) - F) * (1.0 - metallic);
    return (kD * albedo / PI + specular) * radiance * NdotL;
}

vec2 applyTextureTransform(vec2 sourceUv, vec4 scaleOffset, vec4 rotation) {
    vec2 scaled = sourceUv * scaleOffset.xy;
    float sine = rotation.x;
    float cosine = rotation.y;
    return vec2(
        cosine * scaled.x - sine * scaled.y,
        sine * scaled.x + cosine * scaled.y
    ) + scaleOffset.zw;
}

vec2 parallaxOcclusionUv(vec2 texCoord, vec3 tangentViewDirection, float heightScale) {
    float viewZ = max(abs(tangentViewDirection.z), 0.05);
    int layerCount = int(mix(16.0, 64.0,
        1.0 - clamp(abs(tangentViewDirection.z), 0.0, 1.0)));
    float layerDepth = 1.0 / float(layerCount);
    vec2 deltaUv = tangentViewDirection.xy / viewZ * heightScale / float(layerCount);

    vec2 currentUv = texCoord;
    float currentLayerDepth = 0.0;
    float sampledDepth = 1.0 - texture(heightMap, currentUv).r;
    for (int stepIndex = 0; stepIndex < 64; ++stepIndex) {
        if (stepIndex >= layerCount || currentLayerDepth >= sampledDepth) break;
        currentUv -= deltaUv;
        currentLayerDepth += layerDepth;
        sampledDepth = 1.0 - texture(heightMap, currentUv).r;
    }

    vec2 previousUv = currentUv + deltaUv;
    float afterDepth = sampledDepth - currentLayerDepth;
    float beforeDepth =
        (1.0 - texture(heightMap, previousUv).r) -
        (currentLayerDepth - layerDepth);
    float denominator = afterDepth - beforeDepth;
    float interpolation = abs(denominator) > 1.0e-5
        ? clamp(afterDepth / denominator, 0.0, 1.0) : 0.0;
    return mix(currentUv, previousUv, interpolation);
}

void main() {
    vec3 N = normalize(worldNormal);
    if (material.materialOptions.w > 0.5 && !gl_FrontFacing) N = -N;

    vec3 T = worldTangent - N * dot(N, worldTangent);
    if (dot(T, T) < 1.0e-8) {
        vec3 helperAxis = abs(N.y) < 0.999 ? vec3(0.0, 1.0, 0.0)
                                           : vec3(1.0, 0.0, 0.0);
        T = cross(helperAxis, N);
    }
    T = normalize(T);
    vec3 B = normalize(cross(N, T)) * sign(tangentSign);
    mat3 tangentBasis = mat3(T, B, N);
    vec3 V = normalize(material.cameraPosition.xyz - worldPosition);

    vec2 sourceUv = uv;
    if (material.textureOptions.y > 0.5 && material.heightParameters.x > 0.0) {
        vec2 heightUv = applyTextureTransform(
            uv, material.heightUvScaleOffset, material.heightUvRotation);
        vec3 tangentViewDirection = transpose(tangentBasis) * V;
        vec2 displacedHeightUv = parallaxOcclusionUv(
            heightUv, tangentViewDirection, material.heightParameters.x);
        vec2 transformedOffset = displacedHeightUv - heightUv;
        float sine = material.heightUvRotation.x;
        float cosine = material.heightUvRotation.y;
        vec2 unrotatedOffset = vec2(
            cosine * transformedOffset.x + sine * transformedOffset.y,
            -sine * transformedOffset.x + cosine * transformedOffset.y);
        vec2 uvScale = material.heightUvScaleOffset.xy;
        uvScale = vec2(
            abs(uvScale.x) > 1.0e-6 ? uvScale.x : 1.0,
            abs(uvScale.y) > 1.0e-6 ? uvScale.y : 1.0);
        sourceUv += unrotatedOffset / uvScale;
    }

    vec2 baseColorUv = applyTextureTransform(
        sourceUv, material.baseColorUvScaleOffset, material.baseColorUvRotation);
    vec2 normalUv = applyTextureTransform(
        sourceUv, material.normalUvScaleOffset, material.normalUvRotation);
    vec2 metallicRoughnessUv = applyTextureTransform(
        sourceUv, material.metallicRoughnessUvScaleOffset, material.metallicRoughnessUvRotation);
    vec2 occlusionUv = applyTextureTransform(
        sourceUv, material.occlusionUvScaleOffset, material.occlusionUvRotation);
    vec2 emissiveUv = applyTextureTransform(
        sourceUv, material.emissiveUvScaleOffset, material.emissiveUvRotation);
    vec2 roughnessUv = applyTextureTransform(
        sourceUv, material.roughnessUvScaleOffset, material.roughnessUvRotation);
    vec4 baseSample = texture(baseColorMap, baseColorUv) * material.baseColor;
    if (material.materialOptions.z > 0.5 &&
        material.materialOptions.z < 1.5 &&
        baseSample.a < material.materialParameters.w) discard;

    vec3 albedo = max(baseSample.rgb, vec3(0.0));
    vec4 mr = texture(metallicRoughnessMap, metallicRoughnessUv);
    float roughnessSample = material.textureOptions.x > 0.5
        ? texture(roughnessMap, roughnessUv).r : mr.g;
    float roughness = clamp(material.materialParameters.x * roughnessSample, 0.045, 1.0);
    float metallic = clamp(material.materialParameters.y * mr.b, 0.0, 1.0);
    float ao = mix(1.0, texture(occlusionMap, occlusionUv).r,
                   clamp(material.materialParameters.z, 0.0, 1.0));

    vec3 tangentNormal = texture(normalMap, normalUv).xyz * 2.0 - 1.0;
    tangentNormal.xy *= material.materialOptions.y;
    N = normalize(tangentBasis * tangentNormal);

    vec3 emission = texture(emissiveMap, emissiveUv).rgb *
                    material.emissive.rgb * material.emissive.a;
    vec3 color;
    if (material.materialOptions.x > 0.5) {
        color = albedo + emission;
    } else {
        vec3 sunDirection = normalize(-material.lightDirection.xyz);
        vec3 direct = evaluateDirectLight(
            N, V, albedo, roughness, metallic, sunDirection,
            vec3(3.2, 3.0, 2.75));

        int localLightCount = clamp(int(material.lightCounts.x + 0.5), 0, 8);
        for (int lightIndex = 0; lightIndex < localLightCount; ++lightIndex) {
            LocalLight light = material.localLights[lightIndex];
            vec3 toLight = light.positionRange.xyz - worldPosition;
            float distanceSquared = max(dot(toLight, toLight), 1.0e-4);
            float distanceToLight = sqrt(distanceSquared);
            if (distanceToLight >= light.positionRange.w) continue;

            vec3 L = toLight / distanceToLight;
            float rangeFade = clamp(
                1.0 - distanceToLight / max(light.positionRange.w, 1.0e-3),
                0.0, 1.0);
            float attenuation = rangeFade * rangeFade / max(distanceSquared, 0.01);

            if (light.directionType.w > 0.5) {
                vec3 lightToSurface = -L;
                float coneCosine = dot(
                    lightToSurface, normalize(light.directionType.xyz));
                float cone = smoothstep(
                    light.coneCosines.y, light.coneCosines.x, coneCosine);
                attenuation *= cone;
            }

            vec3 localRadiance = max(light.colorIntensity.rgb, vec3(0.0)) *
                                 max(light.colorIntensity.w, 0.0) * attenuation;
            direct += evaluateDirectLight(
                N, V, albedo, roughness, metallic, L, localRadiance);
        }

        // A low-cost hemispherical ambient term keeps unlit-facing areas readable.
        float hemisphere = clamp(N.y * 0.5 + 0.5, 0.0, 1.0);
        vec3 ambientSky = mix(vec3(0.075, 0.085, 0.11),
                              vec3(0.24, 0.27, 0.32), hemisphere);
        vec3 ambient = albedo * ambientSky * ao;
        color = ambient + direct + emission;
    }

    color = color / (color + vec3(1.0));
    color = linearToSrgb(color);
    float outputAlpha = material.materialOptions.z > 1.5 ? baseSample.a : 1.0;
    float transmission = clamp(material.opticalProperties.x, 0.0, 1.0);
    if (material.materialOptions.z > 1.5 && transmission > 0.0) {
        float ior = clamp(material.opticalProperties.y, 1.0, 3.0);
        float ratio = (ior - 1.0) / (ior + 1.0);
        float f0 = ratio * ratio;
        float viewCosine = max(dot(normalize(N), V), 0.0);
        float fresnel = f0 + (1.0 - f0) * pow(1.0 - viewCosine, 5.0);
        float transmittedAlpha = max(baseSample.a * (1.0 - transmission), fresnel);
        outputAlpha = mix(baseSample.a, transmittedAlpha, transmission);
    }
    outColor = vec4(color, outputAlpha);
}
