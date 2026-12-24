#version 450

layout(location = 0) in vec3 worldPosition;
layout(location = 1) in vec3 worldNormal;
layout(location = 2) in vec2 uv;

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
    vec4 materialParameters;
    vec4 emissiveColor;
    vec4 lightCounts;
    LocalLight localLights[8];
} material;

layout(location = 0) out vec4 outColor;

const float PI = 3.14159265359;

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

void main() {
    vec3 albedo = max(material.baseColor.rgb, vec3(0.0));
    float roughness = clamp(material.materialParameters.x, 0.045, 1.0);
    float metallic = clamp(material.materialParameters.y, 0.0, 1.0);

    vec3 N = normalize(worldNormal);
    vec3 V = normalize(material.cameraPosition.xyz - worldPosition);
    vec3 L = normalize(-material.lightDirection.xyz);
    vec3 H = normalize(V + L);

    float NdotL = max(dot(N, L), 0.0);
    float NdotV = max(dot(N, V), 0.0);

    vec3 F0 = mix(vec3(0.04), albedo, metallic);
    vec3 F = fresnelSchlick(max(dot(H, V), 0.0), F0);
    float D = distributionGGX(N, H, roughness);
    float G = geometrySmith(N, V, L, roughness);

    vec3 numerator = D * G * F;
    float denominator = max(4.0 * NdotV * NdotL, 0.001);
    vec3 specular = numerator / denominator;
    vec3 kS = F;
    vec3 kD = (vec3(1.0) - kS) * (1.0 - metallic);

    vec3 radiance = vec3(3.2, 3.0, 2.75);
    vec3 direct = (kD * albedo / PI + specular) * radiance * NdotL;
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
        vec3 localH = normalize(V + localL);
        float localNdotL = max(dot(N, localL), 0.0);
        float localNdotV = max(dot(N, V), 0.0);
        if (localNdotL <= 0.0 || localNdotV <= 0.0) continue;
        vec3 localF = fresnelSchlick(max(dot(localH, V), 0.0), F0);
        float localD = distributionGGX(N, localH, roughness);
        float localG = geometrySmith(N, V, localL, roughness);
        vec3 localSpecular = (localD * localG * localF) /
            max(4.0 * localNdotV * localNdotL, 0.001);
        vec3 localKD = (vec3(1.0) - localF) * (1.0 - metallic);
        vec3 localRadiance = max(light.colorIntensity.rgb, vec3(0.0)) *
            max(light.colorIntensity.w, 0.0) * attenuation;
        direct += (localKD * albedo / PI + localSpecular) *
            localRadiance * localNdotL;
    }
    vec3 ambient = albedo * material.materialParameters.z;

    vec3 color = ambient + direct + material.emissiveColor.rgb;
    color = color / (color + vec3(1.0));
    color = pow(max(color, vec3(0.0)), vec3(1.0 / 2.2));
    outColor = vec4(color, material.baseColor.a);
}
