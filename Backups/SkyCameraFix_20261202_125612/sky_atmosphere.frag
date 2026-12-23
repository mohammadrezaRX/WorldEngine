#version 450

layout(location = 0) in vec2 screenUv;
layout(location = 0) out vec4 outColor;

layout(set = 3, binding = 0, std140) uniform SkyUniforms {
    vec4 cameraPosition;
    vec4 cameraForward;
    vec4 cameraRight;
    vec4 cameraUp;
    vec4 sunDirection;
    // x = vertical FOV in radians, y = aspect ratio, z = elapsed seconds, w = exposure
    vec4 cameraParameters;
} sky;

const float PI = 3.14159265359;

float hash21(vec2 p) {
    p = fract(p * vec2(123.34, 456.21));
    p += dot(p, p + 45.32);
    return fract(p.x * p.y);
}

float valueNoise(vec2 p) {
    vec2 cell = floor(p);
    vec2 local = fract(p);
    local = local * local * (3.0 - 2.0 * local);

    float a = hash21(cell);
    float b = hash21(cell + vec2(1.0, 0.0));
    float c = hash21(cell + vec2(0.0, 1.0));
    float d = hash21(cell + vec2(1.0, 1.0));
    return mix(mix(a, b, local.x), mix(c, d, local.x), local.y);
}

float fbm(vec2 p) {
    float result = 0.0;
    float amplitude = 0.52;
    mat2 octaveRotation = mat2(1.62, -1.18, 1.18, 1.62);
    for (int octave = 0; octave < 5; ++octave) {
        result += valueNoise(p) * amplitude;
        p = octaveRotation * p + vec2(17.1, 9.2);
        amplitude *= 0.5;
    }
    return result;
}

vec3 atmosphereColor(vec3 rayDirection, vec3 sunDirection) {
    float elevation = clamp(rayDirection.y, -0.12, 1.0);
    float mu = clamp(dot(rayDirection, sunDirection), -1.0, 1.0);

    vec3 horizonColor = vec3(0.72, 0.82, 0.94);
    vec3 zenithColor = vec3(0.12, 0.34, 0.67);
    float zenithBlend = pow(clamp(elevation, 0.0, 1.0), 0.58);
    vec3 color = mix(horizonColor, zenithColor, zenithBlend);

    // Approximate Rayleigh and Mie phase functions for a game-scale atmosphere.
    float rayleighPhase = 0.75 * (1.0 + mu * mu);
    const float mieG = 0.76;
    float mieDenominator = max(
        1.0 + mieG * mieG - 2.0 * mieG * mu, 0.015);
    float miePhase = (1.0 - mieG * mieG) *
        (1.0 + mu * mu) /
        (2.0 * (2.0 + mieG * mieG) * pow(mieDenominator, 1.5));

    vec3 sunScattering = vec3(1.0, 0.78, 0.55) *
        (0.040 * rayleighPhase + 0.010 * miePhase);
    float horizonHaze = exp(-max(elevation, -0.08) * 5.0);
    color += sunScattering * horizonHaze;

    float warmHorizon = exp(-pow(max(elevation, 0.0) * 7.0, 2.0));
    color = mix(color, color * vec3(1.08, 0.96, 0.84), warmHorizon * 0.30);
    return color;
}

float cloudDensity(vec3 rayDirection, float timeSeconds) {
    float altitudeFade = smoothstep(0.025, 0.17, rayDirection.y) *
                         (1.0 - smoothstep(0.72, 0.94, rayDirection.y));
    if (altitudeFade <= 0.001) return 0.0;

    vec2 projected = rayDirection.xz / max(rayDirection.y + 0.17, 0.12);
    vec2 drift = vec2(timeSeconds * 0.010, timeSeconds * 0.0035);

    vec2 cloudUv = projected * 0.62 + drift;
    float broad = fbm(cloudUv);
    float detail = fbm(cloudUv * 2.35 + vec2(7.7, 3.1));
    float billows = broad * 0.76 + detail * 0.24;

    // Break up the cloud edges instead of drawing a flat procedural layer.
    float density = smoothstep(0.49, 0.68, billows);
    float wisps = fbm(projected * vec2(1.15, 3.2) + drift * 1.7);
    float cirrus = smoothstep(0.66, 0.79, wisps) *
                   smoothstep(0.18, 0.38, rayDirection.y) *
                   (1.0 - smoothstep(0.55, 0.77, rayDirection.y));

    return clamp(max(density * altitudeFade, cirrus * 0.27), 0.0, 0.92);
}

void main() {
    vec2 ndc = vec2(screenUv.x * 2.0 - 1.0, 1.0 - screenUv.y * 2.0);
    float tangent = tan(sky.cameraParameters.x * 0.5);
    float aspect = sky.cameraParameters.y;

    vec3 rayDirection = normalize(
        sky.cameraForward.xyz +
        sky.cameraRight.xyz * (ndc.x * aspect * tangent) +
        sky.cameraUp.xyz * (ndc.y * tangent)
    );
    vec3 sunDirection = normalize(sky.sunDirection.xyz);

    vec3 color = atmosphereColor(rayDirection, sunDirection);
    float sunCosine = clamp(dot(rayDirection, sunDirection), 0.0, 1.0);

    // A compact solar disc plus a broad, soft atmospheric halo.
    float sunDisc = smoothstep(cos(0.0058), cos(0.0038), sunCosine);
    float innerGlow = pow(sunCosine, 180.0) * 0.62;
    float outerGlow = pow(sunCosine, 24.0) * 0.20;
    float wideGlow = pow(sunCosine, 5.0) * 0.075;
    color += vec3(1.0, 0.78, 0.48) *
             (innerGlow + outerGlow + wideGlow);
    color = mix(color, vec3(1.0, 0.91, 0.72), sunDisc);

    float clouds = cloudDensity(rayDirection, sky.cameraParameters.z);
    float cloudSun = clamp(dot(rayDirection, sunDirection) * 0.5 + 0.5, 0.0, 1.0);
    vec3 cloudShadow = vec3(0.43, 0.49, 0.59);
    vec3 cloudLight = mix(vec3(0.78, 0.84, 0.92),
                          vec3(1.0, 0.98, 0.91), cloudSun);
    vec3 cloudColor = mix(cloudShadow, cloudLight, 0.58 + cloudSun * 0.34);

    // Keep the solar disc readable through the cloud layer.
    float sunClearance = smoothstep(0.985, 0.9997, sunCosine);
    clouds *= 1.0 - sunClearance * 0.88;
    color = mix(color, cloudColor, clouds);

    color *= max(sky.cameraParameters.w, 0.01);
    color = color / (color + vec3(1.0));
    color = pow(max(color, vec3(0.0)), vec3(1.0 / 2.2));
    outColor = vec4(color, 1.0);
}
