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

float hash31(vec3 p) {
    p = fract(p * 0.1031);
    p += dot(p, p.yzx + 33.33);
    return fract((p.x + p.y) * p.z);
}

float valueNoise3D(vec3 p) {
    vec3 cell = floor(p);
    vec3 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);

    float c000 = hash31(cell + vec3(0, 0, 0));
    float c100 = hash31(cell + vec3(1, 0, 0));
    float c010 = hash31(cell + vec3(0, 1, 0));
    float c110 = hash31(cell + vec3(1, 1, 0));
    float c001 = hash31(cell + vec3(0, 0, 1));
    float c101 = hash31(cell + vec3(1, 0, 1));
    float c011 = hash31(cell + vec3(0, 1, 1));
    float c111 = hash31(cell + vec3(1, 1, 1));

    float z0 = mix(mix(c000, c100, f.x), mix(c010, c110, f.x), f.y);
    float z1 = mix(mix(c001, c101, f.x), mix(c011, c111, f.x), f.y);
    return mix(z0, z1, f.z);
}

float fbm3D(vec3 p) {
    float result = 0.0;
    float amplitude = 0.52;
    mat3 rotation = mat3(
         0.00,  0.80,  0.60,
        -0.80,  0.36, -0.48,
        -0.60, -0.48,  0.64);
    for (int octave = 0; octave < 5; ++octave) {
        result += valueNoise3D(p) * amplitude;
        p = rotation * p * 1.72 + vec3(13.1, 7.7, 19.3);
        amplitude *= 0.5;
    }
    return result;
}

vec3 atmosphereColor(vec3 rayDirection, vec3 sunDirection) {
    float elevation = clamp(rayDirection.y, -0.12, 1.0);
    float mu = clamp(dot(rayDirection, sunDirection), -1.0, 1.0);

    vec3 horizonColor = vec3(0.48, 0.68, 0.88);
    vec3 zenithColor = vec3(0.045, 0.19, 0.52);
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
    // Direction-space 3D noise has no 2D projection singularity or UV seam.
    // This keeps cloud masses continuous while the camera rotates.
    float altitudeFade = smoothstep(0.015, 0.20, rayDirection.y) *
                         (1.0 - smoothstep(0.74, 0.94, rayDirection.y));
    if (altitudeFade <= 0.001) return 0.0;

    vec3 drift = vec3(timeSeconds * 0.018, 0.0, timeSeconds * 0.006);
    vec3 cloudSpace = rayDirection * 5.2 + drift;
    float broad = fbm3D(cloudSpace);
    float detail = fbm3D(cloudSpace * 1.95 + vec3(8.3, 2.7, 5.1));
    float billows = broad * 0.78 + detail * 0.22;

    // Soft thresholds preserve connected cloud bodies instead of torn fragments.
    float density = smoothstep(0.47, 0.62, billows);
    float wisps = fbm3D(cloudSpace * vec3(1.1, 2.8, 1.1) + vec3(4.0, 11.0, 2.0));
    float cirrus = smoothstep(0.62, 0.78, wisps) *
                   smoothstep(0.20, 0.36, rayDirection.y) *
                   (1.0 - smoothstep(0.58, 0.78, rayDirection.y));

    return clamp(max(density * altitudeFade, cirrus * 0.18), 0.0, 0.86);
}

float outputDither(vec2 pixelPosition) {
    // Dither only the final SDR encoding to hide concentric sky-gradient bands.
    return fract(52.9829189 * fract(dot(pixelPosition,
        vec2(0.06711056, 0.00583715))));
}

vec3 applyOutputDither(vec3 encodedColor) {
    // Dither only the final SDR encoding, preserving cloud and atmosphere calculations.
    float noise = fract(52.9829189 * fract(dot(gl_FragCoord.xy,
        vec2(0.06711056, 0.00583715))));
    return clamp(encodedColor + vec3((noise - 0.5) / 255.0),
                  vec3(0.0), vec3(1.0));
}

void main() {
    // SDL_GPU/Vulkan positive-height viewport maps NDC +Y to the top of the framebuffer.
    // screenUv is interpolated from clip-space, so recover NDC Y without flipping it.
    vec2 ndc = vec2(screenUv.x * 2.0 - 1.0, screenUv.y * 2.0 - 1.0);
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

    // Keep the solar disc large and bright enough to read clearly at game resolution.
    // The disc is composited after clouds so cloud shading cannot turn it into a dark spot.
    float sunDisc = smoothstep(0.996, 0.9995, sunCosine);
    float innerGlow = pow(sunCosine, 420.0) * 1.15;
    float outerGlow = pow(sunCosine, 55.0) * 0.42;
    float wideGlow = pow(sunCosine, 10.0) * 0.16;

    float clouds = cloudDensity(rayDirection, sky.cameraParameters.z);
    float cloudSun = clamp(dot(rayDirection, sunDirection) * 0.5 + 0.5, 0.0, 1.0);
    vec3 cloudShadow = vec3(0.43, 0.49, 0.59);
    vec3 cloudLight = mix(vec3(0.78, 0.84, 0.92),
                          vec3(1.0, 0.98, 0.91), cloudSun);
    vec3 cloudColor = mix(cloudShadow, cloudLight, 0.58 + cloudSun * 0.34);

    // Keep the solar disc readable through the cloud layer.
    float sunClearance = smoothstep(0.996, 0.9995, sunCosine);
    clouds *= 1.0 - sunClearance * 0.88;
    color = mix(color, cloudColor, clouds);

    // Composite the solar disc and halo last so clouds cannot obscure the sun.
    color += vec3(1.0, 0.78, 0.48) *
             (innerGlow + outerGlow + wideGlow);
    color = mix(color, vec3(3.5, 3.0, 2.2), sunDisc);

    color *= max(sky.cameraParameters.w, 0.01);
    color = color / (color + vec3(1.0));
    color = applyOutputDither(pow(max(color, vec3(0.0)), vec3(1.0 / 2.2)));
    color = clamp(color + vec3((outputDither(gl_FragCoord.xy) - 0.5) / 255.0),
                   vec3(0.0), vec3(1.0));
    outColor = vec4(color, 1.0);
}
