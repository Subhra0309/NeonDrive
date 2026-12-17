#version 410 core

#if defined(ND_SCENE_FRAG)

// =====================================
// COMPONENT: scene.frag
// =====================================
#line 2

in vec3 FragPosition;
in vec3 Normal;
in vec2 TexCoords;
in vec2 NormalTexCoords;
in vec2 MetallicRoughnessTexCoords;
in vec2 EmissiveTexCoords;

out vec4 FragColor;

// Material textures
uniform sampler2D uTexture;
uniform sampler2D uMetallicRoughnessMap;
uniform sampler2D uNormalMap;
uniform bool uHasMetallicRoughnessMap;
uniform bool uHasNormalMap;

// Phase 6.5.2.2: emissive materials
uniform sampler2D uEmissiveMap;
uniform vec3 uEmissiveRadiance = vec3(0.0);

// Environmental lighting
uniform samplerCube uIrradianceMap;
uniform samplerCube uPrefilterMap;
uniform sampler2D uBRDFLUT;
uniform bool uEnableIBL;
uniform float uIBLStrength;
uniform float uMaxReflectionLOD;

// Shadow mapping
uniform sampler2D uShadowMap;
uniform mat4 uLightSpaceMatrix;
uniform bool uShadowEnabled;
uniform bool uShadowPass;

// Ground-contact occlusion
uniform bool uContactEnabled;
uniform mat4 uContactWorldToVehicle;
uniform vec3 uContactDimensions;
uniform float uContactSteeringRadians;

// Material properties
uniform vec3 uTint;
uniform float uAlpha;
uniform int uAlphaMode;
uniform float uAlphaCutoff;
uniform float uMetallic;
uniform float uRoughness;
uniform float uNormalScale;
uniform float uSpecularFactor;
uniform vec3 uSpecularColor;
uniform bool uUnlit;
uniform vec3 uLightingVisibility = vec3(1.0);

// Camera and rendering
uniform vec3 uCameraPosition;
uniform bool uOrthographic;
uniform vec3 uViewDirection;
uniform float uAmbientStrength;
uniform float uExposure;
uniform bool uEnablePBR;
uniform int uDiagnosticMode;

const float PI = 3.14159265359;

// ==================================================
// DYNAMIC LIGHTS
// ==================================================

const int MAX_DIRECTIONAL_LIGHTS = 4;
const int MAX_POINT_LIGHTS = 16;
const int MAX_SPOT_LIGHTS = 8;

struct DirectionalLight {
    vec3 direction;
    vec3 radiance;
};

struct PointLight {
    vec3 position;
    vec3 radiance;
    float range;
};

struct SpotLight {
    vec3 position;
    vec3 direction;
    vec3 radiance;
    float range;
    float innerCos;
    float outerCos;
};

uniform DirectionalLight uDirectionalLights[MAX_DIRECTIONAL_LIGHTS];
uniform PointLight uPointLights[MAX_POINT_LIGHTS];
uniform SpotLight uSpotLights[MAX_SPOT_LIGHTS];

uniform int uDirectionalCount;
uniform int uPointCount;
uniform int uSpotCount;

// ==================================================
// COLOR CONVERSION
// ==================================================

vec3 linearToSRGB(vec3 color) {
    color = max(color, vec3(0.0));

    vec3 low = color * 12.92;
    vec3 high = 1.055 * pow(color, vec3(1.0 / 2.4)) - 0.055;

    return mix(high, low, lessThanEqual(color, vec3(0.0031308)));
}

vec3 toneMapACES(vec3 color) {
    return clamp(
        (color * (2.51 * color + 0.03)) /
        (color * (2.43 * color + 0.59) + 0.14),
        0.0, 1.0
    );
}

vec3 displayRadiance(vec3 color) {
    return linearToSRGB(
        toneMapACES(max(color, vec3(0.0)) * uExposure)
    );
}

float maxComponent(vec3 color) {
    return max(color.r, max(color.g, color.b));
}

vec3 safeNormalize(vec3 value, vec3 fallback) {
    float squaredLength = dot(value, value);

    if (squaredLength < 0.00000001)
        return fallback;

    return value * inversesqrt(squaredLength);
}

// ==================================================
// SURFACE NORMALS
// ==================================================

vec3 getGeometricNormal() {
    vec3 N = safeNormalize(Normal, vec3(0.0, 1.0, 0.0));
    return gl_FrontFacing ? N : -N;
}

vec3 getSurfaceNormal(vec3 N) {
    if (!uHasNormalMap)
        return N;

    vec3 normalSample =
        texture(uNormalMap, NormalTexCoords).rgb * 2.0 - 1.0;

    normalSample.xy *= uNormalScale;

    vec3 dpdx = dFdx(FragPosition);
    vec3 dpdy = dFdy(FragPosition);

    vec2 duvdx = dFdx(NormalTexCoords);
    vec2 duvdy = dFdy(NormalTexCoords);

    float determinant = duvdx.x * duvdy.y - duvdx.y * duvdy.x;

    if (abs(determinant) < 0.00000001)
        return N;

    vec3 tangentRaw =
        (dpdx * duvdy.y - dpdy * duvdx.y) / determinant;

    vec3 bitangentRaw =
        (dpdy * duvdx.x - dpdx * duvdy.x) / determinant;

    vec3 tangent = tangentRaw - N * dot(N, tangentRaw);
    float tangentLength = length(tangent);

    if (tangentLength < 0.000001 ||
        length(normalSample) < 0.000001)
        return N;

    vec3 T = tangent / tangentLength;

    float handedness =
        dot(cross(N, T), bitangentRaw) < 0.0 ? -1.0 : 1.0;

    vec3 B = normalize(cross(N, T)) * handedness;

    return safeNormalize(
        mat3(T, B, N) * normalize(normalSample), N
    );
}

// ==================================================
// PRESERVED GROUND-CONTACT OCCLUSION
// ==================================================

vec2 inverseTireRotation(vec2 offset, float angle) {
    float c = cos(angle);
    float s = sin(angle);

    return vec2(
        c * offset.x - s * offset.y,
        s * offset.x + c * offset.y
    );
}

float tireOcclusion(
    vec2 position,
    vec2 center,
    vec2 radius,
    float steeringAngle
) {
    vec2 offset = inverseTireRotation(
        position - center, steeringAngle
    );

    vec2 normalizedOffset = offset / max(radius, vec2(0.001));
    float distanceFromCenter = length(normalizedOffset);

    float influence =
        1.0 - smoothstep(0.12, 1.0, distanceFromCenter);

    return 0.62 * influence;
}

float getContactVisibility(vec3 geometricNormal) {
    if (!uContactEnabled)
        return 1.0;

    vec3 localPosition = (
        uContactWorldToVehicle * vec4(FragPosition, 1.0)
    ).xyz;

    float width = max(uContactDimensions.x, 0.001);
    float vehicleLength = max(uContactDimensions.z, 0.001);

    float normalWeight = smoothstep(
        0.5, 0.95, dot(geometricNormal, vec3(0.0, 1.0, 0.0))
    );

    float heightWeight =
        1.0 - smoothstep(0.05, 0.80, abs(localPosition.y));

    if (normalWeight <= 0.0 || heightWeight <= 0.0)
        return 1.0;

    vec2 position = localPosition.xz;
    vec2 halfSize = vec2(width, vehicleLength) * 0.5;

    vec2 maximumExtent = halfSize * vec2(1.35, 1.25);

    if (any(greaterThan(abs(position), maximumExtent)))
        return 1.0;

    vec2 innerExtent = halfSize * vec2(0.55, 0.68);
    vec2 falloffExtent = halfSize * vec2(0.60, 0.45);

    vec2 outside = max(abs(position) - innerExtent, vec2(0.0));

    float bodyDistance = length(
        outside / max(falloffExtent, vec2(0.001))
    );

    float bodyOcclusion =
        0.48 * (1.0 - smoothstep(0.0, 1.0, bodyDistance));

    // Measured BMW wheel-pivot ratios.
    float frontX = width * 0.38475;
    float rearX  = width * 0.38425;
    float frontZ = vehicleLength * 0.321377;
    float rearZ  = vehicleLength * -0.283007;

    vec2 frontRadius = vec2(width * 0.135, vehicleLength * 0.080);
    vec2 rearRadius  = vec2(width * 0.150, vehicleLength * 0.080);

    float frontLeft = tireOcclusion(
        position, vec2(frontX, frontZ),
        frontRadius, uContactSteeringRadians
    );

    float frontRight = tireOcclusion(
        position, vec2(-frontX, frontZ),
        frontRadius, uContactSteeringRadians
    );

    float rearLeft = tireOcclusion(
        position, vec2(rearX, rearZ),
        rearRadius, 0.0
    );

    float rearRight = tireOcclusion(
        position, vec2(-rearX, rearZ),
        rearRadius, 0.0
    );

    float visibility =
        (1.0 - bodyOcclusion) *
        (1.0 - frontLeft) *
        (1.0 - frontRight) *
        (1.0 - rearLeft) *
        (1.0 - rearRight);

    visibility = clamp(visibility, 0.15, 1.0);

    return mix(1.0, visibility, heightWeight * normalWeight);
}

// ==================================================
// RECEIVER-PLANE DEPTH CORRECTION
// ==================================================

struct ShadowReceiver {
    vec3 projected;
    vec2 depthGradient;
    bool gradientValid;
};

ShadowReceiver prepareShadowReceiver() {
    ShadowReceiver receiver;

    receiver.depthGradient = vec2(0.0);
    receiver.gradientValid = false;

    vec4 lightClip = uLightSpaceMatrix * vec4(FragPosition, 1.0);

    receiver.projected =
        lightClip.xyz / lightClip.w * 0.5 + 0.5;

    vec3 dx = dFdx(receiver.projected);
    vec3 dy = dFdy(receiver.projected);

    float determinant = dx.x * dy.y - dx.y * dy.x;
    float derivativeScale = length(dx.xy) * length(dy.xy);

    if (derivativeScale > 1e-20 &&
        abs(determinant) > 0.0001 * derivativeScale) {

        vec2 gradient;

        gradient.x =
            (dx.z * dy.y - dx.y * dy.z) / determinant;

        gradient.y =
            (dx.x * dy.z - dx.z * dy.x) / determinant;

        if (!any(isnan(gradient)) && !any(isinf(gradient))) {
            receiver.depthGradient = gradient;
            receiver.gradientValid = true;
        }
    }

    return receiver;
}

float shadowDepthUnitsPerMeter() {
    vec3 depthRow = vec3(
        uLightSpaceMatrix[0][2],
        uLightSpaceMatrix[1][2],
        uLightSpaceMatrix[2][2]
    );

    return 0.5 * length(depthRow);
}

float compareShadowTexel(
    ivec2 texel,
    ivec2 mapSize,
    float receiverDepth,
    float bias
) {
    if (any(lessThan(texel, ivec2(0))) ||
        any(greaterThanEqual(texel, mapSize)))
        return 1.0;

    float storedDepth = texelFetch(uShadowMap, texel, 0).r;

    if (storedDepth >= 1.0)
        return 1.0;

    return receiverDepth - bias > storedDepth ? 0.0 : 1.0;
}

// ==================================================
// PRESERVED WEIGHTED 3 x 3 PCF
// ==================================================

float getShadowVisibility(
    ShadowReceiver receiver,
    vec3 geometricNormal,
    vec3 L
) {
    if (!uShadowEnabled)
        return 1.0;

    vec3 projected = receiver.projected;

    if (projected.x < 0.0 || projected.x > 1.0 ||
        projected.y < 0.0 || projected.y > 1.0 ||
        projected.z <= 0.0 || projected.z >= 1.0)
        return 1.0;

    ivec2 mapSize = textureSize(uShadowMap, 0);
    vec2 texelSize = 1.0 / vec2(mapSize);
    vec2 texelPosition = projected.xy * vec2(mapSize);

    ivec2 centerTexel = clamp(
        ivec2(floor(texelPosition)),
        ivec2(0), mapSize - ivec2(1)
    );

    vec2 centerUV =
        (vec2(centerTexel) + vec2(0.5)) * texelSize;

    vec2 centerDeltaUV = centerUV - projected.xy;

    float depthScale = shadowDepthUnitsPerMeter();
    float NdotL = clamp(dot(geometricNormal, L), 0.0, 1.0);

    float correctedCenterDepth = projected.z;
    float bias = 0.0;

    bool centerCorrectionUsable = false;
    bool pcfUsable = false;

    if (receiver.gradientValid) {
        float centerFootprint = dot(
            abs(receiver.depthGradient), texelSize * 0.5
        );

        float maxCorrection = 0.06 * depthScale;

        if (centerFootprint <= maxCorrection) {
            centerCorrectionUsable = true;

            correctedCenterDepth += dot(
                receiver.depthGradient, centerDeltaUV
            );

            float baseBias =
                (0.0025 + 0.0020 * (1.0 - NdotL)) *
                depthScale;

            float residualBias = min(
                centerFootprint * 0.10, 0.003 * depthScale
            );

            bias = baseBias + residualBias;

            float kernelFootprint = dot(
                abs(receiver.depthGradient), texelSize * 1.5
            );

            pcfUsable = kernelFootprint <= maxCorrection;
        }
    }

    if (!centerCorrectionUsable) {
        float slope =
            sqrt(max(1.0 - NdotL * NdotL, 0.0)) /
            max(NdotL, 0.15);

        float worldBias = clamp(
            0.004 + 0.006 * slope, 0.004, 0.025
        );

        bias = worldBias * depthScale;
    }

    if (!pcfUsable) {
        return compareShadowTexel(
            centerTexel, mapSize, correctedCenterDepth, bias
        );
    }

    float visibilitySum = 0.0;
    float weightSum = 0.0;

    for (int y = -1; y <= 1; ++y) {
        for (int x = -1; x <= 1; ++x) {
            ivec2 sampleTexel = centerTexel + ivec2(x, y);

            vec2 sampleCenter = vec2(sampleTexel) + vec2(0.5);

            vec2 distanceInTexels =
                abs(sampleCenter - texelPosition);

            vec2 weights = max(
                vec2(1.5) - distanceInTexels, vec2(0.0)
            );

            float weight = weights.x * weights.y;

            if (weight <= 0.0)
                continue;

            vec2 sampleUV = sampleCenter * texelSize;
            vec2 sampleDeltaUV = sampleUV - projected.xy;

            float correctedDepth =
                projected.z +
                dot(receiver.depthGradient, sampleDeltaUV);

            float sampleVisibility = compareShadowTexel(
                sampleTexel, mapSize, correctedDepth, bias
            );

            visibilitySum += sampleVisibility * weight;
            weightSum += weight;
        }
    }

    if (weightSum <= 0.000001)
        return 1.0;

    return clamp(visibilitySum / weightSum, 0.0, 1.0);
}

// ==================================================
// MICROFACET BRDF
// ==================================================

float distributionGGX(vec3 N, vec3 H, float roughness) {
    float a = roughness * roughness;
    float a2 = a * a;

    float NdotH = max(dot(N, H), 0.0);
    float NdotH2 = NdotH * NdotH;

    float denominator = 1.0 - NdotH2 + a2 * NdotH2;

    return a2 / max(
        PI * denominator * denominator, 0.00000001
    );
}

float geometrySchlickGGX(float NdotX, float roughness) {
    float r = roughness + 1.0;
    float k = r * r / 8.0;

    return NdotX / max(
        NdotX * (1.0 - k) + k, 0.000001
    );
}

float geometrySmith(vec3 N, vec3 V, vec3 L, float roughness) {
    return
        geometrySchlickGGX(max(dot(N, V), 0.0), roughness) *
        geometrySchlickGGX(max(dot(N, L), 0.0), roughness);
}

vec3 fresnelSchlick(float cosTheta, vec3 F0, float F90) {
    return F0 + (vec3(F90) - F0) *
        pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

// ==================================================
// DIRECT LIGHTING
// ==================================================

vec3 evaluateLight(
    vec3 N, vec3 V, vec3 L, vec3 radiance,
    vec3 albedo, float metallic, float roughness,
    vec3 dielectricF0, float dielectricF90,
    vec3 F0, float F90
) {
    float NdotL = max(dot(N, L), 0.0);
    float NdotV = max(dot(N, V), 0.0);

    if (NdotL <= 0.0 || NdotV <= 0.0)
        return vec3(0.0);

    vec3 halfway = V + L;

    if (dot(halfway, halfway) < 0.000001)
        return vec3(0.0);

    vec3 H = normalize(halfway);
    float HdotV = clamp(dot(H, V), 0.0, 1.0);

    float D = distributionGGX(N, H, roughness);
    float G = geometrySmith(N, V, L, roughness);

    vec3 F = fresnelSchlick(HdotV, F0, F90);

    vec3 dielectricF = fresnelSchlick(
        HdotV, dielectricF0, dielectricF90
    );

    float kD =
        (1.0 - clamp(maxComponent(dielectricF), 0.0, 1.0)) *
        (1.0 - metallic);

    vec3 specular = D * G * F /
        max(4.0 * NdotV * NdotL, 0.0001);

    vec3 diffuse = kD * albedo / PI;

    return (diffuse + specular) * radiance * NdotL;
}

float distanceAttenuation(float distanceSquared, float lightRange) {
    float rangeSquared = lightRange * lightRange;
    float ratioSquared = distanceSquared / rangeSquared;

    float cutoff = max(
        1.0 - ratioSquared * ratioSquared, 0.0
    );

    return cutoff * cutoff / max(distanceSquared, 0.25);
}

vec3 evaluateDynamicLights(
    ShadowReceiver receiver,
    vec3 geometricNormal,
    vec3 N, vec3 V, vec3 albedo,
    float metallic, float roughness,
    vec3 dielectricF0, float dielectricF90,
    vec3 F0, float F90
) {
    vec3 result = vec3(0.0);

    for (int i = 0; i < uDirectionalCount; ++i) {
        DirectionalLight light = uDirectionalLights[i];
        vec3 L = -light.direction;
        float visibility = 1.0;

        if (i == 0) {
            visibility = getShadowVisibility(
                receiver, geometricNormal, L
            );
        }

        result += evaluateLight(
            N, V, L, light.radiance * visibility,
            albedo, metallic, roughness,
            dielectricF0, dielectricF90, F0, F90
        );
    }

    for (int i = 0; i < uPointCount; ++i) {
        PointLight light = uPointLights[i];

        vec3 delta = light.position - FragPosition;
        float distanceSquared = dot(delta, delta);

        if (distanceSquared < 0.000001 ||
            distanceSquared >= light.range * light.range)
            continue;

        vec3 L = delta * inversesqrt(distanceSquared);

        float attenuation = distanceAttenuation(
            distanceSquared, light.range
        );

        result += evaluateLight(
            N, V, L, light.radiance * attenuation,
            albedo, metallic, roughness,
            dielectricF0, dielectricF90, F0, F90
        );
    }

    for (int i = 0; i < uSpotCount; ++i) {
        SpotLight light = uSpotLights[i];

        vec3 delta = light.position - FragPosition;
        float distanceSquared = dot(delta, delta);

        if (distanceSquared < 0.000001 ||
            distanceSquared >= light.range * light.range)
            continue;

        vec3 L = delta * inversesqrt(distanceSquared);
        float theta = dot(-L, light.direction);

        float cone = smoothstep(
            light.outerCos, light.innerCos, theta
        );

        if (cone <= 0.0)
            continue;

        float attenuation = distanceAttenuation(
            distanceSquared, light.range
        );

        result += evaluateLight(
            N, V, L, light.radiance * attenuation * cone,
            albedo, metallic, roughness,
            dielectricF0, dielectricF90, F0, F90
        );
    }

    return result;
}

// ==================================================
// VALIDATED IMAGE-BASED LIGHTING
// ==================================================

void evaluateIBL(
    vec3 N, vec3 V, vec3 albedo,
    float metallic, float roughness,
    vec3 dielectricF0, float dielectricF90,
    vec3 F0, float F90,
    out vec3 diffuseIBL, out vec3 specularIBL
) {
    float NdotV = clamp(dot(N, V), 0.0, 1.0);

    vec2 brdf = max(
        textureLod(uBRDFLUT, vec2(NdotV, roughness), 0.0).rg,
        vec2(0.0)
    );

    vec3 dielectricReflectance = clamp(
        dielectricF0 * brdf.x +
        vec3(dielectricF90) * brdf.y,
        0.0, 1.0
    );

    vec3 integratedReflectance = clamp(
        F0 * brdf.x + vec3(F90) * brdf.y,
        0.0, 1.0
    );

    float kD =
        (1.0 - maxComponent(dielectricReflectance)) *
        (1.0 - metallic);

    vec3 irradiance = max(
        textureLod(uIrradianceMap, N, 0.0).rgb, vec3(0.0)
    );

    diffuseIBL = irradiance * albedo * kD * uIBLStrength;

    vec3 R = safeNormalize(reflect(-V, N), N);
    float reflectionLOD = roughness * uMaxReflectionLOD;

    vec3 prefiltered = max(
        textureLod(uPrefilterMap, R, reflectionLOD).rgb, vec3(0.0)
    );

    specularIBL =
        prefiltered * integratedReflectance * uIBLStrength;
}

// ==================================================
// MAIN FRAGMENT PROGRAM
// ==================================================

void main() {
    vec4 baseSample = texture(uTexture, TexCoords);
    float alpha = baseSample.a * uAlpha;

    // PASS 1: Shadow-map generation.
    // Emission does not alter shadow-casting geometry.
    if (uShadowPass) {
        if (uAlphaMode == 2)
            discard;

        if (uAlphaMode == 1 && alpha < uAlphaCutoff)
            discard;

        FragColor = vec4(0.0);
        return;
    }

    // PASS 2: Camera-space rendering.
    vec3 albedo = clamp(baseSample.rgb * uTint, 0.0, 1.0);

    vec3 geometricNormal = getGeometricNormal();
    vec3 N = getSurfaceNormal(geometricNormal);

    ShadowReceiver shadowReceiver = prepareShadowReceiver();

    // Phase 6.5.2.2: emitted linear radiance.
    // Sample before alpha discard to preserve valid texture derivatives.
    vec3 emission = vec3(0.0);

    if (any(greaterThan(uEmissiveRadiance, vec3(0.0)))) {
        emission =
            texture(uEmissiveMap, EmissiveTexCoords).rgb *
            uEmissiveRadiance;
    }

    float metallic = uMetallic;
    float roughness = uRoughness;

    if (uHasMetallicRoughnessMap) {
        vec3 mr = texture(
            uMetallicRoughnessMap, MetallicRoughnessTexCoords
        ).rgb;

        roughness *= mr.g;
        metallic *= mr.b;
    }

    metallic = clamp(metallic, 0.0, 1.0);
    roughness = clamp(roughness, 0.045, 1.0);

    if (uAlphaMode == 1 && alpha < uAlphaCutoff)
        discard;

    if (uDiagnosticMode != 0 && uAlphaMode == 2)
        discard;

    if (uAlphaMode != 2)
        alpha = 1.0;

    // Existing material diagnostic modes.
    if (uDiagnosticMode == 1) {
        FragColor = vec4(linearToSRGB(albedo), 1.0);
        return;
    }

    if (uDiagnosticMode == 2) {
        FragColor = vec4(vec3(metallic), 1.0);
        return;
    }

    if (uDiagnosticMode == 3) {
        FragColor = vec4(vec3(roughness), 1.0);
        return;
    }

    if (uDiagnosticMode == 4) {
        FragColor = vec4(geometricNormal * 0.5 + 0.5, 1.0);
        return;
    }

    if (uDiagnosticMode == 5) {
        FragColor = vec4(N * 0.5 + 0.5, 1.0);
        return;
    }

    float dielectricF90 = clamp(uSpecularFactor, 0.0, 1.0);

    vec3 dielectricF0 =
        clamp(vec3(0.04) * uSpecularColor, 0.0, 1.0) *
        dielectricF90;

    vec3 F0 = mix(dielectricF0, albedo, metallic);
    float F90 = mix(dielectricF90, 1.0, metallic);

    if (uDiagnosticMode == 9) {
        FragColor = vec4(F0, 1.0);
        return;
    }

    // Existing PCF shadow visibility diagnostic.
    if (uDiagnosticMode == 10) {
        float visibility = 1.0;

        if (uDirectionalCount > 0) {
            visibility = getShadowVisibility(
                shadowReceiver,
                geometricNormal,
                -uDirectionalLights[0].direction
            );
        }

        FragColor = vec4(vec3(visibility), 1.0);
        return;
    }

    // Existing contact-occlusion diagnostic.
    float contactVisibility = getContactVisibility(geometricNormal);

    if (uDiagnosticMode == 11) {
        FragColor = vec4(vec3(contactVisibility), 1.0);
        return;
    }

    // Preserve glTF unlit-material rendering.
    if (uUnlit) {
        vec3 color = uDiagnosticMode == 0
            ? linearToSRGB(albedo) : vec3(0.0);

        FragColor = vec4(color, alpha);
        return;
    }

    // Preserve the basic-rendering comparison without PBR emission.
    if (!uEnablePBR && uDiagnosticMode == 0) {
        float diffuse = 0.0;

        if (uDirectionalCount > 0) {
            vec3 L = -uDirectionalLights[0].direction;

            diffuse =
                max(dot(geometricNormal, L), 0.0) *
                getShadowVisibility(
                    shadowReceiver, geometricNormal, L
                );
        }

        FragColor = vec4(
            linearToSRGB(albedo * (0.35 + 0.65 * diffuse)),
            alpha
        );

        return;
    }

    vec3 V = safeNormalize(uCameraPosition - FragPosition, N);

    if (uOrthographic)
        V = safeNormalize(uViewDirection, N);

    vec3 Lo = evaluateDynamicLights(
        shadowReceiver, geometricNormal,
        N, V, albedo, metallic, roughness,
        dielectricF0, dielectricF90, F0, F90
    );

    vec3 diffuseIBL = vec3(0.0);
    vec3 specularIBL = vec3(0.0);

    if (uEnableIBL || uDiagnosticMode != 0) {
        evaluateIBL(
            N, V, albedo, metallic, roughness,
            dielectricF0, dielectricF90, F0, F90,
            diffuseIBL, specularIBL
        );
    } else {
        diffuseIBL =
            uAmbientStrength * albedo * (1.0 - metallic);

        specularIBL =
            uAmbientStrength * F0 * 0.5;
    }

    // Existing material-specific lighting correction.
    vec3 visibility = clamp(uLightingVisibility, 0.0, 1.0);

    diffuseIBL *= visibility.x;
    specularIBL *= visibility.y;
    Lo *= visibility.z;

    // Existing ground-contact occlusion.
    diffuseIBL *= contactVisibility;
    specularIBL *= sqrt(contactVisibility);

    // Existing isolated-lighting diagnostics.
    // Emission must not contaminate these results.
    if (uDiagnosticMode == 6) {
        FragColor = vec4(displayRadiance(diffuseIBL), 1.0);
        return;
    }

    if (uDiagnosticMode == 7) {
        FragColor = vec4(displayRadiance(specularIBL), 1.0);
        return;
    }

    if (uDiagnosticMode == 8) {
        FragColor = vec4(displayRadiance(Lo), 1.0);
        return;
    }

    // Final Phase 6.5.2.2 PBR composition.
    // Emission is independent of reflected-light attenuation.
    vec3 color = diffuseIBL + specularIBL + Lo + emission;

    FragColor = vec4(displayRadiance(color), alpha);
}

#elif defined(ND_VEHICLE_INTERIOR_RUNTIME_FRAG)

// =====================================
// COMPONENT: vehicle_interior_runtime.frag
// =====================================
#line 2

in vec3 FragPosition;
in vec3 Normal;
in vec2 TexCoords;
in vec2 NormalTexCoords;
in vec2 MetallicRoughnessTexCoords;
in vec2 EmissiveTexCoords;

out vec4 FragColor;

// Material textures
uniform sampler2D uTexture;
uniform sampler2D uMetallicRoughnessMap;
uniform sampler2D uNormalMap;
uniform bool uHasMetallicRoughnessMap;
uniform bool uHasNormalMap;

// Phase 6.5.2.2: emissive materials
uniform sampler2D uEmissiveMap;
uniform vec3 uEmissiveRadiance = vec3(0.0);

// Environmental lighting
uniform samplerCube uIrradianceMap;
uniform samplerCube uPrefilterMap;
uniform sampler2D uBRDFLUT;
uniform bool uEnableIBL;
uniform float uIBLStrength;
uniform float uMaxReflectionLOD;

// Shadow mapping
uniform sampler2D uShadowMap;
uniform mat4 uLightSpaceMatrix;
uniform bool uShadowEnabled;
uniform bool uShadowPass;

// Ground-contact occlusion
uniform bool uContactEnabled;
uniform mat4 uContactWorldToVehicle;
uniform vec3 uContactDimensions;
uniform float uContactSteeringRadians;

// Material properties
uniform vec3 uTint;
uniform float uAlpha;
uniform int uAlphaMode;
uniform float uAlphaCutoff;
uniform float uMetallic;
uniform float uRoughness;
uniform float uNormalScale;
uniform float uSpecularFactor;
uniform vec3 uSpecularColor;
uniform bool uUnlit;
uniform vec3 uLightingVisibility = vec3(1.0);

// Camera and rendering
uniform vec3 uCameraPosition;
uniform bool uOrthographic;
uniform vec3 uViewDirection;
uniform float uAmbientStrength;
uniform float uExposure;
uniform bool uEnablePBR;
uniform int uDiagnosticMode;

const float PI = 3.14159265359;

// ==================================================
// DYNAMIC LIGHTS
// ==================================================

const int MAX_DIRECTIONAL_LIGHTS = 4;
const int MAX_POINT_LIGHTS = 16;
const int MAX_SPOT_LIGHTS = 8;

struct DirectionalLight {
    vec3 direction;
    vec3 radiance;
};

struct PointLight {
    vec3 position;
    vec3 radiance;
    float range;
};

struct SpotLight {
    vec3 position;
    vec3 direction;
    vec3 radiance;
    float range;
    float innerCos;
    float outerCos;
};

uniform DirectionalLight uDirectionalLights[MAX_DIRECTIONAL_LIGHTS];
uniform PointLight uPointLights[MAX_POINT_LIGHTS];
uniform SpotLight uSpotLights[MAX_SPOT_LIGHTS];

uniform int uDirectionalCount;
uniform int uPointCount;
uniform int uSpotCount;

// ==================================================
// COLOR CONVERSION
// ==================================================

vec3 linearToSRGB(vec3 color) {
    color = max(color, vec3(0.0));

    vec3 low = color * 12.92;
    vec3 high = 1.055 * pow(color, vec3(1.0 / 2.4)) - 0.055;

    return mix(high, low, lessThanEqual(color, vec3(0.0031308)));
}

vec3 toneMapACES(vec3 color) {
    return clamp(
        (color * (2.51 * color + 0.03)) /
        (color * (2.43 * color + 0.59) + 0.14),
        0.0, 1.0
    );
}

vec3 displayRadiance(vec3 color) {
    return linearToSRGB(
        toneMapACES(max(color, vec3(0.0)) * uExposure)
    );
}

float maxComponent(vec3 color) {
    return max(color.r, max(color.g, color.b));
}

vec3 safeNormalize(vec3 value, vec3 fallback) {
    float squaredLength = dot(value, value);

    if (squaredLength < 0.00000001)
        return fallback;

    return value * inversesqrt(squaredLength);
}

// ==================================================
// SURFACE NORMALS
// ==================================================

vec3 getGeometricNormal() {
    vec3 N = safeNormalize(Normal, vec3(0.0, 1.0, 0.0));
    return gl_FrontFacing ? N : -N;
}

vec3 getSurfaceNormal(vec3 N) {
    if (!uHasNormalMap)
        return N;

    vec3 normalSample =
        texture(uNormalMap, NormalTexCoords).rgb * 2.0 - 1.0;

    normalSample.xy *= uNormalScale;

    vec3 dpdx = dFdx(FragPosition);
    vec3 dpdy = dFdy(FragPosition);

    vec2 duvdx = dFdx(NormalTexCoords);
    vec2 duvdy = dFdy(NormalTexCoords);

    float determinant = duvdx.x * duvdy.y - duvdx.y * duvdy.x;

    if (abs(determinant) < 0.00000001)
        return N;

    vec3 tangentRaw =
        (dpdx * duvdy.y - dpdy * duvdx.y) / determinant;

    vec3 bitangentRaw =
        (dpdy * duvdx.x - dpdx * duvdy.x) / determinant;

    vec3 tangent = tangentRaw - N * dot(N, tangentRaw);
    float tangentLength = length(tangent);

    if (tangentLength < 0.000001 ||
        length(normalSample) < 0.000001)
        return N;

    vec3 T = tangent / tangentLength;

    float handedness =
        dot(cross(N, T), bitangentRaw) < 0.0 ? -1.0 : 1.0;

    vec3 B = normalize(cross(N, T)) * handedness;

    return safeNormalize(
        mat3(T, B, N) * normalize(normalSample), N
    );
}

// ==================================================
// PRESERVED GROUND-CONTACT OCCLUSION
// ==================================================

vec2 inverseTireRotation(vec2 offset, float angle) {
    float c = cos(angle);
    float s = sin(angle);

    return vec2(
        c * offset.x - s * offset.y,
        s * offset.x + c * offset.y
    );
}

float tireOcclusion(
    vec2 position,
    vec2 center,
    vec2 radius,
    float steeringAngle
) {
    vec2 offset = inverseTireRotation(
        position - center, steeringAngle
    );

    vec2 normalizedOffset = offset / max(radius, vec2(0.001));
    float distanceFromCenter = length(normalizedOffset);

    float influence =
        1.0 - smoothstep(0.12, 1.0, distanceFromCenter);

    return 0.62 * influence;
}

float getContactVisibility(vec3 geometricNormal) {
    if (!uContactEnabled)
        return 1.0;

    vec3 localPosition = (
        uContactWorldToVehicle * vec4(FragPosition, 1.0)
    ).xyz;

    float width = max(uContactDimensions.x, 0.001);
    float vehicleLength = max(uContactDimensions.z, 0.001);

    float normalWeight = smoothstep(
        0.5, 0.95, dot(geometricNormal, vec3(0.0, 1.0, 0.0))
    );

    float heightWeight =
        1.0 - smoothstep(0.05, 0.80, abs(localPosition.y));

    if (normalWeight <= 0.0 || heightWeight <= 0.0)
        return 1.0;

    vec2 position = localPosition.xz;
    vec2 halfSize = vec2(width, vehicleLength) * 0.5;

    vec2 maximumExtent = halfSize * vec2(1.35, 1.25);

    if (any(greaterThan(abs(position), maximumExtent)))
        return 1.0;

    vec2 innerExtent = halfSize * vec2(0.55, 0.68);
    vec2 falloffExtent = halfSize * vec2(0.60, 0.45);

    vec2 outside = max(abs(position) - innerExtent, vec2(0.0));

    float bodyDistance = length(
        outside / max(falloffExtent, vec2(0.001))
    );

    float bodyOcclusion =
        0.48 * (1.0 - smoothstep(0.0, 1.0, bodyDistance));

    // Measured BMW wheel-pivot ratios.
    float frontX = width * 0.38475;
    float rearX  = width * 0.38425;
    float frontZ = vehicleLength * 0.321377;
    float rearZ  = vehicleLength * -0.283007;

    vec2 frontRadius = vec2(width * 0.135, vehicleLength * 0.080);
    vec2 rearRadius  = vec2(width * 0.150, vehicleLength * 0.080);

    float frontLeft = tireOcclusion(
        position, vec2(frontX, frontZ),
        frontRadius, uContactSteeringRadians
    );

    float frontRight = tireOcclusion(
        position, vec2(-frontX, frontZ),
        frontRadius, uContactSteeringRadians
    );

    float rearLeft = tireOcclusion(
        position, vec2(rearX, rearZ),
        rearRadius, 0.0
    );

    float rearRight = tireOcclusion(
        position, vec2(-rearX, rearZ),
        rearRadius, 0.0
    );

    float visibility =
        (1.0 - bodyOcclusion) *
        (1.0 - frontLeft) *
        (1.0 - frontRight) *
        (1.0 - rearLeft) *
        (1.0 - rearRight);

    visibility = clamp(visibility, 0.15, 1.0);

    return mix(1.0, visibility, heightWeight * normalWeight);
}

// ==================================================
// RECEIVER-PLANE DEPTH CORRECTION
// ==================================================

struct ShadowReceiver {
    vec3 projected;
    vec2 depthGradient;
    bool gradientValid;
};

ShadowReceiver prepareShadowReceiver() {
    ShadowReceiver receiver;

    receiver.depthGradient = vec2(0.0);
    receiver.gradientValid = false;

    vec4 lightClip = uLightSpaceMatrix * vec4(FragPosition, 1.0);

    receiver.projected =
        lightClip.xyz / lightClip.w * 0.5 + 0.5;

    vec3 dx = dFdx(receiver.projected);
    vec3 dy = dFdy(receiver.projected);

    float determinant = dx.x * dy.y - dx.y * dy.x;
    float derivativeScale = length(dx.xy) * length(dy.xy);

    if (derivativeScale > 1e-20 &&
        abs(determinant) > 0.0001 * derivativeScale) {

        vec2 gradient;

        gradient.x =
            (dx.z * dy.y - dx.y * dy.z) / determinant;

        gradient.y =
            (dx.x * dy.z - dx.z * dy.x) / determinant;

        if (!any(isnan(gradient)) && !any(isinf(gradient))) {
            receiver.depthGradient = gradient;
            receiver.gradientValid = true;
        }
    }

    return receiver;
}

float shadowDepthUnitsPerMeter() {
    vec3 depthRow = vec3(
        uLightSpaceMatrix[0][2],
        uLightSpaceMatrix[1][2],
        uLightSpaceMatrix[2][2]
    );

    return 0.5 * length(depthRow);
}

float compareShadowTexel(
    ivec2 texel,
    ivec2 mapSize,
    float receiverDepth,
    float bias
) {
    if (any(lessThan(texel, ivec2(0))) ||
        any(greaterThanEqual(texel, mapSize)))
        return 1.0;

    float storedDepth = texelFetch(uShadowMap, texel, 0).r;

    if (storedDepth >= 1.0)
        return 1.0;

    return receiverDepth - bias > storedDepth ? 0.0 : 1.0;
}

// ==================================================
// PRESERVED WEIGHTED 3 x 3 PCF
// ==================================================

float getShadowVisibility(
    ShadowReceiver receiver,
    vec3 geometricNormal,
    vec3 L
) {
    if (!uShadowEnabled)
        return 1.0;

    vec3 projected = receiver.projected;

    if (projected.x < 0.0 || projected.x > 1.0 ||
        projected.y < 0.0 || projected.y > 1.0 ||
        projected.z <= 0.0 || projected.z >= 1.0)
        return 1.0;

    ivec2 mapSize = textureSize(uShadowMap, 0);
    vec2 texelSize = 1.0 / vec2(mapSize);
    vec2 texelPosition = projected.xy * vec2(mapSize);

    ivec2 centerTexel = clamp(
        ivec2(floor(texelPosition)),
        ivec2(0), mapSize - ivec2(1)
    );

    vec2 centerUV =
        (vec2(centerTexel) + vec2(0.5)) * texelSize;

    vec2 centerDeltaUV = centerUV - projected.xy;

    float depthScale = shadowDepthUnitsPerMeter();
    float NdotL = clamp(dot(geometricNormal, L), 0.0, 1.0);

    float correctedCenterDepth = projected.z;
    float bias = 0.0;

    bool centerCorrectionUsable = false;
    bool pcfUsable = false;

    if (receiver.gradientValid) {
        float centerFootprint = dot(
            abs(receiver.depthGradient), texelSize * 0.5
        );

        float maxCorrection = 0.06 * depthScale;

        if (centerFootprint <= maxCorrection) {
            centerCorrectionUsable = true;

            correctedCenterDepth += dot(
                receiver.depthGradient, centerDeltaUV
            );

            float baseBias =
                (0.0025 + 0.0020 * (1.0 - NdotL)) *
                depthScale;

            float residualBias = min(
                centerFootprint * 0.10, 0.003 * depthScale
            );

            bias = baseBias + residualBias;

            float kernelFootprint = dot(
                abs(receiver.depthGradient), texelSize * 1.5
            );

            pcfUsable = kernelFootprint <= maxCorrection;
        }
    }

    if (!centerCorrectionUsable) {
        float slope =
            sqrt(max(1.0 - NdotL * NdotL, 0.0)) /
            max(NdotL, 0.15);

        float worldBias = clamp(
            0.004 + 0.006 * slope, 0.004, 0.025
        );

        bias = worldBias * depthScale;
    }

    if (!pcfUsable) {
        return compareShadowTexel(
            centerTexel, mapSize, correctedCenterDepth, bias
        );
    }

    float visibilitySum = 0.0;
    float weightSum = 0.0;

    for (int y = -1; y <= 1; ++y) {
        for (int x = -1; x <= 1; ++x) {
            ivec2 sampleTexel = centerTexel + ivec2(x, y);

            vec2 sampleCenter = vec2(sampleTexel) + vec2(0.5);

            vec2 distanceInTexels =
                abs(sampleCenter - texelPosition);

            vec2 weights = max(
                vec2(1.5) - distanceInTexels, vec2(0.0)
            );

            float weight = weights.x * weights.y;

            if (weight <= 0.0)
                continue;

            vec2 sampleUV = sampleCenter * texelSize;
            vec2 sampleDeltaUV = sampleUV - projected.xy;

            float correctedDepth =
                projected.z +
                dot(receiver.depthGradient, sampleDeltaUV);

            float sampleVisibility = compareShadowTexel(
                sampleTexel, mapSize, correctedDepth, bias
            );

            visibilitySum += sampleVisibility * weight;
            weightSum += weight;
        }
    }

    if (weightSum <= 0.000001)
        return 1.0;

    return clamp(visibilitySum / weightSum, 0.0, 1.0);
}

// ==================================================
// MICROFACET BRDF
// ==================================================

float distributionGGX(vec3 N, vec3 H, float roughness) {
    float a = roughness * roughness;
    float a2 = a * a;

    float NdotH = max(dot(N, H), 0.0);
    float NdotH2 = NdotH * NdotH;

    float denominator = 1.0 - NdotH2 + a2 * NdotH2;

    return a2 / max(
        PI * denominator * denominator, 0.00000001
    );
}

float geometrySchlickGGX(float NdotX, float roughness) {
    float r = roughness + 1.0;
    float k = r * r / 8.0;

    return NdotX / max(
        NdotX * (1.0 - k) + k, 0.000001
    );
}

float geometrySmith(vec3 N, vec3 V, vec3 L, float roughness) {
    return
        geometrySchlickGGX(max(dot(N, V), 0.0), roughness) *
        geometrySchlickGGX(max(dot(N, L), 0.0), roughness);
}

vec3 fresnelSchlick(float cosTheta, vec3 F0, float F90) {
    return F0 + (vec3(F90) - F0) *
        pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

// ==================================================
// DIRECT LIGHTING
// ==================================================

vec3 evaluateLight(
    vec3 N, vec3 V, vec3 L, vec3 radiance,
    vec3 albedo, float metallic, float roughness,
    vec3 dielectricF0, float dielectricF90,
    vec3 F0, float F90
) {
    float NdotL = max(dot(N, L), 0.0);
    float NdotV = max(dot(N, V), 0.0);

    if (NdotL <= 0.0 || NdotV <= 0.0)
        return vec3(0.0);

    vec3 halfway = V + L;

    if (dot(halfway, halfway) < 0.000001)
        return vec3(0.0);

    vec3 H = normalize(halfway);
    float HdotV = clamp(dot(H, V), 0.0, 1.0);

    float D = distributionGGX(N, H, roughness);
    float G = geometrySmith(N, V, L, roughness);

    vec3 F = fresnelSchlick(HdotV, F0, F90);

    vec3 dielectricF = fresnelSchlick(
        HdotV, dielectricF0, dielectricF90
    );

    float kD =
        (1.0 - clamp(maxComponent(dielectricF), 0.0, 1.0)) *
        (1.0 - metallic);

    vec3 specular = D * G * F /
        max(4.0 * NdotV * NdotL, 0.0001);

    vec3 diffuse = kD * albedo / PI;

    return (diffuse + specular) * radiance * NdotL;
}

float distanceAttenuation(float distanceSquared, float lightRange) {
    float rangeSquared = lightRange * lightRange;
    float ratioSquared = distanceSquared / rangeSquared;

    float cutoff = max(
        1.0 - ratioSquared * ratioSquared, 0.0
    );

    return cutoff * cutoff / max(distanceSquared, 0.25);
}


// ==================================================
// PHASE 6.5.3.2 - AUTOMOTIVE BEAM PROFILE
// ==================================================


uniform vec3 uBeamUp = vec3(0.0, 1.0, 0.0);

float beamGaussian(float value, float sigma) {
    float t = value / sigma;
    return exp(-0.5 * t * t);
}

float automotiveBeamProfile(
    vec3 ray,
    vec3 beamDirection
) {
    vec3 up = normalize(uBeamUp);
    vec3 axis = normalize(beamDirection);

    // Recover the horizontal forward direction.
    vec3 forward = axis - up * dot(axis, up);

    float forwardLength = length(forward);

    if (forwardLength < 0.00001)
        return 0.0;

    forward /= forwardLength;

    vec3 side = normalize(cross(up, forward));

    float ahead = dot(ray, forward);

    // Never illuminate behind the headlamp.
    if (ahead <= 0.0)
        return 0.0;

    float azimuth = degrees(
        atan(dot(ray, side), ahead)
    );

    float elevation = degrees(
        atan(dot(ray, up), ahead)
    );

    float axisElevation = degrees(
        asin(clamp(dot(axis, up), -1.0, 1.0))
    );

    float relativeElevation =
        elevation - axisElevation;

    // Wide horizontal distribution.
    float horizontal =
        0.65 * beamGaussian(
            azimuth, 9.0
        )
        + 0.35 * beamGaussian(
            azimuth, 23.0
        );

    horizontal *= 1.0 - smoothstep(
        30.0,
        42.0,
        abs(azimuth)
    );

    // Concentrated distant core with gentle foreground fill.
    float vertical =
        0.93 * beamGaussian(
            relativeElevation,
            1.6
        )
        + 0.07 * beamGaussian(
            relativeElevation + 3.0,
            4.0
        );

    // Soft upper cutoff.
    float upperCutoff = 1.0 - smoothstep(
        0.6,
        1.1,
        relativeElevation
    );

    // Avoid excessive illumination directly below the bumper.
    float lowerCutoff = smoothstep(
        -18.0,
        -8.0,
        relativeElevation
    );

    return clamp(
        horizontal * vertical
        * upperCutoff * lowerCutoff,
        0.0, 1.0
    );
}


// ==================================================
// PHASE 6.5.3.3 - INDEPENDENT VEHICLE HEADLIGHTS
// ==================================================

struct VehicleHeadlight {
    vec3 position;
    vec3 direction;
    vec3 radiance;
    float range;
};

uniform VehicleHeadlight uVehicleHeadlights[2];
uniform bool uVehicleHeadlightsEnabled = false;

// PHASE 6.5.4.4.4 - INDEPENDENT REAR LIGHTS

struct VehicleRearLight {
    vec3 position;
    vec3 direction;
    vec3 radiance;
    float range;
    float innerCos;
    float outerCos;
};

uniform VehicleRearLight uVehicleRearLights[5];
uniform bool uVehicleRearLightsEnabled = false;


// ==================================================
// DYNAMIC VEHICLE SIGNAL LIGHTS
// ==================================================

struct VehicleSignalLight {
    vec3 position;
    vec3 direction;
    vec3 radiance;
    float range;
    float innerCos;
    float outerCos;
};

uniform VehicleSignalLight uVehicleSignalLights[6];

uniform bool uVehicleSignalLightsEnabled = false;


// PHASE 6.6 INTERIOR LIGHTING

uniform bool uInteriorReceiver = false;
uniform float uInteriorLevel = 0.0;
uniform mat4 uInteriorVehicleFrame;

vec3 evaluateInteriorLights(
    vec3 N, vec3 V, vec3 albedo,
    float metallic, float roughness,
    vec3 dielectricF0, float dielectricF90,
    vec3 F0, float F90
) {
    // PHASE 6.6 CABIN CALIBRATION V2

    if (!uInteriorReceiver || uInteriorLevel <= 0.0)
        return vec3(0.0);

    // Existing vehicle-local light positions.

    const vec3 positions[3] = vec3[3](
        vec3(0.0, 1.12, 0.30),
        vec3(0.38, 0.66, 0.45),
        vec3(-0.38, 0.66, 0.45)
    );

    // Improved illumination ranges.

    const float ranges[3] =
        float[3](1.00, 0.80, 0.80);

    // Improved light intensities.

    const float powers[3] =
        float[3](0.30, 0.15, 0.15);

    vec3 up = normalize(
        mat3(uInteriorVehicleFrame) *
        vec3(0, 1, 0)
    );

    vec3 result = vec3(0.0);

    float fill = 0.0;

    for (int i = 0; i < 3; ++i) {

        vec3 world = (
            uInteriorVehicleFrame *
            vec4(positions[i], 1.0)
        ).xyz;

        vec3 delta = world - FragPosition;

        float d2 = dot(delta, delta);

        float r2 = ranges[i] * ranges[i];

        if (d2 <= 1e-8 || d2 >= r2)
            continue;

        vec3 L = delta * inversesqrt(d2);

        // Restrict illumination toward the roof.

        float elevation = dot(-L, up);

        float direction = i == 0

            ? 1.0 - smoothstep(
                0.02, 0.40, elevation
            )

            : smoothstep(
                -0.20, 0.45, -elevation
            );

        // Smooth distance attenuation.

        float q = d2 / r2;

        float cutoff = 1.0 - q*q;

        float weight =
            cutoff * cutoff * direction;

        fill = max(fill, weight);

        vec3 radiance =

            vec3(1.0, 0.65, 0.30) *

            powers[i] *

            uInteriorLevel *

            weight / (d2 + 0.09);

        result += evaluateLight(
            N, V, L, radiance,
            albedo, metallic, roughness,
            dielectricF0, dielectricF90,
            F0, F90
        );
    }

    // Localized diffuse fill improves visibility
    // of dark cabin surfaces without changing
    // global scene exposure.

    result +=

        0.10 *

        uInteriorLevel *

        fill *

        vec3(1.0, 0.82, 0.65) *

        albedo *

        (1.0 - metallic);

    return result;
}

vec3 evaluateDynamicLights(
    ShadowReceiver receiver,
    vec3 geometricNormal,
    vec3 N, vec3 V, vec3 albedo,
    float metallic, float roughness,
    vec3 dielectricF0, float dielectricF90,
    vec3 F0, float F90
) {
    vec3 result = vec3(0.0);

    for (int i = 0; i < uDirectionalCount; ++i) {
        DirectionalLight light = uDirectionalLights[i];
        vec3 L = -light.direction;
        float visibility = 1.0;

        if (i == 0) {
            visibility = getShadowVisibility(
                receiver, geometricNormal, L
            );
        }

        result += evaluateLight(
            N, V, L, light.radiance * visibility,
            albedo, metallic, roughness,
            dielectricF0, dielectricF90, F0, F90
        );
    }

    for (int i = 0; i < uPointCount; ++i) {
        PointLight light = uPointLights[i];

        vec3 delta = light.position - FragPosition;
        float distanceSquared = dot(delta, delta);

        if (distanceSquared < 0.000001 ||
            distanceSquared >= light.range * light.range)
            continue;

        vec3 L = delta * inversesqrt(distanceSquared);

        float attenuation = distanceAttenuation(
            distanceSquared, light.range
        );

        result += evaluateLight(
            N, V, L, light.radiance * attenuation,
            albedo, metallic, roughness,
            dielectricF0, dielectricF90, F0, F90
        );
    }

    for (int i = 0; i < uSpotCount; ++i) {
        SpotLight light = uSpotLights[i];

        vec3 delta = light.position - FragPosition;
        float distanceSquared = dot(delta, delta);

        if (distanceSquared < 0.000001 ||
            distanceSquared >= light.range * light.range)
            continue;

        vec3 L = delta * inversesqrt(distanceSquared);
        float theta = dot(-L, light.direction);

        float cone = smoothstep(
            light.outerCos, light.innerCos, theta
        );

        if (cone <= 0.0)
            continue;

        float attenuation = distanceAttenuation(
            distanceSquared, light.range
        );

        result += evaluateLight(
            N, V, L, light.radiance * attenuation * cone,
            albedo, metallic, roughness,
            dielectricF0, dielectricF90, F0, F90
        );
    }


    // Player headlights use their own automotive angular profile.
    // Ordinary directional, point and spotlights remain unchanged.
    if (uVehicleHeadlightsEnabled) {
        for (int i = 0; i < 2; ++i) {
            VehicleHeadlight light = uVehicleHeadlights[i];

            if (maxComponent(light.radiance) <= 0.0 ||
                light.range <= 0.0)
                continue;

            vec3 delta = light.position - FragPosition;
            float distanceSquared = dot(delta, delta);

            if (distanceSquared < 0.000001 ||
                distanceSquared >= light.range * light.range)
                continue;

            vec3 L = delta * inversesqrt(distanceSquared);

            float angular = automotiveBeamProfile(
                -L, light.direction
            );

            if (angular <= 0.0)
                continue;

            float attenuation = distanceAttenuation(
                distanceSquared, light.range
            );

            result += evaluateLight(
                N, V, L,
                light.radiance * angular * attenuation,
                albedo, metallic, roughness,
                dielectricF0, dielectricF90, F0, F90
            );
        }
    }

    // ==========================================
    // DYNAMIC REAR RED ILLUMINATION
    // ==========================================

    if (uVehicleRearLightsEnabled) {
        for (int i = 0; i < 5; ++i) {
            VehicleRearLight light = uVehicleRearLights[i];

            if (maxComponent(light.radiance) <= 0.0 ||
                light.range <= 0.0 ||
                light.innerCos <= light.outerCos)
                continue;

            vec3 delta = light.position - FragPosition;

            float d2 = dot(delta, delta);
            float r2 = light.range * light.range;

            if (d2 <= 1e-12 || d2 >= r2)
                continue;

            vec3 L = delta * inversesqrt(d2);

            float cone = smoothstep(
                light.outerCos,
                light.innerCos,
                dot(-L, light.direction)
            );

            if (cone <= 0.0)
                continue;

            // Match the verified CPU attenuation model.
            // Softening radius = 0.35 meters.

            float ratio2 = d2 / r2;

            float cutoff = max(
                0.0, 1.0 - ratio2 * ratio2
            );

            float attenuation =
                cutoff * cutoff / (d2 + 0.1225);

            result += evaluateLight(
                N, V, L,
                light.radiance * cone * attenuation,
                albedo, metallic, roughness,
                dielectricF0, dielectricF90, F0, F90
            );
        }
    }


    // Independent amber indicator and white reverse sources.

    if (uVehicleSignalLightsEnabled) {

        for (int i = 0; i < 6; ++i) {

            VehicleSignalLight light =
                uVehicleSignalLights[i];

            if (
                maxComponent(light.radiance) <= 0.0 ||
                light.range <= 0.0
            ) {
                continue;
            }

            vec3 delta =
                light.position - FragPosition;

            float d2 = dot(delta, delta);

            float r2 =
                light.range * light.range;

            if (
                d2 <= 0.000000000001 ||
                d2 >= r2
            ) {
                continue;
            }

            vec3 L =
                delta * inversesqrt(d2);

            float cosine =
                dot(-L, light.direction);

            float cone = smoothstep(
                light.outerCos,
                light.innerCos,
                cosine
            );

            if (cone <= 0.0)
                continue;

            // Match the verified CPU attenuation model.

            float q2 = d2 / r2;

            float cutoff =
                max(0.0, 1.0 - q2 * q2);

            float attenuation =
                cutoff * cutoff /
                (d2 + 0.1225);

            result += evaluateLight(
                N, V, L,
                light.radiance * attenuation * cone,
                albedo, metallic, roughness,
                dielectricF0, dielectricF90,
                F0, F90
            );
        }
    }

    return result;
}

// ==================================================
// VALIDATED IMAGE-BASED LIGHTING
// ==================================================

void evaluateIBL(
    vec3 N, vec3 V, vec3 albedo,
    float metallic, float roughness,
    vec3 dielectricF0, float dielectricF90,
    vec3 F0, float F90,
    out vec3 diffuseIBL, out vec3 specularIBL
) {
    float NdotV = clamp(dot(N, V), 0.0, 1.0);

    vec2 brdf = max(
        textureLod(uBRDFLUT, vec2(NdotV, roughness), 0.0).rg,
        vec2(0.0)
    );

    vec3 dielectricReflectance = clamp(
        dielectricF0 * brdf.x +
        vec3(dielectricF90) * brdf.y,
        0.0, 1.0
    );

    vec3 integratedReflectance = clamp(
        F0 * brdf.x + vec3(F90) * brdf.y,
        0.0, 1.0
    );

    float kD =
        (1.0 - maxComponent(dielectricReflectance)) *
        (1.0 - metallic);

    vec3 irradiance = max(
        textureLod(uIrradianceMap, N, 0.0).rgb, vec3(0.0)
    );

    diffuseIBL = irradiance * albedo * kD * uIBLStrength;

    vec3 R = safeNormalize(reflect(-V, N), N);
    float reflectionLOD = roughness * uMaxReflectionLOD;

    vec3 prefiltered = max(
        textureLod(uPrefilterMap, R, reflectionLOD).rgb, vec3(0.0)
    );

    specularIBL =
        prefiltered * integratedReflectance * uIBLStrength;
}

// ==================================================
// MAIN FRAGMENT PROGRAM
// ==================================================

void main() {
    vec4 baseSample = texture(uTexture, TexCoords);
    float alpha = baseSample.a * uAlpha;

    // PASS 1: Shadow-map generation.
    // Emission does not alter shadow-casting geometry.
    if (uShadowPass) {
        if (uAlphaMode == 2)
            discard;

        if (uAlphaMode == 1 && alpha < uAlphaCutoff)
            discard;

        FragColor = vec4(0.0);
        return;
    }

    // PASS 2: Camera-space rendering.
    vec3 albedo = clamp(baseSample.rgb * uTint, 0.0, 1.0);

    vec3 geometricNormal = getGeometricNormal();
    vec3 N = getSurfaceNormal(geometricNormal);

    ShadowReceiver shadowReceiver = prepareShadowReceiver();

    // Phase 6.5.2.2: emitted linear radiance.
    // Sample before alpha discard to preserve valid texture derivatives.
    vec3 emission = vec3(0.0);

    if (any(greaterThan(uEmissiveRadiance, vec3(0.0)))) {
        emission =
            texture(uEmissiveMap, EmissiveTexCoords).rgb *
            uEmissiveRadiance;
    }

    float metallic = uMetallic;
    float roughness = uRoughness;

    if (uHasMetallicRoughnessMap) {
        vec3 mr = texture(
            uMetallicRoughnessMap, MetallicRoughnessTexCoords
        ).rgb;

        roughness *= mr.g;
        metallic *= mr.b;
    }

    metallic = clamp(metallic, 0.0, 1.0);
    roughness = clamp(roughness, 0.045, 1.0);

    if (uAlphaMode == 1 && alpha < uAlphaCutoff)
        discard;

    if (uDiagnosticMode != 0 && uAlphaMode == 2)
        discard;

    if (uAlphaMode != 2)
        alpha = 1.0;

    // Existing material diagnostic modes.
    if (uDiagnosticMode == 1) {
        FragColor = vec4(linearToSRGB(albedo), 1.0);
        return;
    }

    if (uDiagnosticMode == 2) {
        FragColor = vec4(vec3(metallic), 1.0);
        return;
    }

    if (uDiagnosticMode == 3) {
        FragColor = vec4(vec3(roughness), 1.0);
        return;
    }

    if (uDiagnosticMode == 4) {
        FragColor = vec4(geometricNormal * 0.5 + 0.5, 1.0);
        return;
    }

    if (uDiagnosticMode == 5) {
        FragColor = vec4(N * 0.5 + 0.5, 1.0);
        return;
    }

    float dielectricF90 = clamp(uSpecularFactor, 0.0, 1.0);

    vec3 dielectricF0 =
        clamp(vec3(0.04) * uSpecularColor, 0.0, 1.0) *
        dielectricF90;

    vec3 F0 = mix(dielectricF0, albedo, metallic);
    float F90 = mix(dielectricF90, 1.0, metallic);

    if (uDiagnosticMode == 9) {
        FragColor = vec4(F0, 1.0);
        return;
    }

    // Existing PCF shadow visibility diagnostic.
    if (uDiagnosticMode == 10) {
        float visibility = 1.0;

        if (uDirectionalCount > 0) {
            visibility = getShadowVisibility(
                shadowReceiver,
                geometricNormal,
                -uDirectionalLights[0].direction
            );
        }

        FragColor = vec4(vec3(visibility), 1.0);
        return;
    }

    // Existing contact-occlusion diagnostic.
    float contactVisibility = getContactVisibility(geometricNormal);

    if (uDiagnosticMode == 11) {
        FragColor = vec4(vec3(contactVisibility), 1.0);
        return;
    }

    // Preserve glTF unlit-material rendering.
    if (uUnlit) {
        vec3 color = uDiagnosticMode == 0
            ? linearToSRGB(albedo) : vec3(0.0);

        FragColor = vec4(color, alpha);
        return;
    }

    // Preserve the basic-rendering comparison without PBR emission.
    if (!uEnablePBR && uDiagnosticMode == 0) {
        float diffuse = 0.0;

        if (uDirectionalCount > 0) {
            vec3 L = -uDirectionalLights[0].direction;

            diffuse =
                max(dot(geometricNormal, L), 0.0) *
                getShadowVisibility(
                    shadowReceiver, geometricNormal, L
                );
        }

        FragColor = vec4(
            linearToSRGB(albedo * (0.35 + 0.65 * diffuse)),
            alpha
        );

        return;
    }

    vec3 V = safeNormalize(uCameraPosition - FragPosition, N);

    if (uOrthographic)
        V = safeNormalize(uViewDirection, N);

    vec3 Lo = evaluateDynamicLights(
        shadowReceiver, geometricNormal,
        N, V, albedo, metallic, roughness,
        dielectricF0, dielectricF90, F0, F90
    );

    vec3 diffuseIBL = vec3(0.0);
    vec3 specularIBL = vec3(0.0);

    if (uEnableIBL || uDiagnosticMode != 0) {
        evaluateIBL(
            N, V, albedo, metallic, roughness,
            dielectricF0, dielectricF90, F0, F90,
            diffuseIBL, specularIBL
        );
    } else {
        diffuseIBL =
            uAmbientStrength * albedo * (1.0 - metallic);

        specularIBL =
            uAmbientStrength * F0 * 0.5;
    }

    // Existing material-specific lighting correction.
    vec3 visibility = clamp(uLightingVisibility, 0.0, 1.0);

    diffuseIBL *= visibility.x;
    specularIBL *= visibility.y;
    Lo *= visibility.z;

    // Cabin lights are local, independent of outdoor visibility.
    if (uDiagnosticMode == 0)
        Lo += evaluateInteriorLights(
            N, V, albedo, metallic, roughness,
            dielectricF0, dielectricF90, F0, F90
        );

    // Existing ground-contact occlusion.
    diffuseIBL *= contactVisibility;
    specularIBL *= sqrt(contactVisibility);

    // Existing isolated-lighting diagnostics.
    // Emission must not contaminate these results.
    if (uDiagnosticMode == 6) {
        FragColor = vec4(displayRadiance(diffuseIBL), 1.0);
        return;
    }

    if (uDiagnosticMode == 7) {
        FragColor = vec4(displayRadiance(specularIBL), 1.0);
        return;
    }

    if (uDiagnosticMode == 8) {
        FragColor = vec4(displayRadiance(Lo), 1.0);
        return;
    }

    // Final Phase 6.5.2.2 PBR composition.
    // Emission is independent of reflected-light attenuation.
    vec3 color = diffuseIBL + specularIBL + Lo + emission;

    FragColor = vec4(displayRadiance(color), alpha);
}

#elif defined(ND_CITY_LAMP_FIELD_FRAG)

// =====================================
// COMPONENT: city_lamp_field.frag
// =====================================
#line 2

in vec2 worldXZ;

uniform sampler2D uField;

uniform float uExtent;

out vec4 frag;

void main(){

    vec2 uv=

        worldXZ/(2.0*uExtent)+0.5;


    float f=

        texture(

            uField,

            clamp(uv,0.0,1.0)

        ).r;


    // Warm streetlight illumination.

    frag=vec4(

        vec3(0.23,0.17,0.10)*f,

        0.0
    );
}

#elif defined(ND_NIGHT_GLB_FRAG)

// =====================================
// COMPONENT: night_glb.frag
// =====================================
#line 2

in vec2 tex;
in vec4 tint;

out vec4 frag;

uniform sampler2D uMap;

uniform vec3 uFactor;

uniform float uExposure;

void main(){

    vec4 t=texture(uMap,tex)*tint;

    if(t.a<0.01)
        discard;

    vec3 c=max(

        t.rgb*uFactor,

        vec3(0.0)
    );

    c=pow(

        clamp(c*uExposure,0.0,1.0),

        vec3(1.0/2.2)
    );

    frag=vec4(c*t.a,1.0);
}

#else
#error Missing or invalid NeonDrive shader variant
#endif
