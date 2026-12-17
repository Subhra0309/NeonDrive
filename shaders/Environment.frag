#version 410 core

#if defined(ND_IBL_BAKE_FRAG)

// =====================================
// COMPONENT: ibl_bake.frag
// =====================================
#line 2

in vec2 UV;

out vec4 FragColor;

uniform int uPass;
uniform int uFace;

uniform float uRoughness;
uniform float uEnvironmentResolution;

uniform sampler2D uEquirectangular;
uniform samplerCube uEnvironment;

const float PI = 3.141592653589793;

const uint DIFFUSE_SAMPLES = 256u;
const uint SPECULAR_SAMPLES = 256u;
const uint BRDF_SAMPLES = 512u;

// ==================================================
// CUBEMAP FACE TO DIRECTION
// ==================================================

vec3 faceDirection(int face, vec2 uv) {
    vec2 p = uv * 2.0 - 1.0;

    if (face == 0)
        return normalize(vec3(1.0, -p.y, -p.x));

    if (face == 1)
        return normalize(vec3(-1.0, -p.y, p.x));

    if (face == 2)
        return normalize(vec3(p.x, 1.0, p.y));

    if (face == 3)
        return normalize(vec3(p.x, -1.0, -p.y));

    if (face == 4)
        return normalize(vec3(p.x, -p.y, 1.0));

    return normalize(vec3(-p.x, -p.y, -1.0));
}

// ==================================================
// EQUIRECTANGULAR SAMPLING
// ==================================================

vec3 sampleHDR(vec3 direction) {
    float longitude =
        atan(direction.z, direction.x);

    float latitude =
        acos(clamp(direction.y, -1.0, 1.0));

    vec2 uv = vec2(
        longitude / (2.0 * PI) + 0.5,
        latitude / PI
    );

    return textureLod(
        uEquirectangular,
        uv,
        0.0
    ).rgb;
}

// ==================================================
// HAMMERSLEY LOW-DISCREPANCY SAMPLING
// ==================================================

float radicalInverse(uint bits) {
    bits = (bits << 16u) | (bits >> 16u);

    bits =
        ((bits & 0x55555555u) << 1u) |
        ((bits & 0xAAAAAAAAu) >> 1u);

    bits =
        ((bits & 0x33333333u) << 2u) |
        ((bits & 0xCCCCCCCCu) >> 2u);

    bits =
        ((bits & 0x0F0F0F0Fu) << 4u) |
        ((bits & 0xF0F0F0F0u) >> 4u);

    bits =
        ((bits & 0x00FF00FFu) << 8u) |
        ((bits & 0xFF00FF00u) >> 8u);

    return float(bits) * 2.3283064365386963e-10;
}

vec2 hammersley(uint i, uint count) {
    return vec2(
        float(i) / float(count),
        radicalInverse(i)
    );
}

// ==================================================
// LOCAL TANGENT BASIS
// ==================================================

mat3 tangentBasis(vec3 N) {
    vec3 up = abs(N.z) < 0.999
        ? vec3(0.0, 0.0, 1.0)
        : vec3(1.0, 0.0, 0.0);

    vec3 T = normalize(cross(up, N));
    vec3 B = cross(N, T);

    return mat3(T, B, N);
}

// ==================================================
// PASS 2: DIFFUSE IRRADIANCE CONVOLUTION
// ==================================================

vec3 diffuseIrradiance(vec3 N) {
    mat3 basis = tangentBasis(N);

    vec3 total = vec3(0.0);

    for (uint i = 0u; i < DIFFUSE_SAMPLES; ++i) {
        vec2 Xi = hammersley(i, DIFFUSE_SAMPLES);

        // Cosine-weighted hemisphere sampling.
        float phi = 2.0 * PI * Xi.x;

        float sinTheta = sqrt(Xi.y);
        float cosTheta = sqrt(1.0 - Xi.y);

        vec3 localDirection = vec3(
            cos(phi) * sinTheta,
            sin(phi) * sinTheta,
            cosTheta
        );

        vec3 L = normalize(basis * localDirection);

        total += textureLod(
            uEnvironment,
            L,
            2.0
        ).rgb;
    }

    // Stores irradiance divided by PI:
    // the diffuse Lambertian factor is already included.
    return total / float(DIFFUSE_SAMPLES);
}

// ==================================================
// GGX IMPORTANCE SAMPLING
// ==================================================

vec3 importanceSampleGGX(
    vec2 Xi,
    vec3 N,
    float roughness
) {
    float alpha = roughness * roughness;
    float alpha2 = alpha * alpha;

    float phi = 2.0 * PI * Xi.x;

    float cosTheta = sqrt(
        (1.0 - Xi.y) /
        max(
            1.0 + (alpha2 - 1.0) * Xi.y,
            0.000001
        )
    );

    float sinTheta = sqrt(
        max(1.0 - cosTheta * cosTheta, 0.0)
    );

    vec3 H = vec3(
        cos(phi) * sinTheta,
        sin(phi) * sinTheta,
        cosTheta
    );

    return normalize(tangentBasis(N) * H);
}

float distributionGGX(float NdotH, float roughness) {
    float a = roughness * roughness;
    float a2 = a * a;

    float denominator =
        NdotH * NdotH * (a2 - 1.0) + 1.0;

    return a2 /
        max(
            PI * denominator * denominator,
            0.00000001
        );
}

// ==================================================
// PASS 3: SPECULAR ENVIRONMENT PREFILTERING
// ==================================================

vec3 prefilterEnvironment(vec3 R, float roughness) {
    if (roughness < 0.0001) {
        return textureLod(
            uEnvironment,
            R,
            0.0
        ).rgb;
    }

    vec3 N = R;
    vec3 V = R;

    vec3 color = vec3(0.0);
    float totalWeight = 0.0;

    float texelSolidAngle =
        4.0 * PI /
        (
            6.0 *
            uEnvironmentResolution *
            uEnvironmentResolution
        );

    for (uint i = 0u; i < SPECULAR_SAMPLES; ++i) {
        vec2 Xi = hammersley(i, SPECULAR_SAMPLES);

        vec3 H = importanceSampleGGX(
            Xi,
            N,
            roughness
        );

        vec3 L = normalize(
            2.0 * dot(V, H) * H - V
        );

        float NdotL = max(dot(N, L), 0.0);

        if (NdotL > 0.0) {
            float NdotH = max(dot(N, H), 0.0);
            float VdotH = max(dot(V, H), 0.0);

            float D = distributionGGX(
                NdotH,
                roughness
            );

            float pdf =
                D * NdotH /
                max(4.0 * VdotH, 0.000001);

            float sampleSolidAngle =
                1.0 /
                (
                    float(SPECULAR_SAMPLES) *
                    max(pdf, 0.000001)
                );

            float mipLevel = max(
                0.5 * log2(
                    sampleSolidAngle / texelSolidAngle
                ),
                0.0
            );

            color += textureLod(
                uEnvironment,
                L,
                mipLevel
            ).rgb * NdotL;

            totalWeight += NdotL;
        }
    }

    return color / max(totalWeight, 0.000001);
}

// ==================================================
// IBL GEOMETRY TERM
// ==================================================

float geometryIBL(float NdotX, float roughness) {
    float k = roughness * roughness * 0.5;

    return NdotX /
        max(
            NdotX * (1.0 - k) + k,
            0.000001
        );
}

// ==================================================
// PASS 4: BRDF INTEGRATION
// ==================================================

vec2 integrateBRDF(float NdotV, float roughness) {
    NdotV = clamp(NdotV, 0.0001, 1.0);
    roughness = clamp(roughness, 0.001, 1.0);

    vec3 N = vec3(0.0, 0.0, 1.0);

    vec3 V = vec3(
        sqrt(max(1.0 - NdotV * NdotV, 0.0)),
        0.0,
        NdotV
    );

    float A = 0.0;
    float B = 0.0;

    for (uint i = 0u; i < BRDF_SAMPLES; ++i) {
        vec2 Xi = hammersley(i, BRDF_SAMPLES);

        vec3 H = importanceSampleGGX(
            Xi,
            N,
            roughness
        );

        vec3 L = normalize(
            2.0 * dot(V, H) * H - V
        );

        float NdotL = max(L.z, 0.0);
        float NdotH = max(H.z, 0.0);
        float VdotH = max(dot(V, H), 0.0);

        if (NdotL > 0.0) {
            float G =
                geometryIBL(NdotV, roughness) *
                geometryIBL(NdotL, roughness);

            float visibility =
                G * VdotH /
                max(NdotH * NdotV, 0.000001);

            float fresnel =
                pow(1.0 - VdotH, 5.0);

            A += (1.0 - fresnel) * visibility;
            B += fresnel * visibility;
        }
    }

    return vec2(A, B) / float(BRDF_SAMPLES);
}

// ==================================================
// SELECT PREPROCESSING PASS
// ==================================================

void main() {
    if (uPass == 3) {
        vec2 result = integrateBRDF(UV.x, UV.y);

        FragColor = vec4(result, 0.0, 1.0);
        return;
    }

    vec3 direction = faceDirection(uFace, UV);

    if (uPass == 0) {
        FragColor = vec4(
            sampleHDR(direction),
            1.0
        );

    } else if (uPass == 1) {
        FragColor = vec4(
            diffuseIrradiance(direction),
            1.0
        );

    } else {
        FragColor = vec4(
            prefilterEnvironment(
                direction,
                uRoughness
            ),
            1.0
        );
    }
}

#elif defined(ND_SKYBOX_FRAG)

// =====================================
// COMPONENT: skybox.frag
// =====================================
#line 2

in vec2 UV;

out vec4 FragColor;

uniform samplerCube uSkybox;

uniform mat4 uInverseView;
uniform mat4 uInverseProjection;

uniform float uExposure;

vec3 toneMapACES(vec3 color) {
    return clamp(
        (color * (2.51 * color + 0.03)) /
        (color * (2.43 * color + 0.59) + 0.14),
        0.0,
        1.0
    );
}

vec3 linearToSRGB(vec3 color) {
    color = max(color, vec3(0.0));

    vec3 low = color * 12.92;

    vec3 high =
        1.055 * pow(color, vec3(1.0 / 2.4)) -
        0.055;

    return mix(
        high,
        low,
        lessThanEqual(
            color,
            vec3(0.0031308)
        )
    );
}

void main() {
    vec2 ndc = UV * 2.0 - 1.0;

    vec4 viewPosition =
        uInverseProjection *
        vec4(ndc, 1.0, 1.0);

    vec3 viewDirection =
        normalize(viewPosition.xyz);

    // Use only camera rotation, not translation.
    vec3 worldDirection = normalize(
        mat3(uInverseView) * viewDirection
    );

    vec3 color = textureLod(
        uSkybox,
        worldDirection,
        0.0
    ).rgb;

    color = toneMapACES(color * uExposure);
    color = linearToSRGB(color);

    FragColor = vec4(color, 1.0);
}

#else
#error Missing or invalid NeonDrive shader variant
#endif
