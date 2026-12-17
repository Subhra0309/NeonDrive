#pragma once

// =====================================
// NEONDRIVE MODULE: Environment.hpp
// =====================================


// =====================================
// COMPONENT: Texture.hpp
// =====================================


#include <glad/gl.h>
#include <string>

class Texture {
public:
    // Image file: sRGB by default.
    explicit Texture(
        const std::string& filePath,
        bool srgb = true
    );

    // Embedded image: linear by default.
    Texture(
        int imageWidth,
        int imageHeight,
        const unsigned char* pixels,
        bool srgb = false
    );

    ~Texture();

    Texture(const Texture&) = delete;
    Texture& operator=(const Texture&) = delete;

    void bind(unsigned int slot = 0) const;

    GLuint getID() const;

    int getWidth() const;
    int getHeight() const;

private:
    GLuint textureID = 0;

    int width = 0;
    int height = 0;

    void upload(
        const unsigned char* pixels,
        bool srgb
    );
};


// =====================================
// COMPONENT: DiffuseLighting.hpp
// =====================================


#include <glm/glm.hpp>
#include <array>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <iostream>
#include <vector>

namespace DiffuseLighting {

constexpr double PI = 3.14159265358979323846;

using Coefficients = std::array<glm::dvec3, 9>;

struct Projection {
    Coefficients coefficients{};
    double meanLuminance = 0.0;
    double peakLuminance = 0.0;
};

// ==================================================
// REAL SPHERICAL HARMONIC BASIS
// ==================================================

inline std::array<double, 9> basis(
    const glm::dvec3& direction
) {
    double x = direction.x;
    double y = direction.y;
    double z = direction.z;

    return {
        0.2820947918,

        0.4886025119 * x,
        0.4886025119 * y,
        0.4886025119 * z,

        1.0925484306 * x * y,
        1.0925484306 * y * z,
        1.0925484306 * z * x,

        0.3153915653 * (3.0 * y * y - 1.0),
        0.5462742153 * (x * x - z * z)
    };
}

inline double luminance(const glm::dvec3& color) {
    return glm::dot(
        color,
        glm::dvec3(0.2126, 0.7152, 0.0722)
    );
}

// ==================================================
// PROJECT ENVIRONMENT INTO SH COEFFICIENTS
// ==================================================

template<typename Sampler>
Projection project(int width, int height, Sampler sample) {
    if (width <= 0 || height <= 0) {
        throw std::runtime_error("Invalid HDR dimensions");
    }

    Projection result;

    for (auto& coefficient : result.coefficients) {
        coefficient = glm::dvec3(0.0);
    }

    double longitudeStep = 2.0 * PI / width;
    double totalSolidAngle = 0.0;
    double totalLuminance = 0.0;

    for (int y = 0; y < height; ++y) {
        double theta0 = PI * y / height;
        double theta1 = PI * (y + 1) / height;
        double theta = (theta0 + theta1) * 0.5;

        // Exact solid angle of one equirectangular texel.
        double solidAngle =
            longitudeStep *
            (std::cos(theta0) - std::cos(theta1));

        double sinTheta = std::sin(theta);
        double cosTheta = std::cos(theta);

        for (int x = 0; x < width; ++x) {
            double phi =
                (x + 0.5) * longitudeStep - PI;

            glm::dvec3 direction(
                sinTheta * std::cos(phi),
                cosTheta,
                sinTheta * std::sin(phi)
            );

            glm::dvec3 radiance = sample(x, y, direction);

            auto Y = basis(direction);

            for (int i = 0; i < 9; ++i) {
                result.coefficients[i] +=
                    radiance * (Y[i] * solidAngle);
            }

            double L = luminance(radiance);

            totalLuminance += L * solidAngle;
            totalSolidAngle += solidAngle;

            result.peakLuminance =
                std::max(result.peakLuminance, L);
        }
    }

    result.meanLuminance =
        totalLuminance / totalSolidAngle;

    return result;
}

// ==================================================
// APPLY NORMALIZED LAMBERTIAN CONVOLUTION
// ==================================================

inline glm::dvec3 evaluate(
    const Coefficients& coefficients,
    const glm::dvec3& normal
) {
    constexpr double factors[9] = {
        1.0,

        2.0 / 3.0,
        2.0 / 3.0,
        2.0 / 3.0,

        0.25,
        0.25,
        0.25,
        0.25,
        0.25
    };

    auto Y = basis(glm::normalize(normal));

    glm::dvec3 result(0.0);

    for (int i = 0; i < 9; ++i) {
        result += coefficients[i] * (Y[i] * factors[i]);
    }

    return result;
}

// ==================================================
// CUBEMAP FACE DIRECTION
// Matches the OpenGL environment cubemap orientation.
// ==================================================

inline glm::dvec3 faceDirection(
    int face,
    int x,
    int y,
    int size
) {
    double u = 2.0 * (x + 0.5) / size - 1.0;
    double v = 2.0 * (y + 0.5) / size - 1.0;

    glm::dvec3 direction;

    switch (face) {
        case 0: direction = { 1.0, -v, -u}; break;
        case 1: direction = {-1.0, -v,  u}; break;
        case 2: direction = {   u, 1.0,  v}; break;
        case 3: direction = {   u,-1.0, -v}; break;
        case 4: direction = {   u,  -v, 1.0}; break;
        case 5: direction = {  -u,  -v,-1.0}; break;

        default:
            throw std::runtime_error("Invalid cubemap face");
    }

    return glm::normalize(direction);
}

// ==================================================
// GENERATE ONE IRRADIANCE CUBEMAP FACE
// ==================================================

inline std::vector<float> createFace(
    const Coefficients& coefficients,
    int face,
    int size
) {
    std::vector<float> pixels(
        static_cast<std::size_t>(size) * size * 4
    );

    for (int y = 0; y < size; ++y) {
        for (int x = 0; x < size; ++x) {
            glm::dvec3 direction =
                faceDirection(face, x, y, size);

            glm::dvec3 color =
                evaluate(coefficients, direction);

            // Low-order SH can produce small negative
            // values around high-contrast light sources.
            color = glm::clamp(
                color,
                glm::dvec3(0.0),
                glm::dvec3(65000.0)
            );

            std::size_t offset =
                (static_cast<std::size_t>(y) * size + x) * 4;

            pixels[offset + 0] = static_cast<float>(color.r);
            pixels[offset + 1] = static_cast<float>(color.g);
            pixels[offset + 2] = static_cast<float>(color.b);
            pixels[offset + 3] = 1.0f;
        }
    }

    return pixels;
}

// ==================================================
// CONTROLLED NUMERICAL VALIDATION
// ==================================================

inline double maxComponent(const glm::dvec3& v) {
    return std::max({v.x, v.y, v.z});
}

inline Coefficients validate() {
    constexpr int WIDTH = 128;
    constexpr int HEIGHT = 64;

    const glm::dvec3 constantColor(0.4, 0.7, 1.1);

    auto constant = project(
        WIDTH,
        HEIGHT,
        [&](int, int, const glm::dvec3&) {
            return constantColor;
        }
    );

    auto directional = project(
        WIDTH,
        HEIGHT,
        [](int, int, const glm::dvec3& direction) {
            return glm::dvec3(1.0 + 0.5 * direction.y);
        }
    );

    double constantError = 0.0;
    double directionalError = 0.0;

    for (int face = 0; face < 6; ++face) {
        for (int y = 0; y < 32; ++y) {
            for (int x = 0; x < 32; ++x) {
                glm::dvec3 N =
                    faceDirection(face, x, y, 32);

                glm::dvec3 constantActual =
                    evaluate(constant.coefficients, N);

                glm::dvec3 directionalActual =
                    evaluate(directional.coefficients, N);

                glm::dvec3 directionalExpected(
                    1.0 + N.y / 3.0
                );

                constantError = std::max(
                    constantError,
                    maxComponent(glm::abs(
                        constantActual - constantColor
                    ))
                );

                directionalError = std::max(
                    directionalError,
                    maxComponent(glm::abs(
                        directionalActual - directionalExpected
                    ))
                );
            }
        }
    }

    std::cout
        << "Constant illumination max error: "
        << constantError << '\n'
        << "Directional illumination max error: "
        << directionalError << '\n';

    if (constantError > 0.002 ||
        directionalError > 0.002) {
        throw std::runtime_error(
            "Diffuse SH numerical validation failed"
        );
    }

    std::cout << "Diffuse SH numerical tests: PASSED\n";

    return constant.coefficients;
}

} // namespace DiffuseLighting


// =====================================
// COMPONENT: Environment.hpp
// =====================================


#include <glad/gl.h>
#include <glm/glm.hpp>
#include <string>

#include "Rendering.hpp"

class Environment {
public:
    Environment(
        const std::string& hdrPath,
        const std::string& shaderDirectory
    );

    ~Environment();

    Environment(const Environment&) = delete;
    Environment& operator=(const Environment&) = delete;

    void bind() const;

    void drawSkybox(
        const glm::mat4& view,
        const glm::mat4& projection,
        float exposure
    ) const;

    float getMaxReflectionLOD() const;

private:
    static constexpr int ENV_SIZE = 512;
    static constexpr int ENV_LEVELS = 10;
    static constexpr int IRRADIANCE_SIZE = 32;
    static constexpr int PREFILTER_SIZE = 128;
    static constexpr int PREFILTER_LEVELS = 5;
    static constexpr int BRDF_SIZE = 256;

    GLuint environmentMap = 0;
    GLuint irradianceMap = 0;
    GLuint prefilterMap = 0;
    GLuint brdfLUT = 0;
    GLuint fullscreenVAO = 0;

    Shader skyboxShader;

    void generate(
        const std::string& hdrPath,
        const std::string& shaderDirectory
    );

    void release();
};


// =====================================
// COMPONENT: GLBNightSky.hpp
// =====================================


#include "Rendering.hpp"
// Integrated dependency: Texture.hpp

#include <memory>
#include <string>

namespace NeonSky {

class GLBNightSky {

    Shader shader_;

    std::unique_ptr<Texture> texture_;

    glm::vec3 factor_{1.0f};

    GLuint vao_=0;
    GLuint vbo_=0;
    GLuint ebo_=0;

    GLsizei count_=0;

public:

    GLBNightSky(
        const std::string& path,
        const std::string& shaders
    );

    ~GLBNightSky();

    GLBNightSky(const GLBNightSky&)=delete;

    GLBNightSky& operator=(
        const GLBNightSky&
    )=delete;

    void draw(

        const glm::mat4& view,

        const glm::mat4& projection,

        float exposure

    )const;
};

}
