#include "Environment.hpp"


#include <stb_image.h>
#include <glm/gtc/matrix_inverse.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

namespace {

// Initial studio-environment calibration.
// Not a physical luminance measurement in cd/m².
constexpr double MAX_MEAN_LUMINANCE = 0.45;

struct HDRData {
    int width = 0;
    int height = 0;

    std::vector<float> pixels;

    DiffuseLighting::Coefficients coefficients;
};

// ==================================================
// OPENGL VALIDATION
// ==================================================

void checkGLError(const std::string& stage) {
    GLenum error = glGetError();

    if (error != GL_NO_ERROR) {
        throw std::runtime_error(
            stage + ": OpenGL error " + std::to_string(error)
        );
    }
}

void checkFramebuffer() {
    GLenum status = glCheckFramebufferStatus(GL_FRAMEBUFFER);

    if (status != GL_FRAMEBUFFER_COMPLETE) {
        throw std::runtime_error(
            "IBL framebuffer incomplete: " +
            std::to_string(status)
        );
    }
}

void restoreCapability(GLenum capability, GLboolean enabled) {
    if (enabled)
        glEnable(capability);
    else
        glDisable(capability);
}

// ==================================================
// LOAD AND CALIBRATE HDR RADIANCE
// ==================================================

HDRData loadHDR(const std::string& path) {
    if (!stbi_is_hdr(path.c_str())) {
        throw std::runtime_error(
            "Missing or invalid Radiance HDR: " + path
        );
    }

    HDRData data;

    int channels = 0;

    stbi_set_flip_vertically_on_load(false);

    float* raw = stbi_loadf(
        path.c_str(),
        &data.width,
        &data.height,
        &channels,
        3
    );

    std::unique_ptr<
        float,
        decltype(&stbi_image_free)
    > image(raw, stbi_image_free);

    if (!raw || data.width <= 0 || data.height <= 0) {
        throw std::runtime_error(
            "Could not load HDR image: " + path
        );
    }

    std::size_t count =
        static_cast<std::size_t>(data.width) *
        data.height * 3;

    data.pixels.resize(count);

    std::size_t invalidValues = 0;
    std::size_t clippedValues = 0;

    // Protect the half-float texture storage.
    for (std::size_t i = 0; i < count; ++i) {
        float value = raw[i];

        if (!std::isfinite(value) || value < 0.0f) {
            value = 0.0f;
            ++invalidValues;
        }

        if (value > 65000.0f) {
            value = 65000.0f;
            ++clippedValues;
        }

        data.pixels[i] = value;
    }

    auto projection = DiffuseLighting::project(
        data.width,
        data.height,
        [&](int x, int y, const glm::dvec3&) {
            std::size_t offset =
                (static_cast<std::size_t>(y) *
                 data.width + x) * 3;

            return glm::dvec3(
                data.pixels[offset + 0],
                data.pixels[offset + 1],
                data.pixels[offset + 2]
            );
        }
    );

    double scale = 1.0;

    // Do not force dark environments to become brighter.
    if (projection.meanLuminance > MAX_MEAN_LUMINANCE) {
        scale =
            MAX_MEAN_LUMINANCE /
            projection.meanLuminance;
    }

    // Apply one radiance scale consistently.
    for (auto& value : data.pixels) {
        value = static_cast<float>(value * scale);
    }

    data.coefficients = projection.coefficients;

    for (auto& coefficient : data.coefficients) {
        coefficient *= scale;
    }

    std::cout
        << "\n========================================\n"
        << "         HDR RADIANCE REPORT\n"
        << "========================================\n"
        << "HDR dimensions: "
        << data.width << " x " << data.height << '\n'
        << "Invalid radiance values: "
        << invalidValues << '\n'
        << "Clipped radiance values: "
        << clippedValues << '\n'
        << "Original mean luminance: "
        << projection.meanLuminance << '\n'
        << "Original peak luminance: "
        << projection.peakLuminance << '\n'
        << "Environment radiance scale: "
        << scale << '\n'
        << "Calibrated mean luminance: "
        << projection.meanLuminance * scale << '\n'
        << "========================================\n";

    return data;
}

// ==================================================
// CREATE HDR TEXTURE
// ==================================================

GLuint createHDRTexture(const HDRData& hdr) {
    GLuint texture = 0;

    glGenTextures(1, &texture);
    glBindTexture(GL_TEXTURE_2D, texture);

    glTexImage2D(
        GL_TEXTURE_2D,
        0,
        GL_RGBA16F,
        hdr.width,
        hdr.height,
        0,
        GL_RGB,
        GL_FLOAT,
        hdr.pixels.data()
    );

    glTexParameteri(
        GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT
    );

    glTexParameteri(
        GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE
    );

    glTexParameteri(
        GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR
    );

    glTexParameteri(
        GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR
    );

    return texture;
}

// ==================================================
// CREATE FLOATING-POINT CUBEMAP
// ==================================================

GLuint createCubemap(int size, int levels) {
    GLuint texture = 0;

    glGenTextures(1, &texture);
    glBindTexture(GL_TEXTURE_CUBE_MAP, texture);

    for (int mip = 0; mip < levels; ++mip) {
        int dimension = std::max(1, size >> mip);

        for (int face = 0; face < 6; ++face) {
            glTexImage2D(
                GL_TEXTURE_CUBE_MAP_POSITIVE_X + face,
                mip,
                GL_RGBA16F,
                dimension,
                dimension,
                0,
                GL_RGBA,
                GL_FLOAT,
                nullptr
            );
        }
    }

    glTexParameteri(
        GL_TEXTURE_CUBE_MAP,
        GL_TEXTURE_WRAP_S,
        GL_CLAMP_TO_EDGE
    );

    glTexParameteri(
        GL_TEXTURE_CUBE_MAP,
        GL_TEXTURE_WRAP_T,
        GL_CLAMP_TO_EDGE
    );

    glTexParameteri(
        GL_TEXTURE_CUBE_MAP,
        GL_TEXTURE_WRAP_R,
        GL_CLAMP_TO_EDGE
    );

    glTexParameteri(
        GL_TEXTURE_CUBE_MAP,
        GL_TEXTURE_MIN_FILTER,
        levels > 1 ? GL_LINEAR_MIPMAP_LINEAR : GL_LINEAR
    );

    glTexParameteri(
        GL_TEXTURE_CUBE_MAP,
        GL_TEXTURE_MAG_FILTER,
        GL_LINEAR
    );

    glTexParameteri(
        GL_TEXTURE_CUBE_MAP,
        GL_TEXTURE_BASE_LEVEL,
        0
    );

    glTexParameteri(
        GL_TEXTURE_CUBE_MAP,
        GL_TEXTURE_MAX_LEVEL,
        levels - 1
    );

    return texture;
}

// ==================================================
// CREATE BRDF LOOKUP TEXTURE
// ==================================================

GLuint createBRDFTexture(int size) {
    GLuint texture = 0;

    glGenTextures(1, &texture);
    glBindTexture(GL_TEXTURE_2D, texture);

    glTexImage2D(
        GL_TEXTURE_2D,
        0,
        GL_RG16F,
        size,
        size,
        0,
        GL_RG,
        GL_FLOAT,
        nullptr
    );

    glTexParameteri(
        GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE
    );

    glTexParameteri(
        GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE
    );

    glTexParameteri(
        GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR
    );

    glTexParameteri(
        GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR
    );

    return texture;
}

// ==================================================
// UPLOAD AND VERIFY CPU-GENERATED IRRADIANCE
// ==================================================

void uploadIrradiance(
    GLuint texture,
    int size,
    const DiffuseLighting::Coefficients& coefficients,
    const std::string& label
) {
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_CUBE_MAP, texture);

    double maxRelativeError = 0.0;
    double minValue = 65000.0;
    double maxValue = 0.0;

    for (int face = 0; face < 6; ++face) {
        auto pixels =
            DiffuseLighting::createFace(
                coefficients, face, size
            );

        GLenum target =
            GL_TEXTURE_CUBE_MAP_POSITIVE_X + face;

        glTexSubImage2D(
            target,
            0,
            0, 0,
            size, size,
            GL_RGBA,
            GL_FLOAT,
            pixels.data()
        );

        // Read the uploaded floating-point values back.
        std::vector<float> readback(pixels.size());

        glGetTexImage(
            target,
            0,
            GL_RGBA,
            GL_FLOAT,
            readback.data()
        );

        checkGLError("Irradiance upload/readback");

        for (std::size_t i = 0; i < pixels.size(); ++i) {
            double expected = pixels[i];
            double actual = readback[i];

            if (!std::isfinite(actual)) {
                throw std::runtime_error(
                    "Non-finite irradiance texture value"
                );
            }

            double relativeError =
                std::abs(actual - expected) /
                std::max(1.0, std::abs(expected));

            maxRelativeError = std::max(
                maxRelativeError,
                relativeError
            );

            // Exclude alpha from the radiance report.
            if (i % 4 != 3) {
                minValue = std::min(minValue, actual);
                maxValue = std::max(maxValue, actual);
            }
        }
    }

    if (maxRelativeError > 0.002) {
        throw std::runtime_error(
            label + ": GPU irradiance validation failed"
        );
    }

    std::cout
        << label << ": PASSED\n"
        << "  Maximum scaled readback error: "
        << maxRelativeError << '\n'
        << "  Irradiance RGB range: "
        << minValue << " to " << maxValue << '\n';
}

// ==================================================
// VALIDATE BRDF LUT VALUES
// ==================================================

void validateBRDF(GLuint texture, int size) {
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, texture);

    std::vector<float> values(
        static_cast<std::size_t>(size) * size * 2
    );

    glGetTexImage(
        GL_TEXTURE_2D,
        0,
        GL_RG,
        GL_FLOAT,
        values.data()
    );

    checkGLError("BRDF LUT readback");

    double minimum = 1.0;
    double maximum = 0.0;

    for (float value : values) {
        if (!std::isfinite(value) ||
            value < -0.001f ||
            value > 1.05f) {
            throw std::runtime_error(
                "Invalid BRDF integration value"
            );
        }

        minimum = std::min(minimum, static_cast<double>(value));
        maximum = std::max(maximum, static_cast<double>(value));
    }

    if (maximum < 0.01) {
        throw std::runtime_error("BRDF LUT is unexpectedly empty");
    }

    std::cout
        << "BRDF LUT validation: PASSED\n"
        << "  Value range: "
        << minimum << " to " << maximum << '\n';
}

} // namespace

// ==================================================
// ENVIRONMENT LIFETIME
// ==================================================

Environment::Environment(
    const std::string& hdrPath,
    const std::string& shaderDirectory
) : skyboxShader(
    shaderDirectory + "/Environment.vert#ND_FULLSCREEN_VERT",
    shaderDirectory + "/Environment.frag#ND_SKYBOX_FRAG"
) {
    try {
        generate(hdrPath, shaderDirectory);
    } catch (...) {
        release();
        throw;
    }
}

Environment::~Environment() {
    release();
}

void Environment::release() {
    glDeleteTextures(1, &environmentMap);
    glDeleteTextures(1, &irradianceMap);
    glDeleteTextures(1, &prefilterMap);
    glDeleteTextures(1, &brdfLUT);

    glDeleteVertexArrays(1, &fullscreenVAO);

    environmentMap = 0;
    irradianceMap = 0;
    prefilterMap = 0;
    brdfLUT = 0;
    fullscreenVAO = 0;
}

// ==================================================
// GENERATE ENVIRONMENT LIGHTING
// ==================================================

void Environment::generate(
    const std::string& hdrPath,
    const std::string& shaderDirectory
) {
    GLint oldViewport[4];
    GLint oldDrawFBO = 0;
    GLint oldReadFBO = 0;
    GLint oldProgram = 0;
    GLint oldVAO = 0;
    GLint oldActiveTexture = 0;

    glGetIntegerv(GL_VIEWPORT, oldViewport);
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &oldDrawFBO);
    glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &oldReadFBO);
    glGetIntegerv(GL_CURRENT_PROGRAM, &oldProgram);
    glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &oldVAO);
    glGetIntegerv(GL_ACTIVE_TEXTURE, &oldActiveTexture);

    GLint oldTexture0 = 0;
    GLint oldCube0 = 0;
    GLint oldCube1 = 0;

    glActiveTexture(GL_TEXTURE0);
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &oldTexture0);
    glGetIntegerv(GL_TEXTURE_BINDING_CUBE_MAP, &oldCube0);

    glActiveTexture(GL_TEXTURE1);
    glGetIntegerv(GL_TEXTURE_BINDING_CUBE_MAP, &oldCube1);

    glActiveTexture(GL_TEXTURE0);

    GLboolean depthEnabled = glIsEnabled(GL_DEPTH_TEST);
    GLboolean cullEnabled = glIsEnabled(GL_CULL_FACE);
    GLboolean blendEnabled = glIsEnabled(GL_BLEND);
    GLboolean scissorEnabled = glIsEnabled(GL_SCISSOR_TEST);

    GLuint hdrTexture = 0;
    GLuint dummyCube = 0;
    GLuint captureFBO = 0;

    auto cleanup = [&]() {
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, oldDrawFBO);
        glBindFramebuffer(GL_READ_FRAMEBUFFER, oldReadFBO);

        glDeleteFramebuffers(1, &captureFBO);
        glDeleteTextures(1, &hdrTexture);
        glDeleteTextures(1, &dummyCube);

        glViewport(
            oldViewport[0],
            oldViewport[1],
            oldViewport[2],
            oldViewport[3]
        );

        glUseProgram(oldProgram);
        glBindVertexArray(oldVAO);

        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, oldTexture0);
        glBindTexture(GL_TEXTURE_CUBE_MAP, oldCube0);

        glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_CUBE_MAP, oldCube1);

        glActiveTexture(oldActiveTexture);

        restoreCapability(GL_DEPTH_TEST, depthEnabled);
        restoreCapability(GL_CULL_FACE, cullEnabled);
        restoreCapability(GL_BLEND, blendEnabled);
        restoreCapability(GL_SCISSOR_TEST, scissorEnabled);
    };

    try {
        Shader bakeShader(
            shaderDirectory + "/Environment.vert#ND_FULLSCREEN_VERT",
            shaderDirectory + "/Environment.frag#ND_IBL_BAKE_FRAG"
        );

        std::cout
            << "\nValidating diffuse environment lighting...\n";

        // Test the mathematical implementation.
        auto constantCoefficients =
            DiffuseLighting::validate();

        // Measure and calibrate actual HDR radiance.
        HDRData hdr = loadHDR(hdrPath);

        glActiveTexture(GL_TEXTURE0);

        hdrTexture = createHDRTexture(hdr);

        environmentMap =
            createCubemap(ENV_SIZE, ENV_LEVELS);

        irradianceMap =
            createCubemap(IRRADIANCE_SIZE, 1);

        prefilterMap =
            createCubemap(
                PREFILTER_SIZE, PREFILTER_LEVELS
            );

        brdfLUT = createBRDFTexture(BRDF_SIZE);

        // First upload the controlled test environment.
        uploadIrradiance(
            irradianceMap,
            IRRADIANCE_SIZE,
            constantCoefficients,
            "Constant irradiance GPU upload test"
        );

        // Replace the test with the actual environment.
        uploadIrradiance(
            irradianceMap,
            IRRADIANCE_SIZE,
            hdr.coefficients,
            "Calibrated diffuse irradiance"
        );

        // Temporary complete cube for conversion.
        dummyCube = createCubemap(1, 1);

        const float white[] = {
            1.0f, 1.0f, 1.0f, 1.0f
        };

        for (int face = 0; face < 6; ++face) {
            glTexSubImage2D(
                GL_TEXTURE_CUBE_MAP_POSITIVE_X + face,
                0,
                0, 0,
                1, 1,
                GL_RGBA,
                GL_FLOAT,
                white
            );
        }

        glGenVertexArrays(1, &fullscreenVAO);
        glBindVertexArray(fullscreenVAO);

        glGenFramebuffers(1, &captureFBO);
        glBindFramebuffer(GL_FRAMEBUFFER, captureFBO);
        glDrawBuffer(GL_COLOR_ATTACHMENT0);

        glDisable(GL_DEPTH_TEST);
        glDisable(GL_CULL_FACE);
        glDisable(GL_BLEND);
        glDisable(GL_SCISSOR_TEST);

        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, hdrTexture);

        glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_CUBE_MAP, dummyCube);

        bakeShader.use();

        bakeShader.setInt("uEquirectangular", 0);
        bakeShader.setInt("uEnvironment", 1);

        bakeShader.setFloat(
            "uEnvironmentResolution",
            static_cast<float>(ENV_SIZE)
        );

        bakeShader.setFloat("uRoughness", 0.0f);

        auto renderFaces = [&](
            GLuint texture,
            int size,
            int mip
        ) {
            glViewport(0, 0, size, size);

            for (int face = 0; face < 6; ++face) {
                bakeShader.setInt("uFace", face);

                glFramebufferTexture2D(
                    GL_FRAMEBUFFER,
                    GL_COLOR_ATTACHMENT0,
                    GL_TEXTURE_CUBE_MAP_POSITIVE_X + face,
                    texture,
                    mip
                );

                checkFramebuffer();

                glDrawArrays(GL_TRIANGLES, 0, 3);
            }
        };

        // ==============================================
        // PASS 1: ENVIRONMENT CUBEMAP
        // ==============================================

        bakeShader.setInt("uPass", 0);

        renderFaces(environmentMap, ENV_SIZE, 0);

        glFramebufferTexture2D(
            GL_FRAMEBUFFER,
            GL_COLOR_ATTACHMENT0,
            GL_TEXTURE_2D,
            0,
            0
        );

        glActiveTexture(GL_TEXTURE1);
        glBindTexture(
            GL_TEXTURE_CUBE_MAP,
            environmentMap
        );

        glGenerateMipmap(GL_TEXTURE_CUBE_MAP);

        checkGLError("Environment cubemap");

        std::cout
            << "[1/4] Environment cubemap generated.\n"
            << "[2/4] SH diffuse irradiance generated and verified.\n";

        // The old GPU diffuse pass is intentionally
        // bypassed. The CPU-generated map is already ready.

        // ==============================================
        // PASS 3: GGX SPECULAR PREFILTER
        // ==============================================

        bakeShader.setInt("uPass", 2);

        for (int mip = 0;
             mip < PREFILTER_LEVELS;
             ++mip) {

            int size =
                std::max(1, PREFILTER_SIZE >> mip);

            float roughness =
                static_cast<float>(mip) /
                static_cast<float>(PREFILTER_LEVELS - 1);

            bakeShader.setFloat(
                "uRoughness",
                roughness
            );

            renderFaces(prefilterMap, size, mip);
        }

        checkGLError("Specular prefilter");

        std::cout
            << "[3/4] Specular prefilter generated.\n";

        // ==============================================
        // PASS 4: BRDF INTEGRATION
        // ==============================================

        bakeShader.setInt("uPass", 3);

        glViewport(0, 0, BRDF_SIZE, BRDF_SIZE);

        glFramebufferTexture2D(
            GL_FRAMEBUFFER,
            GL_COLOR_ATTACHMENT0,
            GL_TEXTURE_2D,
            brdfLUT,
            0
        );

        checkFramebuffer();

        glDrawArrays(GL_TRIANGLES, 0, 3);

        glFinish();

        checkGLError("BRDF integration");

        // Detach before reading the generated texture.
        glFramebufferTexture2D(
            GL_FRAMEBUFFER,
            GL_COLOR_ATTACHMENT0,
            GL_TEXTURE_2D,
            0,
            0
        );

        validateBRDF(brdfLUT, BRDF_SIZE);

        std::cout
            << "[4/4] BRDF integration LUT generated and verified.\n";

        cleanup();

        std::cout
            << "Corrected IBL environment initialized successfully.\n";

    } catch (...) {
        cleanup();
        throw;
    }
}

// ==================================================
// BIND ENVIRONMENT TEXTURES
// ==================================================

void Environment::bind() const {
    glActiveTexture(GL_TEXTURE3);
    glBindTexture(GL_TEXTURE_CUBE_MAP, irradianceMap);

    glActiveTexture(GL_TEXTURE4);
    glBindTexture(GL_TEXTURE_CUBE_MAP, prefilterMap);

    glActiveTexture(GL_TEXTURE5);
    glBindTexture(GL_TEXTURE_2D, brdfLUT);

    glActiveTexture(GL_TEXTURE0);
}

float Environment::getMaxReflectionLOD() const {
    return static_cast<float>(PREFILTER_LEVELS - 1);
}

// ==================================================
// RENDER SKYBOX
// ==================================================

void Environment::drawSkybox(
    const glm::mat4& view,
    const glm::mat4& projection,
    float exposure
) const {
    GLboolean oldDepth = glIsEnabled(GL_DEPTH_TEST);
    GLboolean oldCull = glIsEnabled(GL_CULL_FACE);
    GLboolean oldBlend = glIsEnabled(GL_BLEND);

    GLboolean oldDepthMask = GL_TRUE;

    glGetBooleanv(
        GL_DEPTH_WRITEMASK,
        &oldDepthMask
    );

    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_BLEND);
    glDepthMask(GL_FALSE);

    skyboxShader.use();

    skyboxShader.setMat4(
        "uInverseView",
        glm::inverse(view)
    );

    skyboxShader.setMat4(
        "uInverseProjection",
        glm::inverse(projection)
    );

    skyboxShader.setFloat("uExposure", exposure);
    skyboxShader.setInt("uSkybox", 6);

    glActiveTexture(GL_TEXTURE6);
    glBindTexture(GL_TEXTURE_CUBE_MAP, environmentMap);

    glBindVertexArray(fullscreenVAO);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glBindVertexArray(0);

    glDepthMask(oldDepthMask);

    restoreCapability(GL_DEPTH_TEST, oldDepth);
    restoreCapability(GL_CULL_FACE, oldCull);
    restoreCapability(GL_BLEND, oldBlend);

    glActiveTexture(GL_TEXTURE0);
}