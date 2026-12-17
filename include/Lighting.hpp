#pragma once

// =====================================
// NEONDRIVE MODULE: Lighting.hpp
// =====================================


// =====================================
// COMPONENT: LightManager.hpp
// =====================================


#include "Rendering.hpp"

#include <glm/glm.hpp>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

struct DirectionalLight {
    glm::vec3 direction{0.0f, -1.0f, 0.0f};
    glm::vec3 color{1.0f};

    float intensity = 1.0f;
    bool enabled = true;
};

struct PointLight {
    glm::vec3 position{0.0f};
    glm::vec3 color{1.0f};

    float intensity = 1.0f;
    float range = 15.0f;

    bool enabled = true;
};

struct SpotLight {
    glm::vec3 position{0.0f};
    glm::vec3 direction{0.0f, -1.0f, 0.0f};
    glm::vec3 color{1.0f};

    float intensity = 1.0f;
    float range = 25.0f;

    float innerAngle = 15.0f;
    float outerAngle = 25.0f;

    bool enabled = true;
};

class LightManager {
public:
    static constexpr int MAX_DIRECTIONAL_LIGHTS = 4;
    static constexpr int MAX_POINT_LIGHTS = 16;
    static constexpr int MAX_SPOT_LIGHTS = 8;

    std::size_t addDirectional(const DirectionalLight& light) {
        validate(light);

        if (directionalLights.size() >= MAX_DIRECTIONAL_LIGHTS)
            throw std::runtime_error("Directional light capacity exceeded");

        directionalLights.push_back(light);
        return directionalLights.size() - 1;
    }

    std::size_t pointCount() const {
        return pointLights.size();
    }

    std::size_t addPoint(const PointLight& light) {
        validate(light);

        if (pointLights.size() >= MAX_POINT_LIGHTS)
            throw std::runtime_error("Point light capacity exceeded");

        pointLights.push_back(light);
        return pointLights.size() - 1;
    }

    std::size_t addSpot(const SpotLight& light) {
        validate(light);

        if (spotLights.size() >= MAX_SPOT_LIGHTS)
            throw std::runtime_error("Spotlight capacity exceeded");

        spotLights.push_back(light);
        return spotLights.size() - 1;
    }

    void setDirectional(
        std::size_t index, const DirectionalLight& light
    ) {
        validate(light);
        directionalLights.at(index) = light;
    }

    void setPoint(std::size_t index, const PointLight& light) {
        validate(light);
        pointLights.at(index) = light;
    }

    void setSpot(std::size_t index, const SpotLight& light) {
        validate(light);
        spotLights.at(index) = light;
    }

    void clear() {
        directionalLights.clear();
        pointLights.clear();
        spotLights.clear();
        studioCalibration = false;
    }

    // The first enabled light is uploaded to shader index zero.
    // The shadow camera uses the same light.
    const DirectionalLight* getPrimaryDirectional() const {
        for (const auto& light : directionalLights) {
            if (light.enabled)
                return &light;
        }

        return nullptr;
    }

    static LightManager studio() {
        LightManager manager;
        manager.studioCalibration = true;

        manager.addDirectional({
            glm::vec3(-0.5f, -1.0f, -0.3f),
            glm::vec3(3.0f, 2.8f, 2.6f),
            1.0f, true
        });

        manager.addDirectional({
            glm::vec3(0.8f, -0.5f, -0.4f),
            glm::vec3(0.8f, 1.0f, 1.3f),
            1.0f, true
        });

        manager.addDirectional({
            glm::vec3(-0.2f, -0.5f, 0.8f),
            glm::vec3(1.2f, 1.1f, 0.9f),
            1.0f, true
        });

        return manager;
    }

    void upload(const Shader& shader, bool iblActive) const {
        shader.use();

        float directionalScale =
            studioCalibration && iblActive ? 0.35f : 1.0f;

        int directionalCount = 0;
        int pointCount = 0;
        int spotCount = 0;

        for (const auto& light : directionalLights) {
            if (!light.enabled)
                continue;

            std::string name =
                "uDirectionalLights[" +
                std::to_string(directionalCount++) + "].";

            shader.setVec3(
                name + "direction", glm::normalize(light.direction)
            );

            shader.setVec3(
                name + "radiance",
                light.color * light.intensity * directionalScale
            );
        }

        for (const auto& light : pointLights) {
            if (!light.enabled)
                continue;

            std::string name =
                "uPointLights[" +
                std::to_string(pointCount++) + "].";

            shader.setVec3(name + "position", light.position);

            shader.setVec3(
                name + "radiance", light.color * light.intensity
            );

            shader.setFloat(name + "range", light.range);
        }

        for (const auto& light : spotLights) {
            if (!light.enabled)
                continue;

            std::string name =
                "uSpotLights[" +
                std::to_string(spotCount++) + "].";

            shader.setVec3(name + "position", light.position);

            shader.setVec3(
                name + "direction", glm::normalize(light.direction)
            );

            shader.setVec3(
                name + "radiance", light.color * light.intensity
            );

            shader.setFloat(name + "range", light.range);

            shader.setFloat(
                name + "innerCos",
                std::cos(glm::radians(light.innerAngle))
            );

            shader.setFloat(
                name + "outerCos",
                std::cos(glm::radians(light.outerAngle))
            );
        }

        shader.setInt("uDirectionalCount", directionalCount);
        shader.setInt("uPointCount", pointCount);
        shader.setInt("uSpotCount", spotCount);
    }

private:
    std::vector<DirectionalLight> directionalLights;
    std::vector<PointLight> pointLights;
    std::vector<SpotLight> spotLights;

    bool studioCalibration = false;

    static bool finiteVector(const glm::vec3& v) {
        return std::isfinite(v.x) &&
               std::isfinite(v.y) &&
               std::isfinite(v.z);
    }

    static void validateDirection(const glm::vec3& direction) {
        float lengthSquared = glm::dot(direction, direction);

        if (!finiteVector(direction) ||
            !std::isfinite(lengthSquared) ||
            lengthSquared < 0.000001f)
            throw std::invalid_argument("Invalid light direction");
    }

    static void validateColor(
        const glm::vec3& color, float intensity
    ) {
        if (!finiteVector(color) ||
            glm::any(glm::lessThan(color, glm::vec3(0.0f))) ||
            !std::isfinite(intensity) || intensity < 0.0f ||
            !finiteVector(color * intensity))
            throw std::invalid_argument("Invalid light color or intensity");
    }

    static void validatePosition(
        const glm::vec3& position, float range
    ) {
        if (!finiteVector(position) ||
            !std::isfinite(range) || range <= 0.0f)
            throw std::invalid_argument("Invalid light position or range");
    }

    static void validate(const DirectionalLight& light) {
        validateDirection(light.direction);
        validateColor(light.color, light.intensity);
    }

    static void validate(const PointLight& light) {
        validatePosition(light.position, light.range);
        validateColor(light.color, light.intensity);
    }

    static void validate(const SpotLight& light) {
        validatePosition(light.position, light.range);
        validateDirection(light.direction);
        validateColor(light.color, light.intensity);

        if (!std::isfinite(light.innerAngle) ||
            !std::isfinite(light.outerAngle) ||
            light.innerAngle < 0.0f ||
            light.outerAngle <= light.innerAngle ||
            light.outerAngle >= 90.0f)
            throw std::invalid_argument("Invalid spotlight cone angles");
    }
};


// =====================================
// COMPONENT: ShadowMap.hpp
// =====================================


#include <glad/gl.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>

class ShadowMap {
public:
    static constexpr int RESOLUTION = 2048;
    static constexpr int TEXTURE_UNIT = 7;

    ShadowMap() {

        // Report errors left by earlier operations.

        for(GLenum e=glGetError();
            e!=GL_NO_ERROR;
            e=glGetError()){

            std::cerr

                <<"SHADOW PREVIOUS GL ERROR: 0x"

                <<std::hex<<e<<std::dec<<'\n';
        }


        GLint oldDrawFBO = 0;
        GLint oldReadFBO = 0;
        GLint oldTexture = 0;
        GLint oldActiveTexture = 0;

        glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &oldDrawFBO);
        glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &oldReadFBO);
        glGetIntegerv(GL_ACTIVE_TEXTURE, &oldActiveTexture);

        glActiveTexture(GL_TEXTURE0 + TEXTURE_UNIT);
        glGetIntegerv(GL_TEXTURE_BINDING_2D, &oldTexture);

        glGenTextures(1, &depthTexture);
        glBindTexture(GL_TEXTURE_2D, depthTexture);

        glTexImage2D(
            GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24,
            RESOLUTION, RESOLUTION, 0,
            GL_DEPTH_COMPONENT, GL_FLOAT, nullptr
        );

        configureTexture();

        // Valid neutral texture for passes where shadows are disabled.
        // Also prevents sampling the attached depth texture during baking.
        const float whiteDepth = 1.0f;

        glGenTextures(1, &fallbackTexture);
        glBindTexture(GL_TEXTURE_2D, fallbackTexture);

        glTexImage2D(
            GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24,
            1, 1, 0, GL_DEPTH_COMPONENT,
            GL_FLOAT, &whiteDepth
        );

        configureTexture();

        glGenFramebuffers(1, &framebuffer);
        glBindFramebuffer(GL_FRAMEBUFFER, framebuffer);

        glFramebufferTexture2D(
            GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT,
            GL_TEXTURE_2D, depthTexture, 0
        );

        glDrawBuffer(GL_NONE);
        glReadBuffer(GL_NONE);

        GLenum status = glCheckFramebufferStatus(GL_FRAMEBUFFER);

        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, oldDrawFBO);
        glBindFramebuffer(GL_READ_FRAMEBUFFER, oldReadFBO);
        glBindTexture(GL_TEXTURE_2D, oldTexture);
        glActiveTexture(oldActiveTexture);

        GLenum error = glGetError();

        if (status != GL_FRAMEBUFFER_COMPLETE ||
            error != GL_NO_ERROR) {

            std::cerr

                <<"SHADOW FRAMEBUFFER STATUS: 0x"

                <<std::hex<<status

                <<" | GL ERROR: 0x"

                <<error<<std::dec<<'\n';


            release();

            throw std::runtime_error(
                "Shadow framebuffer initialization failed"
            );
        }

        std::cout
            << "\n========== SHADOW SYSTEM ==========\n"
            << "Resolution: " << RESOLUTION << " x "
            << RESOLUTION << '\n'
            << "Depth format: DEPTH_COMPONENT24\n"
            << "Depth framebuffer: COMPLETE\n"
            << "Shadow mapping initialized successfully.\n"
            << "===================================\n";
    }

    ~ShadowMap() {
        release();
    }

    ShadowMap(const ShadowMap&) = delete;
    ShadowMap& operator=(const ShadowMap&) = delete;

    // Direction represents the direction in which light travels.
    void update(
        const glm::vec3& direction,
        const glm::vec3& sceneCenter,
        float halfExtent = 10.0f,
        float lightDistance = 20.0f,
        float farPlane = 45.0f
    ) {
        float lengthSquared = glm::dot(direction, direction);

        if (!std::isfinite(lengthSquared) ||
            lengthSquared < 0.000001f ||
            !std::isfinite(halfExtent) ||
            halfExtent <= 0.0f ||
            !std::isfinite(lightDistance) || lightDistance <= 0.1f ||
            !std::isfinite(farPlane) || farPlane <= lightDistance) {
            throw std::invalid_argument("Invalid shadow camera parameters");
        }

        glm::vec3 lightDirection = glm::normalize(direction);

        glm::vec3 up(0.0f, 1.0f, 0.0f);

        // Avoid a degenerate lookAt matrix for vertical lights.
        if (std::abs(glm::dot(lightDirection, up)) > 0.98f)
            up = glm::vec3(0.0f, 0.0f, 1.0f);

        lightPosition = sceneCenter - lightDirection * lightDistance;

        lightView = glm::lookAt(lightPosition, sceneCenter, up);

        lightProjection = glm::ortho(
            -halfExtent, halfExtent,
            -halfExtent, halfExtent,
            0.1f, farPlane
        );
    }

    const glm::mat4& getView() const {
        return lightView;
    }

    const glm::mat4& getProjection() const {
        return lightProjection;
    }

    glm::mat4 getLightSpaceMatrix() const {
        return lightProjection * lightView;
    }

    glm::vec3 getLightPosition() const {
        return lightPosition;
    }

    void bind(bool enabled = true) const {
        glActiveTexture(GL_TEXTURE0 + TEXTURE_UNIT);

        glBindTexture(
            GL_TEXTURE_2D,
            enabled ? depthTexture : fallbackTexture
        );

        glActiveTexture(GL_TEXTURE0);
    }

    // Execute the depth pass and restore the previous render state.
    template<typename DrawFunction>
    void render(DrawFunction drawScene) {
        GLint viewport[4];
        GLint oldDrawFBO = 0;
        GLint oldReadFBO = 0;
        GLint oldDepthFunction = GL_LESS;
        GLint oldCullMode = GL_BACK;
        GLint oldFrontFace = GL_CCW;
        GLint oldProgram = 0;
        GLint oldVAO = 0;
        GLint oldActiveTexture = GL_TEXTURE0;

        GLboolean oldColorMask[4];
        GLboolean oldDepthMask;
        GLdouble oldClearDepth;

        glGetIntegerv(GL_VIEWPORT, viewport);
        glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &oldDrawFBO);
        glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &oldReadFBO);
        glGetIntegerv(GL_DEPTH_FUNC, &oldDepthFunction);
        glGetIntegerv(GL_CULL_FACE_MODE, &oldCullMode);
        glGetIntegerv(GL_FRONT_FACE, &oldFrontFace);
        glGetIntegerv(GL_CURRENT_PROGRAM, &oldProgram);
        glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &oldVAO);
        glGetIntegerv(GL_ACTIVE_TEXTURE, &oldActiveTexture);

        glGetBooleanv(GL_COLOR_WRITEMASK, oldColorMask);
        glGetBooleanv(GL_DEPTH_WRITEMASK, &oldDepthMask);
        glGetDoublev(GL_DEPTH_CLEAR_VALUE, &oldClearDepth);

        GLboolean oldDepthTest = glIsEnabled(GL_DEPTH_TEST);
        GLboolean oldCull = glIsEnabled(GL_CULL_FACE);
        GLboolean oldBlend = glIsEnabled(GL_BLEND);
        GLboolean oldScissor = glIsEnabled(GL_SCISSOR_TEST);
        GLboolean oldPolygonOffset = glIsEnabled(GL_POLYGON_OFFSET_FILL);

        auto restore = [&]() {
            glBindFramebuffer(GL_DRAW_FRAMEBUFFER, oldDrawFBO);
            glBindFramebuffer(GL_READ_FRAMEBUFFER, oldReadFBO);

            glViewport(
                viewport[0], viewport[1], viewport[2], viewport[3]
            );

            glColorMask(
                oldColorMask[0], oldColorMask[1],
                oldColorMask[2], oldColorMask[3]
            );

            glDepthMask(oldDepthMask);
            glClearDepth(oldClearDepth);
            glDepthFunc(oldDepthFunction);
            glCullFace(oldCullMode);
            glFrontFace(oldFrontFace);

            restoreCapability(GL_DEPTH_TEST, oldDepthTest);
            restoreCapability(GL_CULL_FACE, oldCull);
            restoreCapability(GL_BLEND, oldBlend);
            restoreCapability(GL_SCISSOR_TEST, oldScissor);
            restoreCapability(GL_POLYGON_OFFSET_FILL, oldPolygonOffset);

            glUseProgram(oldProgram);
            glBindVertexArray(oldVAO);
            glActiveTexture(oldActiveTexture);
        };

        // Prevent a framebuffer texture feedback loop.
        bind(false);

        glBindFramebuffer(GL_FRAMEBUFFER, framebuffer);
        glViewport(0, 0, RESOLUTION, RESOLUTION);

        glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
        glDepthMask(GL_TRUE);

        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LESS);

        glEnable(GL_CULL_FACE);
        glCullFace(GL_BACK);
        glFrontFace(GL_CCW);

        glDisable(GL_BLEND);
        glDisable(GL_SCISSOR_TEST);
        glDisable(GL_POLYGON_OFFSET_FILL);

        glClearDepth(1.0);
        glClear(GL_DEPTH_BUFFER_BIT);

        try {
            drawScene();
        } catch (...) {
            restore();
            throw;
        }

        restore();
    }

    // Developer-only verification and visualization of actual GPU depth.
    void saveDepthImage(const std::filesystem::path& path) const {
        GLint oldActiveTexture = GL_TEXTURE0;
        GLint oldTexture = 0;

        glGetIntegerv(GL_ACTIVE_TEXTURE, &oldActiveTexture);

        glActiveTexture(GL_TEXTURE0 + TEXTURE_UNIT);
        glGetIntegerv(GL_TEXTURE_BINDING_2D, &oldTexture);

        glBindTexture(GL_TEXTURE_2D, depthTexture);

        std::vector<float> depths(
            static_cast<std::size_t>(RESOLUTION) * RESOLUTION
        );

        glGetTexImage(
            GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT,
            GL_FLOAT, depths.data()
        );

        glBindTexture(GL_TEXTURE_2D, oldTexture);
        glActiveTexture(oldActiveTexture);

        if (glGetError() != GL_NO_ERROR)
            throw std::runtime_error("Shadow depth readback failed");

        std::size_t coveredPixels = 0;
        float minimum = 1.0f;
        float maximum = 0.0f;

        for (float depth : depths) {
            if (!std::isfinite(depth) || depth < 0.0f || depth > 1.0f)
                throw std::runtime_error("Invalid shadow depth value");

            if (depth < 0.999999f) {
                ++coveredPixels;
                minimum = std::min(minimum, depth);
                maximum = std::max(maximum, depth);
            }
        }

        if (coveredPixels == 0 || coveredPixels == depths.size())
            throw std::runtime_error("Unexpected shadow map coverage");

        std::ofstream file(path, std::ios::binary);

        if (!file)
            throw std::runtime_error("Cannot save shadow depth image");

        file << "P6\n" << RESOLUTION << " "
             << RESOLUTION << "\n255\n";

        float span = std::max(maximum - minimum, 0.000001f);

        for (int y = RESOLUTION - 1; y >= 0; --y) {
            for (int x = 0; x < RESOLUTION; ++x) {
                float depth = depths[
                    static_cast<std::size_t>(y) * RESOLUTION + x
                ];

                unsigned char gray = 255;

                if (depth < 0.999999f) {
                    float normalized = std::clamp(
                        (depth - minimum) / span, 0.0f, 1.0f
                    );

                    gray = static_cast<unsigned char>(
                        25.0f + normalized * 190.0f
                    );
                }

                const unsigned char rgb[] = {gray, gray, gray};

                file.write(
                    reinterpret_cast<const char*>(rgb), 3
                );
            }
        }

        if (!file)
            throw std::runtime_error("Shadow depth image write failed");

        std::cout
            << "Shadow depth readback: PASSED\n"
            << "Covered depth pixels: " << coveredPixels << '\n'
            << "Occupied depth range: " << minimum
            << " to " << maximum << '\n'
            << "Captured: " << path.string() << '\n';
    }

private:
    GLuint framebuffer = 0;
    GLuint depthTexture = 0;
    GLuint fallbackTexture = 0;

    glm::mat4 lightView{1.0f};
    glm::mat4 lightProjection{1.0f};
    glm::vec3 lightPosition{0.0f};

    static void configureTexture() {
        glTexParameteri(
            GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST
        );

        glTexParameteri(
            GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST
        );

        glTexParameteri(
            GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER
        );

        glTexParameteri(
            GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER
        );

        glTexParameteri(
            GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_NONE
        );

        const float border[] = {1.0f, 1.0f, 1.0f, 1.0f};

        glTexParameterfv(
            GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, border
        );
    }

    static void restoreCapability(GLenum capability, GLboolean enabled) {
        if (enabled) glEnable(capability);
        else glDisable(capability);
    }

    void release() {
        glDeleteFramebuffers(1, &framebuffer);
        glDeleteTextures(1, &depthTexture);
        glDeleteTextures(1, &fallbackTexture);

        framebuffer = 0;
        depthTexture = 0;
        fallbackTexture = 0;
    }
};


// =====================================
// COMPONENT: HeadlampController.hpp
// =====================================


#include <algorithm>
#include <cmath>

struct HeadlampLevels {
    float posX = 0.0f;
    float negX = 0.0f;
};

class HeadlampController {
public:
    void setTargets(HeadlampLevels levels) {
        target = {
            sanitize(levels.posX),
            sanitize(levels.negX)
        };
    }

    void update(float dt) {
        if (!std::isfinite(dt) || dt <= 0.0f)
            return;

        dt = std::min(dt, 1.0f);

        current.posX = approach(current.posX, target.posX, dt);
        current.negX = approach(current.negX, target.negX, dt);
    }

    HeadlampLevels getLevels() const {
        return current;
    }

    HeadlampLevels getTargets() const {
        return target;
    }

private:
    HeadlampLevels current{};
    HeadlampLevels target{};

    static float sanitize(float value) {
        return std::isfinite(value)
            ? std::clamp(value, 0.0f, 1.0f)
            : 0.0f;
    }

    static float approach(float value, float goal, float dt) {
        constexpr float riseRate = 4.0f;
        constexpr float fallRate = 5.0f;

        return goal >= value
            ? std::min(goal, value + riseRate * dt)
            : std::max(goal, value - fallRate * dt);
    }
};


// =====================================
// COMPONENT: HeadlightBeams.hpp
// =====================================


// Integrated dependency: HeadlampController.hpp
// Integrated dependency: LightManager.hpp

#include <glm/glm.hpp>
#include <algorithm>
#include <array>
#include <cmath>

namespace HeadlightBeams {

constexpr float MAX_INTENSITY = 12000.0f;
constexpr float RANGE = 65.0f;

constexpr float DOWNWARD_ANGLE = 1.5f;

// Retained for the standard spotlight interface.
// The automotive shader uses its own angular distribution.
constexpr float INNER_ANGLE = 10.0f;
constexpr float OUTER_ANGLE = 42.0f;

inline float sanitizeIntensity(float value) {
    return std::isfinite(value)
        ? std::clamp(value, 0.0f, 1.0f)
        : 0.0f;
}

inline glm::vec3 localPosition(int index) {
    return glm::vec3(
        index == 0 ? 0.607f : -0.607f,
        0.677f,
        1.954f
    );
}

inline glm::vec3 localDirection() {
    float angle = glm::radians(DOWNWARD_ANGLE);

    return glm::normalize(glm::vec3(
        0.0f,
        -std::sin(angle),
        std::cos(angle)
    ));
}

inline std::array<SpotLight, 2> create(
    const glm::mat4& vehicleFrame,
    HeadlampLevels levels
) {
    std::array<SpotLight, 2> beams{};

    const std::array<float, 2> intensities = {
        sanitizeIntensity(levels.posX),
        sanitizeIntensity(levels.negX)
    };

    glm::vec3 direction = glm::normalize(glm::vec3(
        vehicleFrame * glm::vec4(localDirection(), 0.0f)
    ));

    for (int i = 0; i < 2; ++i) {
        SpotLight& light = beams[i];

        light.position = glm::vec3(
            vehicleFrame * glm::vec4(localPosition(i), 1.0f)
        );

        light.direction = direction;
        light.color = glm::vec3(0.85f, 0.92f, 1.0f);

        light.intensity = MAX_INTENSITY * intensities[i];
        light.range = RANGE;

        light.innerAngle = INNER_ANGLE;
        light.outerAngle = OUTER_ANGLE;

        light.enabled = intensities[i] > 0.0f;
    }

    return beams;
}

} // namespace HeadlightBeams


// =====================================
// COMPONENT: RearLampController.hpp
// =====================================


#include <algorithm>
#include <cmath>
#include <string_view>

struct RearLampLevels {
    float tail = 0.0f;
    float brake = 0.0f;
};

enum class RearLampChannel {
    None,
    Tail,
    Brake
};

class RearLampController {
public:
    static constexpr float TAIL_ON_TIME = 0.25f;
    static constexpr float TAIL_OFF_TIME = 0.20f;
    static constexpr float BRAKE_ON_TIME = 0.08f;
    static constexpr float BRAKE_OFF_TIME = 0.12f;

    void setTargets(RearLampLevels levels) {
        targets = {
            sanitize(levels.tail),
            sanitize(levels.brake)
        };
    }

    void setDrivingState(bool tailRequired, bool braking) {
        setTargets({
            tailRequired ? 1.0f : 0.0f,
            braking ? 1.0f : 0.0f
        });
    }

    void update(float dt) {
        if (!std::isfinite(dt) || dt <= 0.0f)
            return;

        current.tail = approach(
            current.tail, targets.tail, dt,
            TAIL_ON_TIME, TAIL_OFF_TIME
        );

        current.brake = approach(
            current.brake, targets.brake, dt,
            BRAKE_ON_TIME, BRAKE_OFF_TIME
        );
    }

    RearLampLevels getLevels() const {
        return current;
    }

    RearLampLevels getTargets() const {
        return targets;
    }

    static RearLampChannel identifyMaterial(std::string_view name) {
        if (name == "ND_Taillamp_PosX" ||
            name == "ND_Taillamp_NegX") {

            return RearLampChannel::Tail;
        }

        if (name == "ND_Brakelamp_PosX" ||
            name == "ND_Brakelamp_NegX" ||
            name == "ND_Brakelamp_Center") {

            return RearLampChannel::Brake;
        }

        return RearLampChannel::None;
    }

    float getMultiplier(RearLampChannel channel) const {
        switch (channel) {
            case RearLampChannel::Tail:
                return current.tail;

            case RearLampChannel::Brake:
                return current.brake;

            default:
                return 1.0f;
        }
    }

private:
    RearLampLevels current{};
    RearLampLevels targets{};

    static float sanitize(float value) {
        return std::isfinite(value)
            ? std::clamp(value, 0.0f, 1.0f)
            : 0.0f;
    }

    static float approach(
        float value, float target, float dt,
        float onTime, float offTime
    ) {
        if (value < target) {
            return std::min(
                target,
                value + std::min(dt, onTime) / onTime
            );
        }

        if (value > target) {
            return std::max(
                target,
                value - std::min(dt, offTime) / offTime
            );
        }

        return target;
    }
};


// =====================================
// COMPONENT: RearLightGeometry.hpp
// =====================================


#include <glm/glm.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>

enum class RearLightSource : std::size_t {
    TailPosX = 0,
    TailNegX = 1,
    BrakePosX = 2,
    BrakeNegX = 3,
    BrakeCenter = 4
};

struct RearLightAnchor {
    glm::vec3 position{0.0f};
    glm::vec3 direction{0.0f, 0.0f, -1.0f};
};

class RearLightGeometry {
public:
    static constexpr std::size_t SOURCE_COUNT = 5;

    static constexpr float VEHICLE_LENGTH = 4.5f;

    static const char* name(RearLightSource source) {
        switch (source) {
            case RearLightSource::TailPosX:
                return "Tail_PosX";

            case RearLightSource::TailNegX:
                return "Tail_NegX";

            case RearLightSource::BrakePosX:
                return "Brake_PosX";

            case RearLightSource::BrakeNegX:
                return "Brake_NegX";

            case RearLightSource::BrakeCenter:
                return "Brake_Center";
        }

        return "Unknown";
    }

    static glm::vec3 localPosition(
        RearLightSource source
    ) {
        switch (source) {
            case RearLightSource::TailPosX:
                return {0.681f, 0.896f, -1.978f};

            case RearLightSource::TailNegX:
                return {-0.681f, 0.896f, -1.978f};

            case RearLightSource::BrakePosX:
                return {0.656f, 0.829f, -1.990f};

            case RearLightSource::BrakeNegX:
                return {-0.656f, 0.829f, -1.990f};

            case RearLightSource::BrakeCenter:
                return {0.0f, 1.309f, -1.209f};
        }

        throw std::invalid_argument(
            "Invalid rear light source"
        );
    }

    static glm::vec3 localDirection(
        RearLightSource source
    ) {
        switch (source) {
            case RearLightSource::TailPosX:
            case RearLightSource::BrakePosX:
                return glm::normalize(
                    glm::vec3(0.10f, -0.12f, -1.0f)
                );

            case RearLightSource::TailNegX:
            case RearLightSource::BrakeNegX:
                return glm::normalize(
                    glm::vec3(-0.10f, -0.12f, -1.0f)
                );

            case RearLightSource::BrakeCenter:
                return {0.0f, 0.0f, -1.0f};
        }

        throw std::invalid_argument(
            "Invalid rear light source"
        );
    }

    static RearLightAnchor local(
        RearLightSource source
    ) {
        return {
            localPosition(source),
            localDirection(source)
        };
    }

    static RearLightAnchor world(
        RearLightSource source,
        const glm::mat4& vehicleFrame
    ) {
        const auto anchor = local(source);

        // Position uses w = 1 so translation is applied.
        const glm::vec3 position(
            vehicleFrame *
            glm::vec4(anchor.position, 1.0f)
        );

        // Direction uses w = 0 so translation is ignored.
        const glm::vec3 direction(
            vehicleFrame *
            glm::vec4(anchor.direction, 0.0f)
        );

        const float magnitude = glm::length(direction);

        if (
            !std::isfinite(magnitude) ||
            magnitude <= 0.000001f
        ) {
            throw std::runtime_error(
                "Invalid rear light direction transform"
            );
        }

        return {
            position,
            direction / magnitude
        };
    }

    static std::array<RearLightAnchor, SOURCE_COUNT>
    create(const glm::mat4& vehicleFrame) {
        std::array<RearLightAnchor, SOURCE_COUNT> result{};

        for (
            std::size_t i = 0;
            i < SOURCE_COUNT;
            ++i
        ) {
            result[i] = world(
                static_cast<RearLightSource>(i),
                vehicleFrame
            );
        }

        return result;
    }
};


// =====================================
// COMPONENT: RearLightSources.hpp
// =====================================


// Integrated dependency: RearLightGeometry.hpp

#include <glm/glm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

struct RearDynamicLight {
    glm::vec3 position{0.0f};
    glm::vec3 direction{0.0f, 0.0f, -1.0f};

    glm::vec3 color{1.0f, 0.015f, 0.006f};

    float intensity = 0.0f;
    float range = 0.0f;

    float innerCos = 1.0f;
    float outerCos = 0.0f;
};

class RearLightSources {
public:
    static constexpr std::size_t SOURCE_COUNT = 5;

    static constexpr float TAIL_INTENSITY = 2.5f;
    static constexpr float BRAKE_INTENSITY = 10.0f;
    static constexpr float CENTER_INTENSITY = 3.0f;

    static constexpr float TAIL_RANGE = 6.0f;
    static constexpr float BRAKE_RANGE = 9.0f;
    static constexpr float CENTER_RANGE = 6.0f;

    static constexpr float SOFT_RADIUS = 0.35f;

    static constexpr float MAIN_INNER_ANGLE = 30.0f;
    static constexpr float MAIN_OUTER_ANGLE = 75.0f;

    static constexpr float CENTER_INNER_ANGLE = 25.0f;
    static constexpr float CENTER_OUTER_ANGLE = 65.0f;

    // ==============================================
    // CREATE WORLD-SPACE REAR LIGHT SOURCES
    // ==============================================

    static std::array<RearDynamicLight, SOURCE_COUNT>
    create(const glm::mat4& vehicleFrame) {
        const auto anchors =
            RearLightGeometry::create(vehicleFrame);

        std::array<RearDynamicLight, SOURCE_COUNT> lights{};

        for (
            std::size_t i = 0;
            i < SOURCE_COUNT;
            ++i
        ) {
            auto& light = lights[i];

            light.position = anchors[i].position;
            light.direction = anchors[i].direction;

            light.color = glm::vec3(
                1.0f, 0.015f, 0.006f
            );

            if (i < 2) {
                // Normal taillights.
                light.intensity = TAIL_INTENSITY;
                light.range = TAIL_RANGE;

            } else if (i < 4) {
                // Main expanded brake lights.
                light.intensity = BRAKE_INTENSITY;
                light.range = BRAKE_RANGE;

            } else {
                // High-mounted central brake light.
                light.intensity = CENTER_INTENSITY;
                light.range = CENTER_RANGE;
            }

            const bool central = i == 4;

            const float innerAngle = central
                ? CENTER_INNER_ANGLE
                : MAIN_INNER_ANGLE;

            const float outerAngle = central
                ? CENTER_OUTER_ANGLE
                : MAIN_OUTER_ANGLE;

            light.innerCos =
                std::cos(glm::radians(innerAngle));

            light.outerCos =
                std::cos(glm::radians(outerAngle));
        }

        return lights;
    }

    // ==============================================
    // SOFTENED INVERSE-SQUARE ATTENUATION
    // ==============================================

    static float distanceAttenuation(
        float distance,
        float range
    ) {
        if (
            !std::isfinite(distance) ||
            !std::isfinite(range) ||
            distance < 0.0f ||
            range <= 0.0f ||
            distance >= range
        ) {
            return 0.0f;
        }

        const float normalizedDistance =
            distance / range;

        const float squared =
            normalizedDistance * normalizedDistance;

        const float fourth = squared * squared;

        const float cutoff =
            std::max(0.0f, 1.0f - fourth);

        const float denominator =
            distance * distance +
            SOFT_RADIUS * SOFT_RADIUS;

        return
            (cutoff * cutoff) / denominator;
    }

    // ==============================================
    // SMOOTH ANGULAR ATTENUATION
    // ==============================================

    static float angularAttenuation(
        float cosine,
        float innerCos,
        float outerCos
    ) {
        if (
            !std::isfinite(cosine) ||
            !std::isfinite(innerCos) ||
            !std::isfinite(outerCos) ||
            innerCos <= outerCos
        ) {
            return 0.0f;
        }

        const float t = std::clamp(
            (cosine - outerCos) /
            (innerCos - outerCos),
            0.0f,
            1.0f
        );

        // Cubic smoothstep.
        return t * t * (3.0f - 2.0f * t);
    }

    // ==============================================
    // EVALUATE INCIDENT LIGHT AT A WORLD POSITION
    // ==============================================

    static glm::vec3 sample(
        const RearDynamicLight& light,
        const glm::vec3& worldPosition
    ) {
        if (
            !std::isfinite(light.intensity) ||
            light.intensity <= 0.0f
        ) {
            return glm::vec3(0.0f);
        }

        const glm::vec3 displacement =
            worldPosition - light.position;

        const float distance =
            glm::length(displacement);

        // At the exact emitter center, the direction
        // is undefined. Return zero safely.
        if (
            !std::isfinite(distance) ||
            distance <= 0.000001f
        ) {
            return glm::vec3(0.0f);
        }

        const float attenuation =
            distanceAttenuation(
                distance,
                light.range
            );

        if (attenuation <= 0.0f)
            return glm::vec3(0.0f);

        const glm::vec3 directionToPoint =
            displacement / distance;

        const float cosine = glm::dot(
            light.direction,
            directionToPoint
        );

        const float angular =
            angularAttenuation(
                cosine,
                light.innerCos,
                light.outerCos
            );

        return light.color *
            light.intensity *
            attenuation *
            angular;
    }
};


// =====================================
// COMPONENT: RearLightSynchronization.hpp
// =====================================


// Integrated dependency: RearLightSources.hpp
// Integrated dependency: RearLampController.hpp

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

class RearLightSynchronization {
public:
    using LightArray = std::array<
        RearDynamicLight,
        RearLightSources::SOURCE_COUNT
    >;

    // ==============================================
    // CREATE SYNCHRONIZED WORLD-SPACE LIGHTS
    // ==============================================

    static LightArray create(
        const glm::mat4& vehicleFrame,
        RearLampLevels levels
    ) {
        auto lights =
            RearLightSources::create(vehicleFrame);

        const float tailLevel =
            sanitize(levels.tail);

        const float brakeLevel =
            sanitize(levels.brake);

        // Both taillights share the tail channel.
        lights[0].intensity *= tailLevel;
        lights[1].intensity *= tailLevel;

        // Both expanded brake lights and the
        // central brake light share the brake channel.
        lights[2].intensity *= brakeLevel;
        lights[3].intensity *= brakeLevel;
        lights[4].intensity *= brakeLevel;

        return lights;
    }

    // ==============================================
    // DIRECT CONTROLLER SYNCHRONIZATION
    // ==============================================

    static LightArray create(
        const glm::mat4& vehicleFrame,
        const RearLampController& controller
    ) {
        return create(
            vehicleFrame,
            controller.getLevels()
        );
    }

    // ==============================================
    // CHECK WHETHER ANY LIGHT IS ACTIVE
    // ==============================================

    static bool hasActiveLights(
        const LightArray& lights
    ) {
        for (const auto& light : lights) {
            if (
                std::isfinite(light.intensity) &&
                light.intensity > 0.0f
            ) {
                return true;
            }
        }

        return false;
    }

    // ==============================================
    // COMBINED INCIDENT ILLUMINATION
    // ==============================================

    static glm::vec3 sampleCombined(
        const LightArray& lights,
        const glm::vec3& worldPosition
    ) {
        glm::vec3 illumination(0.0f);

        for (const auto& light : lights) {
            illumination += RearLightSources::sample(
                light,
                worldPosition
            );
        }

        return illumination;
    }

private:
    static float sanitize(float value) {
        if (!std::isfinite(value))
            return 0.0f;

        return std::clamp(
            value, 0.0f, 1.0f
        );
    }
};


// =====================================
// COMPONENT: SignalLampController.hpp
// =====================================


#include <cmath>
#include <string_view>

// ==============================================
// SIGNAL REQUESTS AND CHANNELS
// ==============================================

enum class TurnSignalRequest {
    Off,
    Left,
    Right
};

enum class SignalMode {
    Off,
    Left,
    Right,
    Hazard
};

enum class SignalLampChannel {
    None,
    Left,
    Right,
    Reverse
};

struct SignalLampLevels {
    float left = 0.0f;
    float right = 0.0f;
    float reverse = 0.0f;
};

// ==============================================
// SIGNAL LAMP CONTROLLER
// ==============================================

class SignalLampController {
public:
    static constexpr double BLINK_FREQUENCY = 1.5;

    static constexpr double BLINK_PERIOD =
        1.0 / BLINK_FREQUENCY;

    static constexpr double ON_DURATION =
        BLINK_PERIOD / 2.0;

    static constexpr double OFF_DURATION =
        BLINK_PERIOD / 2.0;

    // ==========================================
    // UPDATE VEHICLE LIGHTING REQUESTS
    // ==========================================

    void setDrivingState(
        TurnSignalRequest turn,
        bool hazards,
        bool reverse
    ) {
        SignalMode next = SignalMode::Off;

        if (hazards) {
            next = SignalMode::Hazard;

        } else if (turn == TurnSignalRequest::Left) {
            next = SignalMode::Left;

        } else if (turn == TurnSignalRequest::Right) {
            next = SignalMode::Right;
        }

        // Restart only when the effective
        // indicator mode changes.

        if (next != mode_) {
            mode_ = next;
            phase_ = 0.0;
        }

        // Reverse lighting remains independent.
        reverse_ = reverse;
    }

    // ==========================================
    // UPDATE AUTOMATIC BLINKING TIMER
    // ==========================================

    void update(double dt) {

        if (
            mode_ == SignalMode::Off ||
            !std::isfinite(dt) ||
            dt <= 0.0
        ) {
            return;
        }

        // Reduce large steps before addition
        // to avoid overflow.

        const double step =
            std::fmod(dt, BLINK_PERIOD);

        phase_ = std::fmod(
            phase_ + step,
            BLINK_PERIOD
        );
    }

    // ==========================================
    // CURRENT EFFECTIVE SIGNAL MODE
    // ==========================================

    SignalMode getMode() const {
        return mode_;
    }

    // ==========================================
    // CURRENT SIGNAL LIGHT INTENSITIES
    // ==========================================

    SignalLampLevels getLevels() const {

        SignalLampLevels levels;

        levels.reverse =
            reverse_ ? 1.0f : 0.0f;

        // Avoid floating-point ambiguity at
        // exact cycle boundaries.

        constexpr double epsilon = 1e-10;

        const bool on =
            phase_ < ON_DURATION - epsilon ||
            phase_ >= BLINK_PERIOD - epsilon;

        if (on) {

            if (
                mode_ == SignalMode::Left ||
                mode_ == SignalMode::Hazard
            ) {
                levels.left = 1.0f;
            }

            if (
                mode_ == SignalMode::Right ||
                mode_ == SignalMode::Hazard
            ) {
                levels.right = 1.0f;
            }
        }

        return levels;
    }

    // ==========================================
    // IDENTIFY MATERIAL CHANNEL
    // ==========================================

    static SignalLampChannel identifyMaterial(
        std::string_view name
    ) {
        if (
            name == "ND_FrontIndicator_PosX" ||
            name == "ND_RearIndicator_PosX"
        ) {
            return SignalLampChannel::Left;
        }

        if (
            name == "ND_FrontIndicator_NegX" ||
            name == "ND_RearIndicator_NegX"
        ) {
            return SignalLampChannel::Right;
        }

        if (
            name == "ND_ReverseLamp_PosX" ||
            name == "ND_ReverseLamp_NegX"
        ) {
            return SignalLampChannel::Reverse;
        }

        return SignalLampChannel::None;
    }

    // ==========================================
    // GET MATERIAL INTENSITY MULTIPLIER
    // ==========================================

    float getMultiplier(
        SignalLampChannel channel
    ) const {

        const auto levels = getLevels();

        switch (channel) {

            case SignalLampChannel::Left:
                return levels.left;

            case SignalLampChannel::Right:
                return levels.right;

            case SignalLampChannel::Reverse:
                return levels.reverse;

            default:
                return 1.0f;
        }
    }

private:

    SignalMode mode_ = SignalMode::Off;

    double phase_ = 0.0;

    bool reverse_ = false;
};


// =====================================
// COMPONENT: SignalLightGeometry.hpp
// =====================================


#include <glm/glm.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string_view>

// ==============================================
// SIGNAL LIGHT SOURCE IDENTIFIERS
// ==============================================

enum class SignalLightSource {
    FrontIndicator_PosX = 0,
    FrontIndicator_NegX = 1,
    RearIndicator_PosX = 2,
    RearIndicator_NegX = 3,
    Reverse_PosX = 4,
    Reverse_NegX = 5
};

// ==============================================
// WORLD-SPACE LIGHT ANCHOR
// ==============================================

struct SignalLightAnchor {
    glm::vec3 position{0.0f};
    glm::vec3 direction{0.0f, 0.0f, 1.0f};
};

// ==============================================
// SIGNAL LIGHT GEOMETRY
// ==============================================

class SignalLightGeometry {
public:

    static constexpr std::size_t SOURCE_COUNT = 6;

    using AnchorArray = std::array<
        SignalLightAnchor,
        SOURCE_COUNT
    >;

    // ==========================================
    // HUMAN-READABLE SOURCE NAMES
    // ==========================================

    static std::string_view name(
        SignalLightSource source
    ) {
        static constexpr std::array<
            std::string_view,
            SOURCE_COUNT
        > names = {
            "FrontIndicator_PosX",
            "FrontIndicator_NegX",
            "RearIndicator_PosX",
            "RearIndicator_NegX",
            "Reverse_PosX",
            "Reverse_NegX"
        };

        return names.at(
            static_cast<std::size_t>(source)
        );
    }

    // ==========================================
    // NORMALIZED VEHICLE-LOCAL POSITIONS
    // ==========================================

    static glm::vec3 localPosition(
        SignalLightSource source
    ) {
        const std::array<
            glm::vec3,
            SOURCE_COUNT
        > positions = {

            // Front indicators.
            glm::vec3(
                 0.775f, 0.689f, 1.764f
            ),

            glm::vec3(
                -0.775f, 0.689f, 1.764f
            ),

            // Rear indicators.
            glm::vec3(
                 0.799f, 0.830f, -1.842f
            ),

            glm::vec3(
                -0.799f, 0.830f, -1.842f
            ),

            // Reverse lights.
            glm::vec3(
                 0.580f, 0.781f, -2.055f
            ),

            glm::vec3(
                -0.580f, 0.781f, -2.055f
            )
        };

        return positions.at(
            static_cast<std::size_t>(source)
        );
    }

    // ==========================================
    // NORMALIZED LOCAL EMISSION DIRECTIONS
    // ==========================================

    static glm::vec3 localDirection(
        SignalLightSource source
    ) {
        const std::array<
            glm::vec3,
            SOURCE_COUNT
        > directions = {

            // Front-facing, outward and downward.
            glm::vec3(
                 0.45f, -0.12f, 1.0f
            ),

            glm::vec3(
                -0.45f, -0.12f, 1.0f
            ),

            // Rear-facing, outward and downward.
            glm::vec3(
                 0.65f, -0.12f, -1.0f
            ),

            glm::vec3(
                -0.65f, -0.12f, -1.0f
            ),

            // Reverse lights primarily illuminate
            // the road directly behind the vehicle.
            glm::vec3(
                 0.08f, -0.22f, -1.0f
            ),

            glm::vec3(
                -0.08f, -0.22f, -1.0f
            )
        };

        return glm::normalize(
            directions.at(
                static_cast<std::size_t>(source)
            )
        );
    }

    // ==========================================
    // CREATE WORLD-SPACE LIGHT ANCHORS
    // ==========================================

    static AnchorArray create(
        const glm::mat4& vehicleFrame
    ) {
        validateFrame(vehicleFrame);

        AnchorArray anchors{};

        // Double precision intermediates improve
        // numerical robustness during transformation.

        const glm::dmat4 frame(vehicleFrame);

        for (
            std::size_t i = 0;
            i < SOURCE_COUNT;
            ++i
        ) {
            const auto source =
                static_cast<SignalLightSource>(i);

            const glm::dvec3 localPos(
                localPosition(source)
            );

            const glm::dvec3 localDir(
                localDirection(source)
            );

            // Position: translation must apply.
            const glm::dvec3 worldPos(
                frame *
                glm::dvec4(localPos, 1.0)
            );

            // Direction: translation must not apply.
            const glm::dvec3 worldDir(
                frame *
                glm::dvec4(localDir, 0.0)
            );

            const double directionLength =
                glm::length(worldDir);

            if (
                !std::isfinite(directionLength) ||
                directionLength <= 0.0
            ) {
                throw std::invalid_argument(
                    "Invalid signal light direction"
                );
            }

            const double maxFloat =
                std::numeric_limits<float>::max();

            for (int c = 0; c < 3; ++c) {

                if (
                    !std::isfinite(worldPos[c]) ||
                    std::abs(worldPos[c]) > maxFloat
                ) {
                    throw std::invalid_argument(
                        "Invalid signal light position"
                    );
                }
            }

            anchors[i].position =
                glm::vec3(worldPos);

            anchors[i].direction =
                glm::vec3(
                    worldDir / directionLength
                );
        }

        return anchors;
    }

private:

    // ==========================================
    // VALIDATE VEHICLE TRANSFORMATION
    // ==========================================

    static void validateFrame(
        const glm::mat4& frame
    ) {
        // Reject NaN and infinite matrix entries.
        for (int c = 0; c < 4; ++c) {

            for (int r = 0; r < 4; ++r) {

                if (!std::isfinite(frame[c][r])) {

                    throw std::invalid_argument(
                        "Non-finite vehicle frame"
                    );
                }
            }
        }

        // GLM stores matrices column-major.
        // A vehicle frame must be affine.

        if (
            frame[0][3] != 0.0f ||
            frame[1][3] != 0.0f ||
            frame[2][3] != 0.0f ||
            frame[3][3] != 1.0f
        ) {
            throw std::invalid_argument(
                "Vehicle frame must be affine"
            );
        }

        const glm::dmat3 linear{
            glm::dmat4(frame)
        };

        const double determinant =
            glm::determinant(linear);

        if (
            !std::isfinite(determinant) ||
            determinant == 0.0
        ) {
            throw std::invalid_argument(
                "Singular vehicle frame"
            );
        }
    }
};


// =====================================
// COMPONENT: SignalLightSources.hpp
// =====================================


// Integrated dependency: SignalLightGeometry.hpp

#include <glm/glm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

// ==============================================
// DYNAMIC SIGNAL LIGHT
// ==============================================

struct SignalDynamicLight {

    glm::vec3 position{0.0f};

    glm::vec3 direction{0.0f, 0.0f, 1.0f};

    glm::vec3 color{1.0f};

    float intensity = 0.0f;

    float range = 0.0f;

    float innerCos = 1.0f;

    float outerCos = 0.0f;
};


// ==============================================
// DYNAMIC SIGNAL LIGHT SOURCES
// ==============================================

class SignalLightSources {
public:

    static constexpr std::size_t SOURCE_COUNT =
        SignalLightGeometry::SOURCE_COUNT;

    static constexpr float INDICATOR_INTENSITY =
        3.0f;

    static constexpr float REVERSE_INTENSITY =
        8.0f;

    static constexpr float INDICATOR_RANGE =
        4.0f;

    static constexpr float REVERSE_RANGE =
        8.0f;

    static constexpr float SOFT_SOURCE_RADIUS =
        0.35f;

    static constexpr float MIN_DISTANCE =
        0.000001f;

    static constexpr float INDICATOR_INNER_ANGLE =
        30.0f;

    static constexpr float INDICATOR_OUTER_ANGLE =
        70.0f;

    static constexpr float REVERSE_INNER_ANGLE =
        25.0f;

    static constexpr float REVERSE_OUTER_ANGLE =
        60.0f;

    using LightArray = std::array<
        SignalDynamicLight,
        SOURCE_COUNT
    >;


    // ==========================================
    // LINEAR RGB LIGHT COLORS
    // ==========================================

    static glm::vec3 indicatorColor() {

        return glm::vec3(
            1.0f,
            0.35f,
            0.015f
        );
    }

    static glm::vec3 reverseColor() {

        return glm::vec3(
            0.85f,
            0.92f,
            1.0f
        );
    }


    // ==========================================
    // CREATE SIX DYNAMIC LIGHT SOURCES
    // ==========================================

    static LightArray create(
        const glm::mat4& vehicleFrame
    ) {

        const auto anchors =
            SignalLightGeometry::create(
                vehicleFrame
            );

        LightArray lights{};

        for (
            std::size_t i = 0;
            i < SOURCE_COUNT;
            ++i
        ) {

            auto& light = lights[i];

            const auto& anchor = anchors[i];

            light.position = anchor.position;

            light.direction = anchor.direction;

            // Sources 0-3: front and rear indicators.
            // Sources 4-5: reverse lights.

            const bool reverse = i >= 4;

            if (reverse) {

                light.color = reverseColor();

                light.intensity =
                    REVERSE_INTENSITY;

                light.range =
                    REVERSE_RANGE;

                light.innerCos = std::cos(
                    glm::radians(
                        REVERSE_INNER_ANGLE
                    )
                );

                light.outerCos = std::cos(
                    glm::radians(
                        REVERSE_OUTER_ANGLE
                    )
                );

            } else {

                light.color = indicatorColor();

                light.intensity =
                    INDICATOR_INTENSITY;

                light.range =
                    INDICATOR_RANGE;

                light.innerCos = std::cos(
                    glm::radians(
                        INDICATOR_INNER_ANGLE
                    )
                );

                light.outerCos = std::cos(
                    glm::radians(
                        INDICATOR_OUTER_ANGLE
                    )
                );
            }
        }

        return lights;
    }


    // ==========================================
    // SMOOTH DISTANCE ATTENUATION
    // ==========================================

    static float distanceAttenuation(
        float distance,
        float range
    ) {

        // Reject invalid numerical inputs.

        if (
            !std::isfinite(distance) ||
            !std::isfinite(range) ||
            distance < 0.0f ||
            range <= 0.0f ||
            distance >= range
        ) {
            return 0.0f;
        }

        // Use double precision intermediates.
        // Equivalent to:
        //
        // cutoff = max(0, 1 - (d / R)^4)
        //
        // attenuation =
        // cutoff^2 / (d^2 + radius^2)

        const double d = distance;

        const double r = range;

        const double radius =
            SOFT_SOURCE_RADIUS;

        const double ratio = d / r;

        const double ratio2 =
            ratio * ratio;

        const double ratio4 =
            ratio2 * ratio2;

        const double cutoff =
            std::max(
                0.0,
                1.0 - ratio4
            );

        const double denominator =
            d * d + radius * radius;

        return static_cast<float>(
            cutoff * cutoff /
            denominator
        );
    }


    // ==========================================
    // SMOOTH ANGULAR ATTENUATION
    // ==========================================

    static float angularAttenuation(
        float cosine,
        float innerCos,
        float outerCos
    ) {

        if (
            !std::isfinite(cosine) ||
            !std::isfinite(innerCos) ||
            !std::isfinite(outerCos) ||
            innerCos <= outerCos ||
            innerCos > 1.0f ||
            outerCos < -1.0f
        ) {
            return 0.0f;
        }

        cosine = std::clamp(
            cosine,
            -1.0f,
            1.0f
        );

        if (cosine >= innerCos)
            return 1.0f;

        if (cosine <= outerCos)
            return 0.0f;

        const float t =
            std::clamp(
                (cosine - outerCos) /
                (innerCos - outerCos),
                0.0f,
                1.0f
            );

        // Equivalent to GLSL smoothstep.

        return t * t * (
            3.0f - 2.0f * t
        );
    }


    // ==========================================
    // SAMPLE INCIDENT LIGHT AT WORLD POSITION
    // ==========================================

    static glm::vec3 sample(
        const SignalDynamicLight& light,
        const glm::vec3& worldPosition
    ) {

        if (
            !finiteVector(worldPosition) ||
            !finiteVector(light.position) ||
            !finiteVector(light.direction) ||
            !finiteVector(light.color) ||
            !std::isfinite(light.intensity) ||
            light.intensity <= 0.0f ||
            glm::any(
                glm::lessThan(
                    light.color,
                    glm::vec3(0.0f)
                )
            )
        ) {
            return glm::vec3(0.0f);
        }

        // Direction from the source toward
        // the illuminated surface.

        const glm::vec3 delta =
            worldPosition -
            light.position;

        const float distance =
            glm::length(delta);

        // Direction is undefined at the exact
        // source position.

        if (
            !std::isfinite(distance) ||
            distance <= MIN_DISTANCE
        ) {
            return glm::vec3(0.0f);
        }

        const float distanceFactor =
            distanceAttenuation(
                distance,
                light.range
            );

        if (distanceFactor <= 0.0f)
            return glm::vec3(0.0f);

        const glm::vec3 sampleDirection =
            delta / distance;

        // Source direction is normalized by
        // SignalLightGeometry::create().

        const float cosine =
            glm::dot(
                light.direction,
                sampleDirection
            );

        const float angularFactor =
            angularAttenuation(
                cosine,
                light.innerCos,
                light.outerCos
            );

        if (angularFactor <= 0.0f)
            return glm::vec3(0.0f);

        const glm::vec3 result =
            light.color *
            light.intensity *
            distanceFactor *
            angularFactor;

        if (!finiteVector(result))
            return glm::vec3(0.0f);

        return result;
    }

private:

    static bool finiteVector(
        const glm::vec3& value
    ) {

        return
            std::isfinite(value.x) &&
            std::isfinite(value.y) &&
            std::isfinite(value.z);
    }
};


// =====================================
// COMPONENT: SignalLightSynchronization.hpp
// =====================================


// Integrated dependency: SignalLightSources.hpp
// Integrated dependency: SignalLampController.hpp

#include <algorithm>
#include <cmath>

class SignalLightSynchronization {
public:

    using LightArray = SignalLightSources::LightArray;

    // Create synchronized environmental light sources.
    static LightArray create(
        const glm::mat4& vehicleFrame,
        const SignalLampLevels& levels
    ) {
        auto lights =
            SignalLightSources::create(vehicleFrame);

        const float left = sanitize(levels.left);
        const float right = sanitize(levels.right);
        const float reverse = sanitize(levels.reverse);

        // Front indicators.
        lights[0].intensity *= left;
        lights[1].intensity *= right;

        // Rear indicators.
        lights[2].intensity *= left;
        lights[3].intensity *= right;

        // Reverse lights.
        lights[4].intensity *= reverse;
        lights[5].intensity *= reverse;

        return lights;
    }

    // Direct controller interface.
    static LightArray create(
        const glm::mat4& vehicleFrame,
        const SignalLampController& controller
    ) {
        return create(
            vehicleFrame,
            controller.getLevels()
        );
    }

    // Determine whether any signal light is active.
    static bool hasActiveLights(
        const LightArray& lights
    ) {
        for (const auto& light : lights) {
            if (
                std::isfinite(light.intensity) &&
                light.intensity > 0.0f
            ) {
                return true;
            }
        }

        return false;
    }

    // Calculate combined incident illumination.
    static glm::vec3 sampleCombined(
        const LightArray& lights,
        const glm::vec3& worldPosition
    ) {
        glm::vec3 result(0.0f);

        for (const auto& light : lights) {

            result += SignalLightSources::sample(
                light,
                worldPosition
            );
        }

        return result;
    }

private:

    static float sanitize(float value) {

        if (!std::isfinite(value))
            return 0.0f;

        return std::clamp(
            value,
            0.0f,
            1.0f
        );
    }
};


// =====================================
// COMPONENT: VehicleHeadlightLighting.hpp
// =====================================


// Integrated dependency: HeadlightBeams.hpp
#include "Rendering.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

namespace VehicleHeadlightLighting {

inline void disable(const Shader& shader) {
    shader.setBool("uVehicleHeadlightsEnabled", false);
}

inline std::array<SpotLight, 2> upload(
    const Shader& shader,
    const glm::mat4& vehicleFrame,
    HeadlampLevels levels
) {
    auto beams = HeadlightBeams::create(vehicleFrame, levels);

    glm::vec3 up = glm::normalize(glm::vec3(
        vehicleFrame * glm::vec4(0.0f, 1.0f, 0.0f, 0.0f)
    ));

    shader.setVec3("uBeamUp", up);
    shader.setBool("uVehicleHeadlightsEnabled", true);

    for (int i = 0; i < 2; ++i) {
        const auto& beam = beams[i];

        const std::string prefix =
            "uVehicleHeadlights[" + std::to_string(i) + "]";

        glm::vec3 radiance = beam.enabled
            ? beam.color * beam.intensity
            : glm::vec3(0.0f);

        shader.setVec3(prefix + ".position", beam.position);
        shader.setVec3(prefix + ".direction", beam.direction);
        shader.setVec3(prefix + ".radiance", radiance);
        shader.setFloat(prefix + ".range", beam.range);
    }

    return beams;
}

// Verify actual GPU uniforms, not just CPU values.
inline void verifyUpload(
    const Shader& shader,
    const std::array<SpotLight, 2>& beams
) {
    GLuint program = shader.getID();

    auto readVector = [&](const std::string& name) {
        GLint location = glGetUniformLocation(
            program, name.c_str()
        );

        if (location < 0)
            throw std::runtime_error("Missing uniform: " + name);

        GLfloat values[3]{};
        glGetUniformfv(program, location, values);

        return glm::vec3(values[0], values[1], values[2]);
    };

    auto requireVector = [&](
        const std::string& name, const glm::vec3& expected
    ) {
        glm::vec3 actual = readVector(name);

        float tolerance =
            0.0001f * std::max(1.0f, glm::length(expected));

        if (glm::length(actual - expected) > tolerance)
            throw std::runtime_error("GPU uniform mismatch: " + name);

        return actual;
    };

    std::cout << "\n========== HEADLIGHT GPU VERIFICATION ==========\n";

    for (int i = 0; i < 2; ++i) {
        const auto& beam = beams[i];

        std::string prefix =
            "uVehicleHeadlights[" + std::to_string(i) + "]";

        requireVector(prefix + ".position", beam.position);
        requireVector(prefix + ".direction", beam.direction);

        glm::vec3 expectedRadiance = beam.enabled
            ? beam.color * beam.intensity
            : glm::vec3(0.0f);

        glm::vec3 actualRadiance = requireVector(
            prefix + ".radiance", expectedRadiance
        );

        GLint location = glGetUniformLocation(
            program, (prefix + ".range").c_str()
        );

        if (location < 0)
            throw std::runtime_error("Missing headlight range uniform");

        GLfloat range = 0.0f;
        glGetUniformfv(program, location, &range);

        if (std::abs(range - beam.range) > 0.0001f)
            throw std::runtime_error("GPU headlight range mismatch");

        std::cout
            << (i == 0 ? "Positive-X" : "Negative-X")
            << " | Radiance: "
            << actualRadiance.x << ", "
            << actualRadiance.y << ", "
            << actualRadiance.z
            << " | Range: " << range << " m\n";
    }

    std::cout
        << "Headlight GPU uniform verification: PASSED\n"
        << "================================================\n";
}

} // namespace VehicleHeadlightLighting


// =====================================
// COMPONENT: VehicleRearLighting.hpp
// =====================================


// Integrated dependency: RearLightSynchronization.hpp
#include "Rendering.hpp"

#include <glad/gl.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

namespace VehicleRearLighting {

using LightArray = RearLightSynchronization::LightArray;

// ==================================================
// DISABLE DYNAMIC REAR ILLUMINATION
// ==================================================

inline void disable(const Shader& shader) {
    shader.setBool(
        "uVehicleRearLightsEnabled", false
    );
}

// ==================================================
// UPLOAD WORLD-SPACE REAR LIGHT SOURCES
// ==================================================

inline LightArray upload(
    const Shader& shader,
    const glm::mat4& vehicleFrame,
    RearLampLevels levels
) {
    const auto lights =
        RearLightSynchronization::create(
            vehicleFrame, levels
        );

    shader.setBool(
        "uVehicleRearLightsEnabled",
        RearLightSynchronization::hasActiveLights(lights)
    );

    for (std::size_t i = 0; i < lights.size(); ++i) {
        const auto& light = lights[i];

        const std::string prefix =
            "uVehicleRearLights[" +
            std::to_string(i) + "]";

        const glm::vec3 radiance =
            light.color * light.intensity;

        shader.setVec3(
            prefix + ".position",
            light.position
        );

        shader.setVec3(
            prefix + ".direction",
            light.direction
        );

        shader.setVec3(
            prefix + ".radiance",
            radiance
        );

        shader.setFloat(
            prefix + ".range",
            light.range
        );

        shader.setFloat(
            prefix + ".innerCos",
            light.innerCos
        );

        shader.setFloat(
            prefix + ".outerCos",
            light.outerCos
        );
    }

    return lights;
}

// ==================================================
// VERIFY ACTUAL GPU UNIFORM VALUES
// ==================================================

inline void verifyUpload(
    const Shader& shader,
    const LightArray& lights
) {
    const GLuint program = shader.getID();

    auto getLocation = [&](const std::string& name) {
        const GLint location =
            glGetUniformLocation(
                program, name.c_str()
            );

        if (location < 0) {
            throw std::runtime_error(
                "Missing rear-light uniform: " + name
            );
        }

        return location;
    };

    auto requireVector = [&](
        const std::string& name,
        const glm::vec3& expected
    ) {
        GLfloat values[3]{};

        glGetUniformfv(
            program,
            getLocation(name),
            values
        );

        const glm::vec3 actual(
            values[0], values[1], values[2]
        );

        const float tolerance =
            0.0001f *
            std::max(1.0f, glm::length(expected));

        const float error =
            glm::length(actual - expected);

        if (
            !std::isfinite(error) ||
            error > tolerance
        ) {
            throw std::runtime_error(
                "Rear GPU vector mismatch: " + name
            );
        }
    };

    auto requireFloat = [&](
        const std::string& name,
        float expected
    ) {
        GLfloat actual = 0.0f;

        glGetUniformfv(
            program,
            getLocation(name),
            &actual
        );

        if (
            !std::isfinite(actual) ||
            std::abs(actual - expected) > 0.0001f
        ) {
            throw std::runtime_error(
                "Rear GPU scalar mismatch: " + name
            );
        }
    };

    GLint enabled = 0;

    glGetUniformiv(
        program,
        getLocation("uVehicleRearLightsEnabled"),
        &enabled
    );

    const bool expectedEnabled =
        RearLightSynchronization::hasActiveLights(
            lights
        );

    if ((enabled != 0) != expectedEnabled) {
        throw std::runtime_error(
            "Rear GPU enable state mismatch"
        );
    }

    std::cout
        << "\n========== REAR LIGHT GPU VERIFICATION ==========\n"
        << "Environmental illumination: "
        << (expectedEnabled ? "ON" : "OFF")
        << '\n';

    for (std::size_t i = 0; i < lights.size(); ++i) {
        const auto& light = lights[i];

        const std::string prefix =
            "uVehicleRearLights[" +
            std::to_string(i) + "]";

        requireVector(
            prefix + ".position",
            light.position
        );

        requireVector(
            prefix + ".direction",
            light.direction
        );

        requireVector(
            prefix + ".radiance",
            light.color * light.intensity
        );

        requireFloat(
            prefix + ".range",
            light.range
        );

        requireFloat(
            prefix + ".innerCos",
            light.innerCos
        );

        requireFloat(
            prefix + ".outerCos",
            light.outerCos
        );

        std::cout
            << RearLightGeometry::name(
                static_cast<RearLightSource>(i)
            )
            << " | Intensity: "
            << light.intensity
            << " | Range: "
            << light.range
            << " m\n";
    }

    std::cout
        << "GPU uniform fields verified: 31/31\n"
        << "Rear light GPU uniform verification: PASSED\n"
        << "=================================================\n";
}

} // namespace VehicleRearLighting


// =====================================
// COMPONENT: VehicleSignalLighting.hpp
// =====================================


// Integrated dependency: SignalLightSynchronization.hpp
#include "Rendering.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

namespace VehicleSignalLighting {

using LightArray = SignalLightSynchronization::LightArray;

// ==============================================
// DISABLE ENVIRONMENTAL SIGNAL LIGHTING
// ==============================================

inline void disable(const Shader& shader) {

    shader.setBool(
        "uVehicleSignalLightsEnabled",
        false
    );
}

// ==============================================
// UPLOAD SIX SYNCHRONIZED LIGHT SOURCES
// ==============================================

inline LightArray upload(
    const Shader& shader,
    const glm::mat4& vehicleFrame,
    const SignalLampLevels& levels
) {
    const auto lights =
        SignalLightSynchronization::create(
            vehicleFrame,
            levels
        );

    shader.setBool(
        "uVehicleSignalLightsEnabled",
        SignalLightSynchronization::hasActiveLights(
            lights
        )
    );

    for (std::size_t i = 0; i < lights.size(); ++i) {

        const auto& light = lights[i];

        const std::string prefix =
            "uVehicleSignalLights[" +
            std::to_string(i) + "]";

        shader.setVec3(
            prefix + ".position",
            light.position
        );

        shader.setVec3(
            prefix + ".direction",
            light.direction
        );

        shader.setVec3(
            prefix + ".radiance",
            light.color * light.intensity
        );

        shader.setFloat(
            prefix + ".range",
            light.range
        );

        shader.setFloat(
            prefix + ".innerCos",
            light.innerCos
        );

        shader.setFloat(
            prefix + ".outerCos",
            light.outerCos
        );
    }

    return lights;
}

// ==============================================
// ACTUAL GPU UNIFORM VERIFICATION
// ==============================================

inline void verifyUpload(
    const Shader& shader,
    const LightArray& lights
) {
    const GLuint program = shader.getID();

    int verified = 0;

    auto location = [&](const std::string& name) {

        const GLint result =
            glGetUniformLocation(
                program,
                name.c_str()
            );

        if (result < 0) {
            throw std::runtime_error(
                "Missing signal GPU uniform: " + name
            );
        }

        return result;
    };

    auto requireFloat = [&](
        const std::string& name,
        float expected
    ) {
        GLfloat actual = 0.0f;

        glGetUniformfv(
            program,
            location(name),
            &actual
        );

        if (
            !std::isfinite(actual) ||
            std::abs(actual - expected) > 0.0001f
        ) {
            throw std::runtime_error(
                "Signal GPU scalar mismatch: " + name
            );
        }

        ++verified;
    };

    auto requireVector = [&](
        const std::string& name,
        const glm::vec3& expected
    ) {
        GLfloat values[3]{};

        glGetUniformfv(
            program,
            location(name),
            values
        );

        const glm::vec3 actual(
            values[0],
            values[1],
            values[2]
        );

        const float error =
            glm::length(actual - expected);

        if (
            !std::isfinite(error) ||
            error > 0.0001f
        ) {
            throw std::runtime_error(
                "Signal GPU vector mismatch: " + name
            );
        }

        ++verified;
    };

    // Verify the global enable state.

    GLint enabled = 0;

    glGetUniformiv(
        program,
        location("uVehicleSignalLightsEnabled"),
        &enabled
    );

    const bool expectedEnabled =
        SignalLightSynchronization::hasActiveLights(
            lights
        );

    if ((enabled != 0) != expectedEnabled) {

        throw std::runtime_error(
            "Signal GPU enable-state mismatch"
        );
    }

    ++verified;

    std::cout
        << "\n========== SIGNAL GPU VERIFICATION ==========\n"
        << "Environmental illumination: "
        << (expectedEnabled ? "ON" : "OFF")
        << '\n';

    // Verify every field of all six sources.

    for (std::size_t i = 0; i < lights.size(); ++i) {

        const auto& light = lights[i];

        const std::string prefix =
            "uVehicleSignalLights[" +
            std::to_string(i) + "]";

        requireVector(
            prefix + ".position",
            light.position
        );

        requireVector(
            prefix + ".direction",
            light.direction
        );

        requireVector(
            prefix + ".radiance",
            light.color * light.intensity
        );

        requireFloat(
            prefix + ".range",
            light.range
        );

        requireFloat(
            prefix + ".innerCos",
            light.innerCos
        );

        requireFloat(
            prefix + ".outerCos",
            light.outerCos
        );

        std::cout
            << SignalLightGeometry::name(
                static_cast<SignalLightSource>(i)
            )
            << " | Intensity: "
            << light.intensity
            << " | Range: "
            << light.range
            << " m\n";
    }

    std::cout
        << "GPU uniform fields verified: "
        << verified << "/37\n"
        << "Signal light GPU uniform verification: PASSED\n"
        << "=============================================\n";
}

} // namespace VehicleSignalLighting


// =====================================
// COMPONENT: VehicleExteriorLighting.hpp
// =====================================


// Integrated dependency: VehicleHeadlightLighting.hpp
// Integrated dependency: VehicleRearLighting.hpp
// Integrated dependency: VehicleSignalLighting.hpp

#include <cmath>
#include <cstddef>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>
#include <string>

namespace VehicleExteriorLighting {

// ==============================================
// EXTERIOR LIGHT ARRAY STATES
// ==============================================

struct Flags {

    bool head = false;
    bool rear = false;
    bool signal = false;
};


// ==============================================
// UNIFIED GROUND LIGHTING INPUT
// ==============================================

struct GroundInput {

    bool headEnabled = false;
    bool rearEnabled = false;
    bool signalEnabled = false;

    bool signalSpillOff = false;

    HeadlampLevels head{};
    RearLampLevels rear{};
    RearLampLevels rearTargets{};
    SignalLampLevels signal{};
};


// ==============================================
// DISABLE ALL EXTERIOR ENVIRONMENTAL LIGHTING
// ==============================================

inline void disable(const Shader& shader) {

    VehicleHeadlightLighting::disable(shader);

    VehicleRearLighting::disable(shader);

    VehicleSignalLighting::disable(shader);
}


// ==============================================
// UNIFIED EXTERIOR GROUND LIGHTING
// ==============================================

inline Flags uploadGround(

    const Shader& shader,

    const glm::mat4& frame,

    const GroundInput& in,

    bool& verifyHead,

    RearLampLevels& lastRear,

    unsigned int& verifiedSignals

) {

    Flags flags{};

    // ==========================================
    // HEADLIGHT ILLUMINATION
    // ==========================================

    if (in.headEnabled) {

        const auto beams =
            VehicleHeadlightLighting::upload(
                shader,
                frame,
                in.head
            );

        // Existing headlight uploader enables
        // the array even when its radiances are zero.

        flags.head = true;

        if (verifyHead) {

            VehicleHeadlightLighting::verifyUpload(
                shader,
                beams
            );

            verifyHead = false;
        }

    } else {

        VehicleHeadlightLighting::disable(shader);
    }


    // ==========================================
    // REAR ENVIRONMENTAL ILLUMINATION
    // ==========================================

    if (in.rearEnabled) {

        const auto lights =
            VehicleRearLighting::upload(
                shader,
                frame,
                in.rear
            );

        flags.rear =
            in.rear.tail > 0.0f ||
            in.rear.brake > 0.0f;

        const bool settled =

            std::abs(
                in.rear.tail - in.rearTargets.tail
            ) < 0.00001f &&

            std::abs(
                in.rear.brake - in.rearTargets.brake
            ) < 0.00001f;

        const bool changed =

            std::abs(
                in.rear.tail - lastRear.tail
            ) > 0.00001f ||

            std::abs(
                in.rear.brake - lastRear.brake
            ) > 0.00001f;

        if (settled && changed) {

            VehicleRearLighting::verifyUpload(
                shader,
                lights
            );

            lastRear = in.rear;

            std::cout

                << "Rear spill settled: tail="
                << in.rear.tail

                << " brake="
                << in.rear.brake

                << '\n';
        }

    } else {

        VehicleRearLighting::disable(shader);
    }


    // ==========================================
    // INDICATOR AND REVERSE ILLUMINATION
    // ==========================================

    if (in.signalEnabled) {

        const auto gpuLevels =

            in.signalSpillOff
            ? SignalLampLevels{}
            : in.signal;

        const auto lights =
            VehicleSignalLighting::upload(
                shader,
                frame,
                gpuLevels
            );

        flags.signal =

            gpuLevels.left > 0.0f ||

            gpuLevels.right > 0.0f ||

            gpuLevels.reverse > 0.0f;

        // Preserve verification of each distinct
        // signal state once per execution.

        const unsigned int state =

            (in.signal.left > 0.0f ? 1u : 0u) |

            (in.signal.right > 0.0f ? 2u : 0u) |

            (in.signal.reverse > 0.0f ? 4u : 0u);

        const unsigned int bit = 1u << state;

        if ((verifiedSignals & bit) == 0u) {

            std::cout

                << "\nSignal controller levels:"

                << " left=" << in.signal.left

                << " right=" << in.signal.right

                << " reverse=" << in.signal.reverse

                << '\n';

            VehicleSignalLighting::verifyUpload(
                shader,
                lights
            );

            verifiedSignals |= bit;
        }

    } else {

        VehicleSignalLighting::disable(shader);
    }

    return flags;
}


// ==============================================
// OPTIONAL GPU RENDER-PASS AUDIT
// ==============================================

class Audit {

public:

    explicit Audit(bool enabled)

        : enabled_(enabled) {

        if (enabled_) {

            std::cout

                << "Exterior render-pass audit: ENABLED\n";
        }
    }


    // ==========================================
    // VERIFY ACTUAL GPU PASS STATE
    // ==========================================

    void check(

        const Shader& shader,

        Flags expected,

        const char* pass

    ) {

        if (!enabled_)
            return;

        GLint current = 0;

        glGetIntegerv(
            GL_CURRENT_PROGRAM,
            &current
        );

        if (
            static_cast<GLuint>(current)
                != shader.getID()
        ) {

            throw std::runtime_error(

                std::string(pass) +
                ": wrong shader program"
            );
        }

        verifyFlag(

            shader,

            "uVehicleHeadlightsEnabled",

            expected.head,

            pass
        );

        verifyFlag(

            shader,

            "uVehicleRearLightsEnabled",

            expected.rear,

            pass
        );

        verifyFlag(

            shader,

            "uVehicleSignalLightsEnabled",

            expected.signal,

            pass
        );

        ++checks_[pass];
    }


    // ==========================================
    // RECORD CAMERA AND RENDERING STATE
    // ==========================================

    void recordFrame(

        const std::string& camera,

        bool pbr,

        Flags flags,

        bool shadow

    ) {

        if (!enabled_)
            return;

        ++frames_;

        const std::string key =

            camera +

            " | " +

            (pbr ? "PBR" : "Basic") +

            " | headArray=" +
            std::to_string(flags.head) +

            " rearArray=" +
            std::to_string(flags.rear) +

            " signalArray=" +
            std::to_string(flags.signal) +

            " | shadow=" +
            std::to_string(shadow);

        // Report each distinct combination once,
        // rather than printing every frame.

        if (states_.insert(key).second) {

            std::cout

                << "Exterior audit state: "

                << key

                << '\n';
        }
    }


    // ==========================================
    // FINAL AUDIT SUMMARY
    // ==========================================

    void report() const {

        if (!enabled_)
            return;

        std::cout

            << "\nExterior audited frames: "

            << frames_

            << '\n';

        for (const auto& entry : checks_) {

            std::cout

                << "Exterior audit "

                << entry.first

                << ": "

                << entry.second

                << '\n';
        }

        std::cout

            << "Exterior distinct render states: "

            << states_.size()

            << '\n';

        if (

            frames_ == 0 ||

            count("ground") != frames_ ||

            count("after-ground") != frames_ ||

            count("after-vehicle") != frames_ ||

            count("shadow") > frames_

        ) {

            throw std::runtime_error(

                "Incomplete exterior pass audit"
            );
        }

        std::cout

            << "EXTERIOR RENDER-PASS AUDIT PASSED\n";
    }


private:

    std::size_t count(const char* pass) const {

        const auto it = checks_.find(pass);

        return it == checks_.end()
            ? 0
            : it->second;
    }


    static void verifyFlag(

        const Shader& shader,

        const char* name,

        bool expected,

        const char* pass

    ) {

        const GLint location =
            glGetUniformLocation(
                shader.getID(),
                name
            );

        if (location < 0) {

            throw std::runtime_error(

                std::string(
                    "Missing exterior uniform: "
                ) + name
            );
        }

        GLint actual = 0;

        glGetUniformiv(

            shader.getID(),

            location,

            &actual
        );

        if ((actual != 0) != expected) {

            throw std::runtime_error(

                std::string(pass) +

                ": exterior uniform mismatch: " +

                name
            );
        }
    }


    bool enabled_;

    std::size_t frames_ = 0;

    std::map<std::string, std::size_t> checks_;

    std::set<std::string> states_;
};

} // namespace VehicleExteriorLighting


// =====================================
// COMPONENT: VehicleInteriorLighting.hpp
// =====================================


#include <algorithm>
#include <cmath>
#include <string_view>

namespace VehicleInteriorLighting {

// Restrict illumination to the actual interior
// material groups and cockpit steering geometry.

inline bool receiver(
    std::string_view name,
    bool cockpit,
    bool unlit,
    int alphaMode
) {
    return !unlit && alphaMode != 2 &&
        (
            cockpit ||

            name ==
                "bBMW_M2Competition_2018InteriorA_Material1" ||

            name ==
                "bBMW_M2Competition_2018InteriorTillingColourZoneA_Material1"
        );
}


// Reuse the existing headlight intensity transitions.

inline float level(float posX, float negX) {

    auto valid = [](float x) {

        return std::isfinite(x)
            ? std::clamp(x, 0.0f, 1.0f)
            : 0.0f;
    };

    return 0.5f * (
        valid(posX) +
        valid(negX)
    );
}

} // namespace VehicleInteriorLighting


// =====================================
// COMPONENT: VehicleLightingDecision.hpp
// =====================================


// Integrated dependency: SignalLampController.hpp
#include <cmath>

// ==============================================
// VEHICLE GEAR STATE
// ==============================================

enum class VehicleLightingGear {
    Park,
    Neutral,
    Forward,
    Reverse
};

// ==============================================
// INPUT VEHICLE AND ENVIRONMENT STATE
// ==============================================

struct VehicleLightingState {

    float ambientBrightness = 1.0f;

    float visibilityMeters = 1000.0f;

    bool brakeApplied = false;

    VehicleLightingGear gear =
        VehicleLightingGear::Park;

    TurnSignalRequest turnRequest =
        TurnSignalRequest::Off;

    bool hazardRequested = false;

    bool emergency = false;

    bool paused = false;
};

// ==============================================
// AUTOMATIC LIGHTING OUTPUT TARGETS
// ==============================================

struct VehicleLightingTargets {

    bool headlights = false;

    bool taillights = false;

    bool brake = false;

    TurnSignalRequest turn =
        TurnSignalRequest::Off;

    bool hazards = false;

    bool reverse = false;
};

// ==============================================
// AUTOMATIC VEHICLE LIGHTING DECISION
// ==============================================

class VehicleLightingDecision {
public:

    static constexpr float DARK_ON = 0.25f;

    static constexpr float DARK_OFF = 0.35f;

    static constexpr float VISIBILITY_ON = 100.0f;

    static constexpr float VISIBILITY_OFF = 150.0f;

    VehicleLightingTargets update(
        const VehicleLightingState& state
    ) {

        // Preserve decisions while paused.

        if (state.paused)
            return targets_;

        const float brightness =
            state.ambientBrightness;

        const float visibility =
            state.visibilityMeters;

        // ======================================
        // AUTOMATIC DARKNESS DETECTION
        // ======================================

        // Invalid sensor values fail toward lights ON.

        if (
            !std::isfinite(brightness) ||
            brightness < 0.0f ||
            brightness > 1.0f
        ) {

            darknessRequired_ = true;

        } else if (brightness <= DARK_ON) {

            darknessRequired_ = true;

        } else if (brightness >= DARK_OFF) {

            darknessRequired_ = false;
        }

        // ======================================
        // AUTOMATIC VISIBILITY DETECTION
        // ======================================

        if (
            !std::isfinite(visibility) ||
            visibility < 0.0f
        ) {

            visibilityRequired_ = true;

        } else if (visibility <= VISIBILITY_ON) {

            visibilityRequired_ = true;

        } else if (visibility >= VISIBILITY_OFF) {

            visibilityRequired_ = false;
        }

        // ======================================
        // HEADLIGHTS AND TAILLIGHTS
        // ======================================

        const bool exteriorRequired =
            darknessRequired_ ||
            visibilityRequired_;

        targets_.headlights = exteriorRequired;

        targets_.taillights = exteriorRequired;

        // ======================================
        // BRAKE AND REVERSE LIGHTS
        // ======================================

        targets_.brake = state.brakeApplied;

        targets_.reverse =
            state.gear == VehicleLightingGear::Reverse;

        // ======================================
        // TURN INDICATOR REQUEST
        // ======================================

        // Preserve the requested turn while hazards
        // override it. SignalLampController already
        // implements the hazard priority.

        switch (state.turnRequest) {

            case TurnSignalRequest::Left:

            case TurnSignalRequest::Right:

                targets_.turn = state.turnRequest;

                break;

            default:

                targets_.turn =
                    TurnSignalRequest::Off;

                break;
        }

        // ======================================
        // HAZARD AND EMERGENCY LIGHTS
        // ======================================

        targets_.hazards =
            state.hazardRequested ||
            state.emergency;

        return targets_;
    }

    // ==========================================
    // READ CURRENT LIGHTING TARGETS
    // ==========================================

    VehicleLightingTargets getTargets() const {

        return targets_;
    }

    // ==========================================
    // RESET ALL DECISIONS
    // ==========================================

    void reset() {

        darknessRequired_ = false;

        visibilityRequired_ = false;

        targets_ = VehicleLightingTargets{};
    }

private:

    bool darknessRequired_ = false;

    bool visibilityRequired_ = false;

    VehicleLightingTargets targets_{};
};


// =====================================
// COMPONENT: VehicleLightingManager.hpp
// =====================================


// Integrated dependency: VehicleLightingDecision.hpp
// Integrated dependency: HeadlampController.hpp
// Integrated dependency: RearLampController.hpp

#include <algorithm>
#include <cmath>

// ==============================================
// UNIFIED VEHICLE LIGHTING SNAPSHOT
// ==============================================

struct VehicleLightingSnapshot {

    VehicleLightingTargets targets{};

    HeadlampLevels headlamps{};

    RearLampLevels rearLamps{};

    SignalLampLevels signals{};

    SignalMode signalMode = SignalMode::Off;

    bool paused = false;
};

// ==============================================
// CENTRALIZED VEHICLE LIGHTING MANAGER
// ==============================================

// Backend exposes the existing Model lighting API.
// It must outlive this manager.

template<class Backend>
class VehicleLightingManager {
public:

    explicit VehicleLightingManager(
        Backend& vehicle
    )
        : vehicle_(vehicle) {}

    VehicleLightingManager(
        const VehicleLightingManager&
    ) = delete;

    VehicleLightingManager& operator=(
        const VehicleLightingManager&
    ) = delete;

    // ==========================================
    // CENTRALIZED FRAME UPDATE
    // ==========================================

    VehicleLightingSnapshot update(
        const VehicleLightingState& state,
        double deltaTime
    ) {

        paused_ = state.paused;

        // Freeze all controller updates and
        // preserve previous lighting decisions.

        if (paused_)
            return getSnapshot();

        // Evaluate automatic lighting decisions.

        const auto targets =
            decision_.update(state);

        const float head =
            targets.headlights ? 1.0f : 0.0f;

        // ======================================
        // APPLY HEADLIGHT TARGETS
        // ======================================

        vehicle_.setHeadlampTargets(
            head,
            head
        );

        // ======================================
        // APPLY TAIL AND BRAKE TARGETS
        // ======================================

        vehicle_.setRearLampDrivingState(
            targets.taillights,
            targets.brake
        );

        // ======================================
        // APPLY SIGNAL AND REVERSE TARGETS
        // ======================================

        vehicle_.setSignalDrivingState(
            targets.turn,
            targets.hazards,
            targets.reverse
        );

        // ======================================
        // VALIDATE DELTA TIME
        // ======================================

        const double dt =
            std::isfinite(deltaTime) &&
            deltaTime > 0.0
            ? deltaTime
            : 0.0;

        // One second is sufficient to settle
        // all existing intensity transitions.
        //
        // Clamp before converting double to float.

        const float fadeDt =
            static_cast<float>(
                std::min(dt, 1.0)
            );

        // ======================================
        // UPDATE EXISTING CONTROLLERS ONCE
        // ======================================

        vehicle_.updateHeadlamps(fadeDt);

        vehicle_.updateRearLamps(fadeDt);

        // Preserve full simulation delta time
        // for correct signal blinking phase.

        vehicle_.updateSignalLamps(dt);

        return getSnapshot();
    }

    // ==========================================
    // READ UNIFIED LIGHTING SNAPSHOT
    // ==========================================

    VehicleLightingSnapshot getSnapshot() const {

        return {

            decision_.getTargets(),

            vehicle_.getHeadlampLevels(),

            vehicle_.getRearLampLevels(),

            vehicle_.getSignalLampLevels(),

            vehicle_.getSignalLampMode(),

            paused_
        };
    }

private:

    // Non-owning reference to existing vehicle.
    // No duplicate lighting controllers.

    Backend& vehicle_;

    VehicleLightingDecision decision_;

    bool paused_ = false;
};
