#pragma once

// =====================================
// NEONDRIVE MODULE: VehicleModel.hpp
// =====================================


// =====================================
// COMPONENT: Model.hpp
// =====================================


#include "Rendering.hpp"
#include "Environment.hpp"
#include "Rendering.hpp"
#include "Lighting.hpp"
#include "Lighting.hpp"
#include "Lighting.hpp"
#include <cmath>
#include "Lighting.hpp"

#include <glm/glm.hpp>
#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <string_view>
#include <cmath>
#include <vector>

class Model {
public:

    // ==============================================
    // PHASE 6.5.5.4 SIGNAL MATERIAL BINDING
    // ==============================================

    void setSignalDrivingState(
        TurnSignalRequest turn,
        bool hazards,
        bool reverse
    ) {
        initializeSignalLampBindings();

        if (!hasIndependentSignalLamps())
            return;

        signalLampController.setDrivingState(
            turn, hazards, reverse
        );

        // Apply immediately when the requested
        // vehicle state changes.
        applySignalLampLevels();
    }

    void updateSignalLamps(double deltaTime) {

        if (
            !signalLampBindingsInitialized ||
            !hasIndependentSignalLamps()
        ) {
            return;
        }

        signalLampController.update(deltaTime);

        applySignalLampLevels();
    }

    SignalLampLevels getSignalLampLevels() const {
        return signalLampController.getLevels();
    }

    SignalMode getSignalLampMode() const {
        return signalLampController.getMode();
    }

    std::array<std::size_t, 6>
    getSignalLampBindingCounts() const {

        std::array<std::size_t, 6> counts{};

        for (
            std::size_t i = 0;
            i < counts.size();
            ++i
        ) {
            counts[i] =
                signalLampBindings[i].size();
        }

        return counts;
    }

    bool hasIndependentSignalLamps() const {

        if (!signalLampBindingsInitialized)
            return false;

        for (const auto& group : signalLampBindings) {

            if (group.empty())
                return false;
        }

        return true;
    }

    // Read actual material strengths for diagnostics.
    // Includes named materials even if they cannot bind.

    std::array<std::vector<float>, 6>
    getSignalLampMaterialStrengths() const {

        std::array<std::vector<float>, 6> result{};

        for (const auto& part : parts) {

            const int group =
                identifySignalLampGroup(
                    part.material.name
                );

            if (group < 0)
                continue;

            result[
                static_cast<std::size_t>(group)
            ].push_back(
                part.material.emissiveStrength
            );
        }

        return result;
    }

    // Diagnostic snapshot of every non-signal
    // material's emissive strength.

    std::vector<float>
    getNonSignalMaterialStrengths() const {

        std::vector<float> result;

        for (const auto& part : parts) {

            if (
                identifySignalLampGroup(
                    part.material.name
                ) < 0
            ) {
                result.push_back(
                    part.material.emissiveStrength
                );
            }
        }

        return result;
    }

    explicit Model(const std::string& filePath);

    Model(const Model&) = delete;
    Model& operator=(const Model&) = delete;

    std::size_t getInteriorReceiverCount() const {
        std::size_t count = 0;

        for (const auto& part : parts) {

            const auto& mat = part.material;

            if (VehicleInteriorLighting::receiver(
                    mat.name, part.cockpitSteering,
                    mat.unlit, mat.alphaMode))
                ++count;
        }

        return count;
    }

    void setBurnt(bool value) { burnt_ = value; }

    void draw(
        const Shader& shader,
        const glm::mat4& rootTransform,
        const glm::vec3& cameraPosition
    ) const;

    glm::mat4 getNormalizationMatrix(float targetLength) const;
    glm::vec3 getOriginalDimensions() const;
    std::size_t getMeshCount() const;

    // PHASE 7 WHEEL ROLLING
    void configureWheelRolling(float scale);
    void advanceWheelRoll(double distance);
    void setSteeringAngle(float angleDegrees);
    float getSteeringAngle() const;
    bool hasSteerableWheels() const;

    bool hasCockpitSteering() const;
    float getCockpitSteeringAngle() const;
    void setCockpitSteeringInput(float angleDegrees);

    // ==============================================
    // FRONT HEADLAMP CONTROL
    // ==============================================

    void setHeadlampTargets(float posX, float negX) {
        initializeHeadlampBindings();
        headlampController.setTargets({posX, negX});
    }

    void updateHeadlamps(float deltaTime) {
        if (!headlampBindingsInitialized)
            return;

        headlampController.update(deltaTime);
        applyHeadlampLevels();
    }

    HeadlampLevels getHeadlampLevels() const {
        return headlampController.getLevels();
    }

    HeadlampLevels getHeadlampTargets() const {
        return headlampController.getTargets();
    }

    std::array<std::size_t, 2> getHeadlampBindingCounts() const {
        return {
            headlampBindings[0].size(),
            headlampBindings[1].size()
        };
    }

    bool hasIndependentHeadlamps() const {
        return !headlampBindings[0].empty() &&
               !headlampBindings[1].empty();
    }

    // ==============================================
    // PHASE 6.5.4.3.2: REAR-LAMP CONTROL
    // ==============================================

    void setRearLampTargets(float tail, float brake) {
        initializeRearLampBindings();
        rearLampController.setTargets({tail, brake});
    }

    void setRearLampDrivingState(
        bool tailRequired,
        bool braking
    ) {
        initializeRearLampBindings();

        rearLampController.setDrivingState(
            tailRequired, braking
        );
    }

    void updateRearLamps(float deltaTime) {
        if (!rearLampBindingsInitialized)
            return;

        rearLampController.update(deltaTime);
        applyRearLampLevels();
    }

    RearLampLevels getRearLampLevels() const {
        return rearLampController.getLevels();
    }

    RearLampLevels getRearLampTargets() const {
        return rearLampController.getTargets();
    }

    // Binding order:
    // 0 = Positive-X taillight
    // 1 = Negative-X taillight
    // 2 = Positive-X brake light
    // 3 = Negative-X brake light
    // 4 = Central brake light

    std::array<std::size_t, 5> getRearLampBindingCounts() const {
        std::array<std::size_t, 5> counts{};

        for (std::size_t i = 0; i < counts.size(); ++i)
            counts[i] = rearLampBindings[i].size();

        return counts;
    }

    bool hasIndependentRearLamps() const {
        for (const auto& group : rearLampBindings) {
            if (group.empty())
                return false;
        }

        return true;
    }

    // Read-only diagnostics of actual material strengths.

    std::array<std::vector<float>, 5>
    getRearLampMaterialStrengths() const {
        std::array<std::vector<float>, 5> strengths;

        for (std::size_t i = 0; i < strengths.size(); ++i) {
            for (const auto& binding : rearLampBindings[i]) {
                strengths[i].push_back(
                    parts[binding.partIndex]
                        .material.emissiveStrength
                );
            }
        }

        return strengths;
    }

    std::array<std::vector<float>, 2>
    getHeadlampMaterialStrengths() const {
        std::array<std::vector<float>, 2> strengths;

        for (std::size_t i = 0; i < strengths.size(); ++i) {
            for (const auto& binding : headlampBindings[i]) {
                strengths[i].push_back(
                    parts[binding.partIndex]
                        .material.emissiveStrength
                );
            }
        }

        return strengths;
    }

private:
    enum class WheelGroup {
        None = -1,
        FrontLeft = 0,
        FrontRight = 1,
        RearLeft = 2,
        RearRight = 3
    };

    struct WheelAssembly {
        bool found = false;
        glm::vec3 pivot{0.0f};
        std::size_t meshCount = 0;
        std::size_t caliperMeshCount = 0;
        float rawRadius = 0.0f;
        double radius = 0.0;
        double roll = 0.0;
    };

    struct CockpitAssembly {
        bool pivotFound = false;
        bool axisFound = false;

        glm::vec3 pivot{0.0f};
        glm::vec3 axisPoint{0.0f};
        glm::vec3 rotationAxis{0.0f, 0.0f, -1.0f};

        std::size_t meshCount = 0;
    };

    struct PBRMaterial {
        std::string name;

        std::shared_ptr<Texture> baseColorTexture;
        std::shared_ptr<Texture> metallicRoughnessTexture;
        std::shared_ptr<Texture> normalTexture;
        std::shared_ptr<Texture> emissiveTexture;

        glm::vec4 baseColor{1.0f};

        float metallic = 1.0f;
        float roughness = 1.0f;
        float normalScale = 1.0f;

        float specularFactor = 1.0f;
        glm::vec3 specularColor{1.0f};

        glm::vec3 emissiveFactor{0.0f};
        float emissiveStrength = 1.0f;

        // X: diffuse IBL visibility
        // Y: specular IBL visibility
        // Z: direct-light visibility

        glm::vec3 lightingVisibility{1.0f};

        bool doubleSided = false;
        bool unlit = false;

        int alphaMode = 0;
        float alphaCutoff = 0.5f;
    };

    struct ModelPart {
        std::unique_ptr<Mesh> mesh;
        PBRMaterial material;

        glm::mat4 nodeTransform{1.0f};
        glm::vec3 localCenter{0.0f};
        std::string name;

        WheelGroup wheelGroup = WheelGroup::None;
        bool cockpitSteering = false;
        bool rollingWheel = false;
    };

    struct HeadlampBinding {
        std::size_t partIndex = 0;
        float originalStrength = 1.0f;
    };

    std::vector<ModelPart> parts;

    bool burnt_ = false;

    std::shared_ptr<Texture> burntTexture_;

    std::shared_ptr<Texture> fallbackMetallicRoughness;
    std::shared_ptr<Texture> fallbackNormal;
    std::shared_ptr<Texture> fallbackEmissive;

    std::array<WheelAssembly, 4> wheels{};
    CockpitAssembly cockpit{};

    float steeringAngle = 0.0f;
    float cockpitSteeringInputAngle = 0.0f;

    static constexpr float maxFrontSteering = 35.0f;
    static constexpr float maxCockpitSteering = 270.0f;
    static constexpr int emissiveTextureUnit = 6;

    glm::vec3 boundsMin{0.0f};
    glm::vec3 boundsMax{0.0f};

    // ==============================================
    // EXISTING FRONT HEADLAMP BINDINGS
    // ==============================================

    HeadlampController headlampController;

    // Index 0 = positive-X headlamp.
    // Index 1 = negative-X headlamp.

    std::array<std::vector<HeadlampBinding>, 2>
        headlampBindings{};

    bool headlampBindingsInitialized = false;

    void initializeHeadlampBindings() {
        if (headlampBindingsInitialized)
            return;

        for (std::size_t i = 0; i < parts.size(); ++i) {
            const auto& material = parts[i].material;

            int group = -1;

            if (material.name == "ND_Headlamp_PosX")
                group = 0;
            else if (material.name == "ND_Headlamp_NegX")
                group = 1;

            if (group < 0)
                continue;

            if (material.unlit ||
                material.emissiveStrength <= 0.0f ||
                !glm::any(glm::greaterThan(
                    material.emissiveFactor,
                    glm::vec3(0.0f)
                ))) {
                continue;
            }

            headlampBindings[static_cast<std::size_t>(group)]
                .push_back({
                    i,
                    material.emissiveStrength
                });
        }

        headlampBindingsInitialized = true;

        applyHeadlampLevels();
    }

    void applyHeadlampLevels() {
        HeadlampLevels levels = headlampController.getLevels();

        const std::array<float, 2> intensity = {
            levels.posX,
            levels.negX
        };

        for (std::size_t group = 0; group < 2; ++group) {
            for (const auto& binding : headlampBindings[group]) {
                parts[binding.partIndex]
                    .material.emissiveStrength =
                        binding.originalStrength *
                        intensity[group];
            }
        }
    }

    // ==============================================
    // NEW REAR-LAMP MATERIAL BINDINGS
    // ==============================================

    struct RearLampBinding {
        std::size_t partIndex = 0;
        float originalStrength = 1.0f;
    };

    inline static constexpr
    std::array<std::string_view, 5> rearLampNames = {
        "ND_Taillamp_PosX",
        "ND_Taillamp_NegX",
        "ND_Brakelamp_PosX",
        "ND_Brakelamp_NegX",
        "ND_Brakelamp_Center"
    };

    RearLampController rearLampController;

    std::array<std::vector<RearLampBinding>, 5>
        rearLampBindings{};

    bool rearLampBindingsInitialized = false;

    void initializeRearLampBindings() {
        if (rearLampBindingsInitialized)
            return;

        for (std::size_t i = 0; i < parts.size(); ++i) {
            const auto& material = parts[i].material;

            const std::string_view name(material.name);

            if (
                RearLampController::identifyMaterial(name)
                == RearLampChannel::None
            ) {
                continue;
            }

            // Register only valid emissive materials.
            if (
                material.unlit ||
                !std::isfinite(material.emissiveStrength) ||
                material.emissiveStrength <= 0.0f ||
                !glm::any(glm::greaterThan(
                    material.emissiveFactor,
                    glm::vec3(0.0f)
                ))
            ) {
                continue;
            }

            for (
                std::size_t group = 0;
                group < rearLampNames.size();
                ++group
            ) {
                if (name == rearLampNames[group]) {
                    rearLampBindings[group].push_back({
                        i,
                        material.emissiveStrength
                    });

                    break;
                }
            }
        }

        rearLampBindingsInitialized = true;

        // Runtime control begins from zero intensity.
        applyRearLampLevels();
    }

    void applyRearLampLevels() {
        for (
            std::size_t group = 0;
            group < rearLampNames.size();
            ++group
        ) {
            const auto channel =
                RearLampController::identifyMaterial(
                    rearLampNames[group]
                );

            const float level =
                rearLampController.getMultiplier(channel);

            for (const auto& binding : rearLampBindings[group]) {
                parts[binding.partIndex]
                    .material.emissiveStrength =
                        binding.originalStrength * level;
            }
        }
    }

    // ==============================================
    // EXISTING MODEL AND STEERING FUNCTIONS
    // ==============================================

    static WheelGroup identifyWheelGroup(
        const std::string& nodeName
    );

    static WheelGroup identifyCaliperGroup(
        const std::string& nodeName
    );

    static bool identifyCockpitSteering(
        const std::string& nodeName
    );

    glm::mat4 getPartTransform(const ModelPart& part) const;

private:

    // ==============================================
    // SIGNAL MATERIAL BINDING STORAGE
    // ==============================================

    struct SignalLampBinding {

        std::size_t partIndex = 0;

        float originalStrength = 1.0f;
    };

    SignalLampController signalLampController;

    // Group 0: Front indicator +X
    // Group 1: Front indicator -X
    // Group 2: Rear indicator +X
    // Group 3: Rear indicator -X
    // Group 4: Reverse lamp +X
    // Group 5: Reverse lamp -X

    std::array<
        std::vector<SignalLampBinding>,
        6
    > signalLampBindings{};

    bool signalLampBindingsInitialized = false;


    // ==============================================
    // EXACT MATERIAL NAME MATCHING
    // ==============================================

    static int identifySignalLampGroup(
        const std::string& name
    ) {

        if (name == "ND_FrontIndicator_PosX")
            return 0;

        if (name == "ND_FrontIndicator_NegX")
            return 1;

        if (name == "ND_RearIndicator_PosX")
            return 2;

        if (name == "ND_RearIndicator_NegX")
            return 3;

        if (name == "ND_ReverseLamp_PosX")
            return 4;

        if (name == "ND_ReverseLamp_NegX")
            return 5;

        return -1;
    }


    // ==============================================
    // INITIALIZE SIGNAL MATERIAL BINDINGS
    // ==============================================

    void initializeSignalLampBindings() {

        if (signalLampBindingsInitialized)
            return;

        for (
            std::size_t i = 0;
            i < parts.size();
            ++i
        ) {
            const auto& material =
                parts[i].material;

            const int group =
                identifySignalLampGroup(
                    material.name
                );

            if (group < 0)
                continue;

            // Reject materials that cannot
            // produce valid emissive lighting.

            const auto& factor =
                material.emissiveFactor;

            if (
                material.unlit ||
                !std::isfinite(
                    material.emissiveStrength
                ) ||
                material.emissiveStrength <= 0.0f ||
                !std::isfinite(factor.x) ||
                !std::isfinite(factor.y) ||
                !std::isfinite(factor.z) ||
                !glm::any(
                    glm::greaterThan(
                        factor,
                        glm::vec3(0.0f)
                    )
                )
            ) {
                continue;
            }

            signalLampBindings[
                static_cast<std::size_t>(group)
            ].push_back({
                i,
                material.emissiveStrength
            });
        }

        signalLampBindingsInitialized = true;

        // All six material groups must be available.
        // Otherwise preserve the static asset exactly.

        if (!hasIndependentSignalLamps())
            return;

        // Fully emissive assets begin with
        // runtime signal lights switched OFF.

        applySignalLampLevels();
    }


    // ==============================================
    // APPLY CONTROLLER INTENSITY LEVELS
    // ==============================================

    void applySignalLampLevels() {

        if (!hasIndependentSignalLamps())
            return;

        for (const auto& group : signalLampBindings) {

            for (const auto& binding : group) {

                auto& material =
                    parts[binding.partIndex].material;

                const auto channel =
                    SignalLampController::identifyMaterial(
                        material.name
                    );

                const float multiplier =
                    signalLampController.getMultiplier(
                        channel
                    );

                // Always calculate from the original
                // strength, never the previous frame.

                material.emissiveStrength =
                    binding.originalStrength *
                    multiplier;
            }
        }
    }


};
