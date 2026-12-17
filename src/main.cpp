#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include "Rendering.hpp"

#include "Environment.hpp"
#include "Foundation.hpp"
#include "VehicleModel.hpp"
#include "Camera.hpp"
#include "VehicleDriving.hpp"

#include "City.hpp"
#include "RoadGraph.hpp"
#include "Navigation.hpp"
#include "Audio.hpp"
#include "GameInterface.hpp"

#include "Performance.hpp"
#include "PassengerMissions.hpp"
#include "TrafficSignals.hpp"
#include "NPCTraffic.hpp"
#include "VehicleEffects.hpp"


#include "Lighting.hpp"







#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;

constexpr int WINDOW_WIDTH = 1280;
constexpr int WINDOW_HEIGHT = 720;

const std::string PROJECT_ROOT = NEONDRIVE_ROOT;
const glm::vec3 WORLD_UP(0.0f, 1.0f, 0.0f);

// ==================================================
// APPLICATION SETTINGS
// ==================================================

struct InputState {
    std::array<bool, GLFW_KEY_LAST + 1> previousKeys{};
    double scrollOffset = 0.0;
    double previousMouseX = 0.0;
    double previousMouseY = 0.0;
    bool mouseDragging = false;

    bool keyPressed(GLFWwindow* window, int key) {
        bool current = glfwGetKey(window, key) == GLFW_PRESS;
        bool pressed = current && !previousKeys[key];
        previousKeys[key] = current;
        return pressed;
    }

    bool keyDown(GLFWwindow* window, int key) const {
        return glfwGetKey(window, key) == GLFW_PRESS;
    }
};

struct RenderSettings {
    bool pbrEnabled = true;
    bool iblEnabled = true;
    bool skyboxEnabled = true;
    bool bodyRotationEnabled = true;
    bool shadowsEnabled = true;
    bool contactEnabled = true;

    float exposure = 1.0f;
    float iblStrength = 1.0f;
};

struct HeadlampRuntimeSettings {
    HeadlampLevels requested{1.0f, 1.0f};

    bool demoEnabled = false;
    bool explicitOverride = false;

    double demoElapsed = 0.0;
    int previousDemoStage = -1;
};

struct ExecutionOptions {
    std::string diagnosticDirectory;
    std::string lightingTestDirectory;
    std::string shadowTestDirectory;
    std::string contactTestDirectory;

    bool nightPreview = false;
    bool beamMotion = false;
    bool rearBrakeDemo = false;
    bool rearBrakePreview = false;
    bool rearBrakeOverride = false;

    int diagnosticCount() const {
        return static_cast<int>(!diagnosticDirectory.empty()) +
               static_cast<int>(!lightingTestDirectory.empty()) +
               static_cast<int>(!shadowTestDirectory.empty()) +
               static_cast<int>(!contactTestDirectory.empty());
    }
};

// ==================================================
// ENVIRONMENT VARIABLE CONFIGURATION
// ==================================================

std::string readEnvironmentVariable(const char* name) {
    const char* value = std::getenv(name);
    return value ? value : "";
}

bool readFlag(const char* name) {
    std::string value = readEnvironmentVariable(name);

    if (value.empty() || value == "0")
        return false;

    if (value == "1")
        return true;

    throw std::runtime_error(
        std::string(name) + " must be 0 or 1"
    );
}

float readLampLevel(const char* name, float fallback) {
    const char* raw = std::getenv(name);

    if (!raw)
        return fallback;

    std::string text(raw);
    std::size_t consumed = 0;

    float value = std::stof(text, &consumed);

    if (consumed != text.size() ||
        !std::isfinite(value) ||
        value < 0.0f || value > 1.0f) {
        throw std::runtime_error(
            std::string(name) + " must be between 0 and 1"
        );
    }

    return value;
}

ExecutionOptions loadExecutionOptions() {
    ExecutionOptions options;

    options.diagnosticDirectory =
        readEnvironmentVariable("NEONDRIVE_DIAGNOSTICS");

    options.lightingTestDirectory =
        readEnvironmentVariable("NEONDRIVE_LIGHTING_TEST");

    options.shadowTestDirectory =
        readEnvironmentVariable("NEONDRIVE_SHADOW_TEST");

    options.contactTestDirectory =
        readEnvironmentVariable("NEONDRIVE_CONTACT_TEST");

    options.nightPreview = readFlag("NEONDRIVE_NIGHT_PREVIEW");
    options.beamMotion = readFlag("NEONDRIVE_BEAM_MOTION");
    options.rearBrakeDemo = readFlag("NEONDRIVE_REAR_BRAKE_DEMO");
    options.rearBrakeOverride =
        std::getenv("NEONDRIVE_REAR_BRAKE") != nullptr;
    options.rearBrakePreview = readFlag("NEONDRIVE_REAR_BRAKE");

    if (options.rearBrakeDemo && options.rearBrakeOverride)
        throw std::runtime_error(
            "Select either the rear brake demo or fixed brake preview"
        );

    if (options.diagnosticCount() > 0 &&
        (options.rearBrakeDemo || options.rearBrakeOverride))
        throw std::runtime_error(
            "Rear brake previews cannot be combined with diagnostics"
        );

    if (options.diagnosticCount() > 1)
        throw std::runtime_error("Select only one diagnostic mode");

    if (options.diagnosticCount() > 0 &&
        (options.nightPreview || options.beamMotion))
        throw std::runtime_error(
            "Night and motion previews cannot be combined "
            "with the original diagnostic modes"
        );

    return options;
}

HeadlampRuntimeSettings loadHeadlampSettings() {
    HeadlampRuntimeSettings settings;

    settings.demoEnabled = readFlag("NEONDRIVE_HEADLAMP_DEMO");

    settings.explicitOverride =
        std::getenv("NEONDRIVE_HEADLAMP_POSX") != nullptr ||
        std::getenv("NEONDRIVE_HEADLAMP_NEGX") != nullptr;

    if (settings.demoEnabled && settings.explicitOverride)
        throw std::runtime_error(
            "Select either the headlamp demo or fixed intensities"
        );

    settings.requested.posX =
        readLampLevel("NEONDRIVE_HEADLAMP_POSX", 1.0f);

    settings.requested.negX =
        readLampLevel("NEONDRIVE_HEADLAMP_NEGX", 1.0f);

    return settings;
}

bool updateHeadlampRuntime(
    Model& car,
    HeadlampRuntimeSettings& settings,
    float deltaTime
) {
    bool stageChanged = false;

    if (settings.demoEnabled) {
        constexpr double stageDuration = 6.0;

        settings.demoElapsed = std::fmod(
            settings.demoElapsed + deltaTime,
            stageDuration * 5.0
        );

        int stage = static_cast<int>(
            settings.demoElapsed / stageDuration
        );

        if (stage != settings.previousDemoStage) {
            switch (stage) {
                case 0:
                    settings.requested = {1.0f, 1.0f};
                    std::cout << "Headlamp demo: BOTH ON\n";
                    break;
                case 1:
                    settings.requested = {0.0f, 0.0f};
                    std::cout << "Headlamp demo: BOTH OFF\n";
                    break;
                case 2:
                    settings.requested = {1.0f, 0.0f};
                    std::cout << "Headlamp demo: POSITIVE-X ONLY\n";
                    break;
                case 3:
                    settings.requested = {0.0f, 1.0f};
                    std::cout << "Headlamp demo: NEGATIVE-X ONLY\n";
                    break;
                case 4:
                    settings.requested = {0.5f, 0.5f};
                    std::cout << "Headlamp demo: BOTH AT 50%\n";
                    break;
            }

            settings.previousDemoStage = stage;
            stageChanged = true;
        }
    }

    car.setHeadlampTargets(
        settings.requested.posX,
        settings.requested.negX
    );

    car.updateHeadlamps(deltaTime);

    return stageChanged;
}

// ==================================================
// CALLBACKS AND CONTROLS
// ==================================================

void errorCallback(int error, const char* description) {
    std::cerr << "GLFW Error " << error << ": "
              << description << '\n';
}

void scrollCallback(
    GLFWwindow* window,
    double xOffset,
    double yOffset
) {
    (void)xOffset;

    auto* input = static_cast<InputState*>(
        glfwGetWindowUserPointer(window)
    );

    if (input)
        input->scrollOffset += yOffset;
}

void printGraphicsInformation() {
    std::cout
        << "\n========================================\n"
        << " NEONDRIVE - PHASE 6.5.3.3\n"
        << " INTEGRATED AUTOMOTIVE HEADLIGHTS\n"
        << "========================================\n"
        << "OpenGL: " << glGetString(GL_VERSION) << '\n'
        << "GPU: " << glGetString(GL_RENDERER) << '\n'
        << "Vendor: " << glGetString(GL_VENDOR) << '\n'
        << "GLSL: " << glGetString(GL_SHADING_LANGUAGE_VERSION) << '\n'
        << "========================================\n";
}

void printControls(bool drivingEnabled) {
    std::cout
        << "\n========== CONTROLS ==========\n"
        << "1: Third-person camera\n"
        << "2: First-person camera\n"
        << "3: Hood camera\n"
        << "4: Orbit camera\n"
        << "5: Top-down camera\n"
        << "C: Cycle cameras\n"
        << "Right Drag: Look around\n"
        << "Scroll: Smooth zoom\n"
        << "UP/DOWN: Alternative zoom\n"
        << (drivingEnabled
            ? "W: Accelerate | S: Brake / Reverse\nA/D: Steer | SPACE: Brake and hold\n"
            : "A/D: Progressive steering\nT: Toggle body rotation test\nJ/L: Correct model orientation\n")
        << "R: Reset camera\n"
        << "P: Toggle basic/PBR rendering\n"
        << "I: Toggle image-based lighting\n"
        << "B: Toggle skybox\n"
        << "[ / ]: Adjust exposure\n"
        << "ESC: Exit\n"
        << "==============================\n";
}

void processInput(
    GLFWwindow* window, InputState& input,
    Camera& camera, Steering& steering,
    RenderSettings& settings, float& vehicleYaw,
    float& assetCorrectionYaw, float deltaTime,
    bool drivingEnabled, bool hudOwnsEscape
) {
    if (!hudOwnsEscape && input.keyDown(window, GLFW_KEY_ESCAPE))
        glfwSetWindowShouldClose(window, GLFW_TRUE);

    CameraMode previousMode = camera.getMode();

    for (int i = 0; i < 5; ++i) {
        if (input.keyPressed(window, GLFW_KEY_1 + i))
            camera.setMode(static_cast<CameraMode>(i));
    }

    if (input.keyPressed(window, GLFW_KEY_C))
        camera.nextMode();

    if (camera.getMode() != previousMode)
        std::cout << "Camera switched: " << camera.getModeName() << '\n';

    if (input.keyPressed(window, GLFW_KEY_R)) {
        camera.reset();
        std::cout << "Camera reset.\n";
    }

    if (!drivingEnabled && input.keyPressed(window, GLFW_KEY_T)) {
        settings.bodyRotationEnabled = !settings.bodyRotationEnabled;

        std::cout << "Body rotation: "
                  << (settings.bodyRotationEnabled ? "ENABLED" : "DISABLED")
                  << '\n';
    }

    if (input.keyPressed(window, GLFW_KEY_P)) {
        settings.pbrEnabled = !settings.pbrEnabled;
        std::cout << "PBR: "
                  << (settings.pbrEnabled ? "ON" : "OFF") << '\n';
    }

    if (input.keyPressed(window, GLFW_KEY_I)) {
        settings.iblEnabled = !settings.iblEnabled;
        std::cout << "IBL: "
                  << (settings.iblEnabled ? "ON" : "OFF") << '\n';
    }

    if (input.keyPressed(window, GLFW_KEY_B)) {
        settings.skyboxEnabled = !settings.skyboxEnabled;
        std::cout << "Skybox: "
                  << (settings.skyboxEnabled ? "ON" : "OFF") << '\n';
    }

    if (input.keyPressed(window, GLFW_KEY_LEFT_BRACKET)) {
        settings.exposure = std::clamp(
            settings.exposure / 1.1f, 0.25f, 4.0f
        );
        std::cout << "Exposure: " << settings.exposure << '\n';
    }

    if (input.keyPressed(window, GLFW_KEY_RIGHT_BRACKET)) {
        settings.exposure = std::clamp(
            settings.exposure * 1.1f, 0.25f, 4.0f
        );
        std::cout << "Exposure: " << settings.exposure << '\n';
    }

    bool focused =
        glfwGetWindowAttrib(window, GLFW_FOCUSED) == GLFW_TRUE;

    bool leftPressed = focused && input.keyDown(window, GLFW_KEY_A);
    bool rightPressed = focused && input.keyDown(window, GLFW_KEY_D);

    if (!drivingEnabled) {

        steering.update(leftPressed, rightPressed, deltaTime);

        if (settings.bodyRotationEnabled && leftPressed != rightPressed)
            vehicleYaw += 60.0f * steering.getNormalizedAngle() * deltaTime;
    }

    vehicleYaw = std::remainder(vehicleYaw, 360.0f);

    bool orientationChanged = false;

    if (!drivingEnabled && input.keyPressed(window, GLFW_KEY_J)) {
        assetCorrectionYaw += 90.0f;
        orientationChanged = true;
    }

    if (!drivingEnabled && input.keyPressed(window, GLFW_KEY_L)) {
        assetCorrectionYaw -= 90.0f;
        orientationChanged = true;
    }

    assetCorrectionYaw = std::remainder(assetCorrectionYaw, 360.0f);

    if (orientationChanged)
        std::cout << "Asset correction: "
                  << assetCorrectionYaw << " degrees\n";

    bool rightMousePressed =
        glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;

    double mouseX = 0.0, mouseY = 0.0;
    glfwGetCursorPos(window, &mouseX, &mouseY);

    if (rightMousePressed && focused) {
        if (!input.mouseDragging) {
            input.previousMouseX = mouseX;
            input.previousMouseY = mouseY;
            input.mouseDragging = true;
        } else {
            camera.processMouseMovement(
                static_cast<float>(mouseX - input.previousMouseX),
                static_cast<float>(mouseY - input.previousMouseY)
            );

            input.previousMouseX = mouseX;
            input.previousMouseY = mouseY;
        }
    } else {
        input.mouseDragging = false;
    }

    if (input.scrollOffset != 0.0) {
        if (focused)
            camera.processScroll(
                static_cast<float>(input.scrollOffset)
            );

        input.scrollOffset = 0.0;
    }

    constexpr float keyboardZoomSpeed = 4.0f;

    if (focused && input.keyDown(window, GLFW_KEY_UP))
        camera.processScroll(keyboardZoomSpeed * deltaTime);

    if (focused && input.keyDown(window, GLFW_KEY_DOWN))
        camera.processScroll(-keyboardZoomSpeed * deltaTime);
}

// ==================================================
// MODEL DIMENSIONS AND DIAGNOSTIC CAPTURE
// ==================================================

glm::vec3 getNormalizedDimensions(
    const Model& model, float targetLength
) {
    glm::vec3 dimensions = model.getOriginalDimensions();
    float horizontalSize = std::max(dimensions.x, dimensions.z);

    if (horizontalSize <= 0.000001f)
        throw std::runtime_error("Invalid vehicle dimensions");

    return dimensions * (targetLength / horizontalSize);
}

void saveFramebuffer(
    const fs::path& path, int width, int height
) {
    if (width <= 0 || height <= 0)
        throw std::runtime_error("Invalid framebuffer dimensions");

    std::size_t rowBytes = static_cast<std::size_t>(width) * 3;

    std::vector<unsigned char> pixels(
        rowBytes * static_cast<std::size_t>(height)
    );

    GLint previousAlignment = 4;
    GLint previousReadBuffer = GL_BACK;

    glGetIntegerv(GL_PACK_ALIGNMENT, &previousAlignment);
    glGetIntegerv(GL_READ_BUFFER, &previousReadBuffer);

    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadBuffer(GL_BACK);

    glReadPixels(
        0, 0, width, height,
        GL_RGB, GL_UNSIGNED_BYTE, pixels.data()
    );

    glPixelStorei(GL_PACK_ALIGNMENT, previousAlignment);
    glReadBuffer(static_cast<GLenum>(previousReadBuffer));

    GLenum error = glGetError();

    if (error != GL_NO_ERROR)
        throw std::runtime_error(
            "Diagnostic framebuffer read failed: " +
            std::to_string(error)
        );

    std::ofstream file(path, std::ios::binary);

    if (!file)
        throw std::runtime_error(
            "Cannot create image: " + path.string()
        );

    file << "P6\n" << width << " " << height << "\n255\n";

    for (int y = height - 1; y >= 0; --y) {
        const auto* row =
            pixels.data() + static_cast<std::size_t>(y) * rowBytes;

        file.write(
            reinterpret_cast<const char*>(row),
            static_cast<std::streamsize>(rowBytes)
        );
    }

    if (!file)
        throw std::runtime_error("Diagnostic image write failed");

    std::cout << "Captured: " << path.string() << '\n';
}

// ==================================================
// MAIN SCENE
// ==================================================

void runScene(
    GLFWwindow* window,
    const std::string& modelPath,
    const std::string& hdrPath,
    const ExecutionOptions& options,

    bool& restartSession,

    bool returningToMenu

) {
    const std::string shaderDirectory = PROJECT_ROOT + "/shaders";

    // Existing regression diagnostics retain scene.frag.
    // Interactive mode uses the new runtime shader.
    const bool runtimeShader = options.diagnosticCount() == 0;

    const std::string fragmentShader = runtimeShader
        ? "/Rendering.frag#ND_VEHICLE_INTERIOR_RUNTIME_FRAG"
        : "/Rendering.frag#ND_SCENE_FRAG";

    Shader sceneShader(
        shaderDirectory + "/Rendering.vert#ND_SCENE_VERT",
        shaderDirectory + fragmentShader
    );

    std::cout << "Fragment shader: "
              << fragmentShader << '\n';

    Model car(modelPath);

    VehicleLightingManager<Model> lightingManager(car);

    VehicleLightingSnapshot automaticLightingSnapshot{};

    bool automaticLightingEnabled = false;


    // ==============================================
    // PHASE 6.5.5.6 SIGNAL RUNTIME
    // ==============================================

    std::string signalPreviewMode =
        runtimeShader
        ? readEnvironmentVariable(
            "NEONDRIVE_SIGNAL_MODE"
        )
        : "";

    if (signalPreviewMode.empty())
        signalPreviewMode = "off";

    if (
        signalPreviewMode != "off" &&
        signalPreviewMode != "left" &&
        signalPreviewMode != "right" &&
        signalPreviewMode != "hazard" &&
        signalPreviewMode != "demo"
    ) {
        throw std::runtime_error(
            "NEONDRIVE_SIGNAL_MODE must be "
            "off, left, right, hazard or demo"
        );
    }

    const bool signalPreviewReverse =
        runtimeShader &&
        readFlag("NEONDRIVE_SIGNAL_REVERSE");

    const bool signalSpillOff =
        runtimeShader &&
        readFlag("NEONDRIVE_SIGNAL_SPILL_OFF");

    const bool signalDemo =
        signalPreviewMode == "demo";

    if (signalDemo && signalPreviewReverse) {

        throw std::runtime_error(
            "Signal demo already controls reverse lights"
        );
    }

    double signalPreviewElapsed = 0.0;

    unsigned int signalVerifiedStates = 0u;

    // Initialize only in the interactive runtime.
    // Incomplete static preview assets remain unchanged.

    if (runtimeShader) {

        car.setSignalDrivingState(
            TurnSignalRequest::Off,
            false,
            false
        );
    }

    const bool signalRuntime =
        runtimeShader &&
        car.hasIndependentSignalLamps();

    if (
        !signalRuntime &&
        (
            signalPreviewMode != "off" ||
            signalPreviewReverse
        )
    ) {
        throw std::runtime_error(
            "Selected vehicle lacks six valid "
            "signal lamp material bindings"
        );
    }

    // A single controller drives both visible material
    // emission and environmental illumination.

    auto getSignalPreviewState = [&]() {

        TurnSignalRequest turn =
            TurnSignalRequest::Off;

        bool hazards = false;

        bool reverse = signalPreviewReverse;

        if (signalDemo) {

            // Six automatic stages, four seconds each.
            // Entire sequence repeats every 24 seconds.

            const int stage =
                static_cast<int>(
                    signalPreviewElapsed / 4.0
                );

            switch (stage) {

                case 0:
                    // All signals OFF.
                    break;

                case 1:
                    turn = TurnSignalRequest::Left;
                    break;

                case 2:
                    turn = TurnSignalRequest::Right;
                    break;

                case 3:
                    hazards = true;
                    break;

                case 4:
                    reverse = true;
                    break;

                case 5:
                    hazards = true;
                    reverse = true;
                    break;

                default:
                    break;
            }

        } else {

            if (signalPreviewMode == "left")
                turn = TurnSignalRequest::Left;

            if (signalPreviewMode == "right")
                turn = TurnSignalRequest::Right;

            if (signalPreviewMode == "hazard")
                hazards = true;
        }

        VehicleLightingState state;

        state.turnRequest = turn;

        state.hazardRequested = hazards;

        state.gear =
            reverse
            ? VehicleLightingGear::Reverse
            : VehicleLightingGear::Park;

        return state;
    };

    auto applySignalPreview = [&]() {

        const auto state =
            getSignalPreviewState();

        car.setSignalDrivingState(
            state.turnRequest,
            state.hazardRequested,
            state.gear == VehicleLightingGear::Reverse
        );
    };

    if (signalRuntime)
        applySignalPreview();

    std::cout
        << "\n========== INTEGRATED SIGNAL LIGHTS ==========\n"
        << "Signal runtime: "
        << (signalRuntime ? "ENABLED" : "UNAVAILABLE")
        << '\n'
        << "Preview mode: " << signalPreviewMode << '\n'
        << "Reverse override: "
        << (signalPreviewReverse ? "ON" : "OFF")
        << '\n'
        << "Environmental signal illumination: "
        << (
            signalRuntime && !signalSpillOff
            ? "ENABLED" : "DISABLED"
        )
        << '\n'
        << "Blink frequency: 1.5 Hz\n"
        << "Player controls added: NONE\n";

    if (signalRuntime) {

        const auto counts =
            car.getSignalLampBindingCounts();

        for (std::size_t i = 0; i < counts.size(); ++i) {

            std::cout
                << SignalLightGeometry::name(
                    static_cast<SignalLightSource>(i)
                )
                << " bindings: "
                << counts[i]
                << '\n';
        }
    }

    std::cout
        << "==============================================\n";


    constexpr float targetVehicleLength = 4.5f;

    glm::mat4 normalizationMatrix =
        car.getNormalizationMatrix(targetVehicleLength);

    glm::vec3 normalizedDimensions =
        getNormalizedDimensions(car, targetVehicleLength);

    float assetCorrectionYaw =
        normalizedDimensions.x > normalizedDimensions.z
            ? -90.0f : 0.0f;

    std::cout << "Normalized vehicle dimensions: "
              << normalizedDimensions.x << " x "
              << normalizedDimensions.y << " x "
              << normalizedDimensions.z << '\n';

    Mesh ground = Mesh::createPlane();

    // PHASE 8: Physics test geometry, interactive driving only.
    Mesh physicsCube = Mesh::createCube();
    bool physicsSceneEnabled = false;
    std::unique_ptr<RoadGraph::Graph> roadGraph;
    std::unique_ptr<CityNav::MapScene> cityMap;
    std::unique_ptr<CityNav::GameHUD> hud;

    NeonSession::Session session;

    std::optional<RoadGraph::Point> challengeTarget;

    std::mt19937 challengeRandom{

        std::random_device{}()
    };

    double resultStarted=0;


    NeonPerf::Monitor perf;

    NeonPerf::Counts perfCounts;

    double perfLastSwap=0;

    const bool perfLog=
        readFlag("NEONDRIVE_PERF_LOG");

    std::unique_ptr<Passenger::System> passenger;

    std::unique_ptr<Passenger::Renderer> passengerRenderer;
    std::unique_ptr<CityRenderer> cityRenderer;
    std::unique_ptr<TrafficSignalScene> trafficSignals;
    std::unique_ptr<NPCTraffic::CityTrafficScene> npcTraffic;
    VehicleFX::System vehicleFX;
    std::unique_ptr<VehicleFX::Renderer> fxRenderer;
    bool cityNight = false;

    std::unique_ptr<NeonSky::GLBNightSky> nightSky;

    bool skyAttempted=false;

    Texture checkerboard(
        PROJECT_ROOT + "/assets/textures/checkerboard.ppm", true
    );

    const unsigned char whitePixel[] = {255, 255, 255, 255};
    const unsigned char normalPixel[] = {128, 128, 255, 255};

    Texture groundFallbackMR(1, 1, whitePixel, false);
    Texture groundFallbackNormal(1, 1, normalPixel, false);

    Transform groundTransform;

    groundTransform.position = glm::vec3(0.0f, -0.02f, 0.0f);

    // Larger road only for the interactive night preview.
    // Preserve original ground dimensions in regression tests.
    float groundSize = options.nightPreview ? 160.0f : 40.0f;

    groundTransform.scale =
        glm::vec3(groundSize, 1.0f, groundSize);

    Environment environment(hdrPath, shaderDirectory);

    LightManager sceneLights = options.nightPreview
        ? LightManager{}
        : LightManager::studio();

    ShadowMap shadowMap;

    std::cout
        << "\n========== CONTACT OCCLUSION ==========\n"
        << "Body footprint: ENABLED\n"
        << "Individual tire footprints: 4\n"
        << "Front tire steering synchronization: ENABLED\n"
        << "Vehicle transform synchronization: ENABLED\n"
        << "Height-dependent falloff: ENABLED\n"
        << "Indirect illumination attenuation: ENABLED\n"
        << "Direct illumination unchanged: YES\n"
        << "PCF shadow filtering: ENABLED\n"
        << "=======================================\n";

    Transform carTransform;
    carTransform.position = glm::vec3(0.0f);
    carTransform.rotation = glm::vec3(0.0f);
    carTransform.scale = glm::vec3(1.0f);

    float vehicleYaw = 0.0f;

    RenderSettings settings;

    if (options.nightPreview) {
        settings.skyboxEnabled = false;
        settings.iblStrength = 0.12f;
    }

    Steering steering;
    Camera camera;
    CameraTarget cameraTarget;

    bool independentHeadlamps = false;
    bool verifyBeamUpload = false;

    // PHASE 6.5.4.4.4 REAR SPILL

    const bool rearSpillOff =
        readFlag("NEONDRIVE_REAR_SPILL_OFF");

    RearLampLevels lastVerifiedRear{
        -1.0f, -1.0f
    };

    std::cout << "Dynamic rear illumination: "
              << (rearSpillOff ? "DISABLED" : "ENABLED")
              << '\n';

    auto updateCameraTarget = [&]() {
        cameraTarget.position = carTransform.position;
        cameraTarget.yawDegrees = vehicleYaw;

        bool swapAxes = std::abs(
            std::sin(glm::radians(assetCorrectionYaw))
        ) > 0.5f;

        cameraTarget.width =
            swapAxes ? normalizedDimensions.z : normalizedDimensions.x;

        cameraTarget.length =
            swapAxes ? normalizedDimensions.x : normalizedDimensions.z;

        cameraTarget.height = normalizedDimensions.y;
    };

    updateCameraTarget();
    camera.update(cameraTarget, 0.0f);

    // ==================================================
    // SHADER INITIALIZATION
    // ==================================================

    sceneShader.use();

    sceneShader.setInt("uTexture", 0);
    sceneShader.setInt("uMetallicRoughnessMap", 1);
    sceneShader.setInt("uNormalMap", 2);
    sceneShader.setInt("uIrradianceMap", 3);
    sceneShader.setInt("uPrefilterMap", 4);
    sceneShader.setInt("uBRDFLUT", 5);
    sceneShader.setInt("uShadowMap", ShadowMap::TEXTURE_UNIT);

    sceneShader.setInt("uEmissiveMap", 0);
    sceneShader.setVec3("uEmissiveRadiance", glm::vec3(0.0f));

    sceneShader.setFloat(
        "uMaxReflectionLOD",
        environment.getMaxReflectionLOD()
    );

    sceneShader.setFloat(
        "uAmbientStrength",
        options.nightPreview ? 0.04f : 0.25f
    );

    sceneShader.setVec3("uLightingVisibility", glm::vec3(1.0f));
    sceneShader.setInt("uDiagnosticMode", 0);
    sceneShader.setBool("uShadowPass", false);
    sceneShader.setBool("uShadowEnabled", false);
    sceneShader.setBool("uContactEnabled", false);
    sceneShader.setMat4("uContactWorldToVehicle", glm::mat4(1.0f));
    sceneShader.setVec3("uContactDimensions", normalizedDimensions);
    sceneShader.setFloat("uContactSteeringRadians", 0.0f);

    // PHASE 6.5.7 EXTERIOR LIGHTING
    VehicleExteriorLighting::Audit exteriorAudit(
        runtimeShader && readFlag("NEONDRIVE_EXTERIOR_AUDIT")
    );

    // PHASE 6.6 INTERIOR LIGHTING

    const bool interiorOff =
        readFlag("NEONDRIVE_INTERIOR_OFF");

    const bool interiorAudit = runtimeShader &&
        readFlag("NEONDRIVE_INTERIOR_AUDIT");

    std::size_t interiorChecks = 0;
    std::size_t interiorLitFrames = 0;
    std::size_t interiorDarkFrames = 0;

    auto setInterior = [&](float level) {

        if (runtimeShader) {

            sceneShader.setFloat("uInteriorLevel", level);

            sceneShader.setBool("uInteriorReceiver", false);
        }
    };

    auto checkInterior = [&](float expected, const char* pass) {

        if (!interiorAudit)
            return;

        const GLint a = glGetUniformLocation(
            sceneShader.getID(), "uInteriorLevel"
        );

        const GLint b = glGetUniformLocation(
            sceneShader.getID(), "uInteriorReceiver"
        );

        if (a < 0 || b < 0)
            throw std::runtime_error("Missing interior uniforms");

        GLfloat level = 0.0f;
        GLint receiver = 0;

        glGetUniformfv(sceneShader.getID(), a, &level);

        glGetUniformiv(sceneShader.getID(), b, &receiver);

        if (!std::isfinite(level) ||
            std::abs(level - expected) > 0.00001f ||
            receiver != 0)
            throw std::runtime_error(
                std::string("Interior state mismatch: ") + pass
            );

        ++interiorChecks;
    };

    if (runtimeShader) {

        VehicleExteriorLighting::disable(sceneShader);

        setInterior(0.0f);
    }

    shadowMap.bind(false);

    // ==================================================
    // GROUND RENDERING
    // ==================================================

    auto drawGround = [&]() {
        checkerboard.bind(0);
        groundFallbackMR.bind(1);
        groundFallbackNormal.bind(2);

        sceneShader.setMat4(
            "uModel", groundTransform.getModelMatrix()
        );

        sceneShader.setVec3(
            "uTint", glm::vec3(0.25f, 0.28f, 0.32f)
        );

        sceneShader.setFloat("uMetallic", 0.0f);
        sceneShader.setFloat("uRoughness", 0.85f);
        sceneShader.setFloat("uNormalScale", 1.0f);
        sceneShader.setFloat("uSpecularFactor", 1.0f);

        sceneShader.setVec3("uSpecularColor", glm::vec3(1.0f));
        sceneShader.setVec3("uLightingVisibility", glm::vec3(1.0f));

        sceneShader.setInt("uEmissiveMap", 0);
        sceneShader.setVec3("uEmissiveRadiance", glm::vec3(0.0f));

        sceneShader.setBool("uHasNormalMap", false);
        sceneShader.setBool("uHasMetallicRoughnessMap", false);

        sceneShader.setFloat("uAlpha", 1.0f);
        sceneShader.setInt("uAlphaMode", 0);
        sceneShader.setFloat("uAlphaCutoff", 0.5f);
        sceneShader.setBool("uUnlit", false);

        ground.draw();
    };

    // ==================================================
    // UNIFIED RENDERING PIPELINE
    // ==================================================

    auto drawPhysicsBoxes = [&]() {

        if (!physicsSceneEnabled) return;

        groundFallbackMR.bind(0);
        groundFallbackMR.bind(1);
        groundFallbackNormal.bind(2);

        sceneShader.setFloat("uMetallic", 0.0f);
        sceneShader.setFloat("uRoughness", 0.85f);
        sceneShader.setFloat("uNormalScale", 1.0f);
        sceneShader.setFloat("uSpecularFactor", 1.0f);

        sceneShader.setVec3("uSpecularColor", glm::vec3(1.0f));
        sceneShader.setVec3("uLightingVisibility", glm::vec3(1.0f));
        sceneShader.setVec3("uEmissiveRadiance", glm::vec3(0.0f));

        sceneShader.setBool("uHasNormalMap", false);
        sceneShader.setBool("uHasMetallicRoughnessMap", false);

        sceneShader.setFloat("uAlpha", 1.0f);
        sceneShader.setInt("uAlphaMode", 0);
        sceneShader.setFloat("uAlphaCutoff", 0.5f);
        sceneShader.setBool("uUnlit", false);
        sceneShader.setBool("uContactEnabled", false);

        auto drawBox = [&](const VehiclePhysics::Box& b,
                           const glm::vec3& color) {

            Transform t;

            t.position = glm::vec3(
                b.x, b.height * 0.5, b.z
            );

            t.scale = glm::vec3(
                2 * b.hx, b.height, 2 * b.hz
            );

            sceneShader.setMat4(
                "uModel", t.getModelMatrix()
            );

            sceneShader.setVec3("uTint", color);

            physicsCube.draw();
        };

        for (const auto& b : VehiclePhysics::walls)
            drawBox(b, glm::vec3(0.45f, 0.48f, 0.52f));

        for (const auto& b : VehiclePhysics::obstacles)
            drawBox(b, glm::vec3(0.85f, 0.28f, 0.04f));
    };

    auto renderFrame = [&](
        const Camera& activeCamera,
        const RenderSettings& activeSettings,
        const LightManager& activeLights,
        int width, int height, int diagnosticMode
    ) {
        glm::mat4 assetRotation = glm::rotate(
            glm::mat4(1.0f),
            glm::radians(assetCorrectionYaw),
            WORLD_UP
        );

        // Vehicle frame operates in normalized meters.
        glm::mat4 vehicleFrame =
            carTransform.getModelMatrix() * assetRotation;

        // Raw GLB normalization applies only to the model.
        glm::mat4 carModelMatrix =
            vehicleFrame * normalizationMatrix;

        bool contactMaskOnly = diagnosticMode == 11;

        const DirectionalLight* primaryLight =
            activeLights.getPrimaryDirectional();

        bool shadowActive =
            activeSettings.shadowsEnabled &&
            primaryLight != nullptr &&
            primaryLight->intensity > 0.0f &&
            !contactMaskOnly && !(cityRenderer && cityNight);

        // ----------------------------------------------
        // PASS 1: Existing directional shadow map
        // ----------------------------------------------

        if (shadowActive) {
            glm::vec3 shadowCenter =
                carTransform.position +
                glm::vec3(
                    0.0f, normalizedDimensions.y * 0.5f, 0.0f
                );

            if (cityRenderer) {

                shadowMap.update(
                    primaryLight->direction,
                    shadowCenter,
                    28.0f,
                    240.0f,
                    480.0f
                );

            } else {

                shadowMap.update(
                    primaryLight->direction,
                    shadowCenter,
                    10.0f
                );
            }

            const NeonPerf::Frustum lightVolume(

                shadowMap.getProjection()*
                shadowMap.getView()
            );

            const auto* lightCull=

                NeonPerf::enabled() &&
                diagnosticMode==0

                ? &lightVolume : nullptr;

            shadowMap.render([&]() {
                sceneShader.use();
                environment.bind();

                if (runtimeShader) {
                    VehicleExteriorLighting::disable(sceneShader);
                    exteriorAudit.check(sceneShader, {}, "shadow");

                    setInterior(0.0f);

                    checkInterior(0.0f, "shadow");
                }

                sceneShader.setBool("uShadowPass", true);
                sceneShader.setBool("uShadowEnabled", false);
                sceneShader.setBool("uContactEnabled", false);
                sceneShader.setInt("uDiagnosticMode", 0);

                sceneShader.setMat4("uView", shadowMap.getView());
                sceneShader.setMat4(
                    "uProjection", shadowMap.getProjection()
                );

                sceneShader.setVec3(
                    "uCameraPosition", shadowMap.getLightPosition()
                );

                if (npcTraffic && diagnosticMode == 0)
                    npcTraffic->draw(

                        sceneShader,cityNight,true,

                        lightCull,&perfCounts
                    );

                if(passengerRenderer &&
                   passenger &&
                   diagnosticMode==0){

                    if(auto* person=passenger->visiblePerson())
                        if(NeonPerf::drawVisible(

                            lightCull,&perfCounts,

                            person->person.x,

                            0.88,

                            person->person.z,

                            2.0

                        ))

                            passengerRenderer->draw(

                                sceneShader,*person,

                                shadowMap.getLightPosition()
                            );
                }

                car.draw(
                    sceneShader, carModelMatrix,
                    shadowMap.getLightPosition()
                );

                if (cityRenderer) {
                    cityRenderer->draw(sceneShader, true, false, false);
                    if (trafficSignals)
                        trafficSignals->draw(sceneShader, false, true, false);
                } else {
                    drawPhysicsBoxes();
                }
            });
        }

        // ----------------------------------------------
        // PASS 2: Camera and skybox
        // ----------------------------------------------

        glViewport(0, 0, width, height);

        float aspectRatio =
            static_cast<float>(width) / static_cast<float>(height);

        glm::mat4 view = activeCamera.getViewMatrix();

        glm::mat4 projection =
            activeCamera.getProjectionMatrix(aspectRatio);

        const NeonPerf::Frustum cameraVolume(

            projection*view
        );

        const auto* cameraCull=

            NeonPerf::enabled() &&
            diagnosticMode==0

            ? &cameraVolume : nullptr;

        if (options.nightPreview || (cityRenderer && cityNight))
            glClearColor(0.008f, 0.012f, 0.020f, 1.0f);
        else
            glClearColor(0.045f, 0.065f, 0.095f, 1.0f);

        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        if(

            activeSettings.skyboxEnabled &&

            !activeCamera.isOrthographic() &&

            diagnosticMode==0

        ){

            if(cityRenderer && cityNight){

                if(!skyAttempted){

                    skyAttempted=true;

                    try{

                        nightSky=std::make_unique<
                            NeonSky::GLBNightSky
                        >(

                            PROJECT_ROOT+
                            "/assets/models/sky/night_sky.glb",

                            PROJECT_ROOT+"/shaders"
                        );

                    }catch(const std::exception& e){

                        std::cerr

                            <<"NIGHT SKY UNAVAILABLE: "

                            <<e.what()<<'\n';
                    }
                }


                if(nightSky){

                    nightSky->draw(

                        view,

                        projection,

                        activeSettings.exposure
                    );
                }

            }else{

                environment.drawSkybox(

                    view,

                    projection,

                    activeSettings.exposure
                );
            }
        }

        // ----------------------------------------------
        // PASS 3: Scene illumination
        // ----------------------------------------------

        sceneShader.use();

        environment.bind();
        shadowMap.bind(shadowActive);

        sceneShader.setBool("uShadowPass", false);
        sceneShader.setBool("uShadowEnabled", shadowActive);

        sceneShader.setMat4(
            "uLightSpaceMatrix",
            shadowActive
                ? shadowMap.getLightSpaceMatrix()
                : glm::mat4(1.0f)
        );

        sceneShader.setMat4("uView", view);
        sceneShader.setMat4("uProjection", projection);

        sceneShader.setVec3(
            "uCameraPosition", activeCamera.getPosition()
        );

        sceneShader.setBool(
            "uOrthographic", activeCamera.isOrthographic()
        );

        sceneShader.setVec3(
            "uViewDirection",
            glm::vec3(view[0][2], view[1][2], view[2][2])
        );

        bool iblActive =
            activeSettings.pbrEnabled && activeSettings.iblEnabled;

        sceneShader.setBool("uEnablePBR", activeSettings.pbrEnabled);
        sceneShader.setBool("uEnableIBL", iblActive);
        sceneShader.setFloat(
            "uIBLStrength",
            cityRenderer && cityNight

                ? std::min(activeSettings.iblStrength, 0.24f)

                : activeSettings.iblStrength
        );
        sceneShader.setFloat("uExposure", activeSettings.exposure);
        sceneShader.setInt("uDiagnosticMode", diagnosticMode);

        // Existing scene lights retain their own behavior.
        LightManager frameLights =
            cityRenderer && cityNight
            ? CityRenderer::lights(
                LightManager{}, carTransform.position
              )
            : activeLights;

        if(cityRenderer && cityNight){

            // Main nighttime illumination.

            frameLights.addDirectional({

                glm::vec3(-.4f,-1.f,-.35f),

                glm::vec3(.48f,.62f,.85f),

                .40f,

                true
            });


            // Gentle illumination of opposite facades.

            frameLights.addDirectional({

                glm::vec3(.4f,-.65f,.35f),

                glm::vec3(.42f,.52f,.70f),

                .16f,

                true
            });
        }

        if (diagnosticMode == 0 &&
            vehicleFX.burnt() &&
            frameLights.pointCount() <
                LightManager::MAX_POINT_LIGHTS) {

            PointLight fire;

            fire.position =
                carTransform.position +
                glm::vec3(0,1.3f,0);

            fire.color =
                glm::vec3(1.0f,0.32f,0.065f);

            fire.intensity =
                vehicleFX.lightIntensity();

            fire.range = 18.0f;

            frameLights.addPoint(fire);
        }

        frameLights.upload(
            sceneShader, iblActive || diagnosticMode != 0
        );

        // ----------------------------------------------
        // Existing ground-contact occlusion
        // ----------------------------------------------

        sceneShader.setBool(
            "uContactEnabled", activeSettings.contactEnabled
        );

        sceneShader.setMat4(
            "uContactWorldToVehicle",
            glm::inverse(vehicleFrame)
        );

        sceneShader.setVec3(
            "uContactDimensions", normalizedDimensions
        );

        sceneShader.setFloat(
            "uContactSteeringRadians",
            glm::radians(car.getSteeringAngle())
        );

        // All exterior light sources use one ground-pass interface.
        VehicleExteriorLighting::Flags exteriorFlags{};

        if (runtimeShader) {
            const bool pbrGround =
                activeSettings.pbrEnabled && diagnosticMode == 0 && !vehicleFX.burnt();

            VehicleExteriorLighting::GroundInput input{};
            input.headEnabled = pbrGround && independentHeadlamps;
            input.rearEnabled = pbrGround && !rearSpillOff &&
                                car.hasIndependentRearLamps();
            input.signalEnabled = pbrGround && signalRuntime;
            input.signalSpillOff = signalSpillOff;

            input.head = automaticLightingEnabled
                ? automaticLightingSnapshot.headlamps
                : car.getHeadlampLevels();
            input.rear = automaticLightingEnabled
                ? automaticLightingSnapshot.rearLamps
                : car.getRearLampLevels();
            input.signal = automaticLightingEnabled
                ? automaticLightingSnapshot.signals
                : car.getSignalLampLevels();
            input.rearTargets = car.getRearLampTargets();

            exteriorFlags = VehicleExteriorLighting::uploadGround(
                sceneShader, vehicleFrame, input,
                verifyBeamUpload, lastVerifiedRear, signalVerifiedStates
            );

            exteriorAudit.check(sceneShader, exteriorFlags, "ground");

            setInterior(0.0f);

            checkInterior(0.0f, "ground");
        }

        if (cityRenderer && !contactMaskOnly) {
            cityRenderer->draw(sceneShader, false, cityNight,
                               activeSettings.contactEnabled);

            if(cityNight && diagnosticMode==0){

                cityRenderer->drawNightGround(

                    view,

                    projection
                );
            }
            if (trafficSignals)
                trafficSignals->draw(sceneShader, cityNight, false,
                                     activeSettings.contactEnabled);
        } else {
            drawGround();
            if (physicsSceneEnabled && !contactMaskOnly)
                drawPhysicsBoxes();
        }

        if (npcTraffic && diagnosticMode == 0 && !contactMaskOnly)
            npcTraffic->draw(

                sceneShader,cityNight,false,

                cameraCull,&perfCounts
            );

        // Exclude unshadowed self-lighting from the vehicle.
        if (runtimeShader) {
            VehicleExteriorLighting::disable(sceneShader);
            exteriorAudit.check(sceneShader, {}, "after-ground");
        }

        sceneShader.setBool("uContactEnabled", false);

        if (!contactMaskOnly) {

            float cabinLevel = 0.0f;

            if (runtimeShader) {

                if (automaticLightingEnabled && !interiorOff &&
                    activeSettings.pbrEnabled && diagnosticMode == 0 && !vehicleFX.burnt()) {

                    const auto& head =
                        automaticLightingSnapshot.headlamps;

                    cabinLevel = VehicleInteriorLighting::level(
                        head.posX, head.negX
                    );
                }

                sceneShader.setMat4(
                    "uInteriorVehicleFrame", vehicleFrame
                );

                setInterior(cabinLevel);

                checkInterior(cabinLevel, "before-vehicle");

                if (interiorAudit) {

                    if (cabinLevel > 0.0f)
                        ++interiorLitFrames;
                    else
                        ++interiorDarkFrames;
                }
            }

            car.draw(
                sceneShader,
                carModelMatrix,
                activeCamera.getPosition()
            );

            if (runtimeShader) {

                checkInterior(cabinLevel, "after-vehicle");

                setInterior(0.0f);

                checkInterior(0.0f, "reset");

                exteriorAudit.check(
                    sceneShader, {}, "after-vehicle"
                );
            }
        }

        if(passengerRenderer &&
           passenger &&
           diagnosticMode==0 &&
           !contactMaskOnly){

            if(auto* person=passenger->visiblePerson())
                if(NeonPerf::drawVisible(

                    cameraCull,&perfCounts,

                    person->person.x,

                    0.88,

                    person->person.z,

                    2.0

                ))

                    passengerRenderer->draw(

                        sceneShader,*person,

                        activeCamera.getPosition()
                    );
        }

        if (fxRenderer && diagnosticMode == 0)
            fxRenderer->draw(
                vehicleFX,
                view,
                projection,
                height,
                cityNight || options.nightPreview
            );

        if (runtimeShader)
            exteriorAudit.recordFrame(
                activeCamera.getModeName(), activeSettings.pbrEnabled,
                exteriorFlags, shadowActive
            );
    };

    // ==================================================
    // SHARED DIAGNOSTIC CAPTURE
    // ==================================================

    int captureWidth = 0;
    int captureHeight = 0;

    auto captureFrame = [&](
        const fs::path& path,
        const Camera& activeCamera,
        const RenderSettings& activeSettings,
        const LightManager& activeLights,
        int mode
    ) {
        glfwPollEvents();

        if (glfwWindowShouldClose(window))
            throw std::runtime_error("Diagnostic capture interrupted");

        int width = 0, height = 0;
        glfwGetFramebufferSize(window, &width, &height);

        if (width <= 0 || height <= 0)
            throw std::runtime_error("Keep the diagnostic window visible");

        if (captureWidth == 0) {
            captureWidth = width;
            captureHeight = height;
        } else if (width != captureWidth || height != captureHeight) {
            throw std::runtime_error(
                "Framebuffer resized during diagnostic capture"
            );
        }

        renderFrame(
            activeCamera, activeSettings, activeLights,
            width, height, mode
        );

        saveFramebuffer(path, width, height);
        glfwSwapBuffers(window);
    };

    // ==================================================
    // PRESERVED CONTACT OCCLUSION DIAGNOSTICS
    // ==================================================

    if (!options.contactTestDirectory.empty()) {
        fs::path directory(options.contactTestDirectory);
        fs::create_directories(directory);

        RenderSettings testSettings;
        testSettings.skyboxEnabled = false;
        testSettings.bodyRotationEnabled = false;

        Camera testCamera;
        testCamera.setMode(CameraMode::Orbit);
        testCamera.update(cameraTarget, 0.0f);

        car.setSteeringAngle(0.0f);

        auto captureContact = [&](
            const std::string& name, bool enabled, int mode
        ) {
            testSettings.contactEnabled = enabled;

            captureFrame(
                directory / (name + ".ppm"),
                testCamera, testSettings, sceneLights, mode
            );
        };

        std::cout << "\n========== CONTACT OCCLUSION TESTS ==========\n";

        captureContact("00_combined_off", false, 0);
        captureContact("01_combined_on", true, 0);

        captureContact("02_diffuse_off", false, 6);
        captureContact("03_diffuse_on", true, 6);

        captureContact("04_specular_off", false, 7);
        captureContact("05_specular_on", true, 7);

        captureContact("06_direct_off", false, 8);
        captureContact("07_direct_on", true, 8);

        captureContact("08_pcf_off", false, 10);
        captureContact("09_pcf_on", true, 10);

        captureContact("10_mask_off", false, 11);
        captureContact("11_mask_on", true, 11);

        carTransform.rotation.y = 90.0f;
        captureContact("12_mask_rotated", true, 11);
        carTransform.rotation.y = 0.0f;

        carTransform.position = glm::vec3(1.5f, 0.0f, 0.0f);
        captureContact("13_mask_moved", true, 11);
        carTransform.position = glm::vec3(0.0f);

        car.setSteeringAngle(35.0f);
        captureContact("14_mask_steered", true, 11);
        car.setSteeringAngle(0.0f);

        carTransform.position.y = 1.5f;
        captureContact("15_mask_raised", true, 11);
        carTransform.position.y = 0.0f;

        std::cout
            << "16 contact-occlusion diagnostic images captured.\n"
            << "Automatic contact capture completed.\n";

        return;
    }

    // ==================================================
    // PRESERVED SHADOW DIAGNOSTICS
    // ==================================================

    if (!options.shadowTestDirectory.empty()) {
        fs::path directory(options.shadowTestDirectory);
        fs::create_directories(directory);

        RenderSettings testSettings;
        testSettings.skyboxEnabled = false;
        testSettings.bodyRotationEnabled = false;
        testSettings.contactEnabled = false;

        Camera testCamera;
        testCamera.setMode(CameraMode::Orbit);
        testCamera.update(cameraTarget, 0.0f);

        car.setSteeringAngle(0.0f);

        auto captureShadowTest = [&](
            const std::string& name,
            const LightManager& lights,
            bool enabled, int mode
        ) {
            testSettings.shadowsEnabled = enabled;

            captureFrame(
                directory / (name + ".ppm"),
                testCamera, testSettings, lights, mode
            );
        };

        std::cout << "\n========== AUTOMATIC SHADOW TESTS ==========\n";

        captureShadowTest("00_combined_without", sceneLights, false, 0);
        captureShadowTest("01_combined_with", sceneLights, true, 0);
        captureShadowTest("02_direct_without", sceneLights, false, 8);
        captureShadowTest("03_direct_with", sceneLights, true, 8);
        captureShadowTest("04_shadow_visibility", sceneLights, true, 10);

        shadowMap.saveDepthImage(directory / "05_shadow_depth.ppm");

        LightManager movedLights = sceneLights;

        DirectionalLight movedLight =
            *sceneLights.getPrimaryDirectional();

        movedLight.direction = glm::vec3(0.8f, -1.0f, 0.5f);
        movedLights.setDirectional(0, movedLight);

        captureShadowTest("06_moved_light_without", movedLights, false, 8);
        captureShadowTest("07_moved_light_with", movedLights, true, 8);
        captureShadowTest("08_moved_light_visibility", movedLights, true, 10);

        shadowMap.saveDepthImage(directory / "09_moved_light_depth.ppm");

        carTransform.rotation.y = 90.0f;

        captureShadowTest("10_rotated_car_without", sceneLights, false, 8);
        captureShadowTest("11_rotated_car_with", sceneLights, true, 8);
        captureShadowTest("12_rotated_car_visibility", sceneLights, true, 10);

        shadowMap.saveDepthImage(directory / "13_rotated_car_depth.ppm");

        carTransform.rotation.y = 0.0f;

        std::cout
            << "14 shadow diagnostic images captured.\n"
            << "Automatic shadow capture completed.\n";

        return;
    }

    // ==================================================
    // PRESERVED DYNAMIC LIGHTING DIAGNOSTICS
    // ==================================================

    if (!options.lightingTestDirectory.empty()) {
        fs::path directory(options.lightingTestDirectory);
        fs::create_directories(directory);

        RenderSettings testSettings;
        testSettings.skyboxEnabled = false;
        testSettings.bodyRotationEnabled = false;
        testSettings.shadowsEnabled = false;
        testSettings.contactEnabled = false;

        Camera testCamera;
        testCamera.setMode(CameraMode::Orbit);
        testCamera.update(cameraTarget, 0.0f);

        car.setSteeringAngle(0.0f);

        LightManager noLights;

        PointLight point;
        point.position = glm::vec3(-3.0f, 2.5f, 2.0f);
        point.color = glm::vec3(1.0f, 0.42f, 0.18f);
        point.intensity = 35.0f;
        point.range = 12.0f;

        LightManager pointOnly;
        std::size_t pointIndex = pointOnly.addPoint(point);

        SpotLight spot;
        spot.position = glm::vec3(3.0f, 3.0f, -4.0f);
        spot.direction =
            glm::vec3(0.0f, 0.4f, 0.0f) - spot.position;

        spot.color = glm::vec3(0.35f, 0.60f, 1.0f);
        spot.intensity = 55.0f;
        spot.range = 15.0f;
        spot.innerAngle = 18.0f;
        spot.outerAngle = 28.0f;

        LightManager spotOnly;
        std::size_t spotIndex = spotOnly.addSpot(spot);

        LightManager allLights = sceneLights;
        allLights.addPoint(point);
        allLights.addSpot(spot);

        auto captureLightTest = [&](
            const std::string& name,
            const LightManager& lights, int mode
        ) {
            captureFrame(
                directory / (name + ".ppm"),
                testCamera, testSettings, lights, mode
            );
        };

        std::cout << "\n========== AUTOMATIC LIGHTING TESTS ==========\n";

        captureLightTest("00_studio_combined", sceneLights, 0);
        captureLightTest("01_no_direct_light", noLights, 8);
        captureLightTest("02_directional_only", sceneLights, 8);
        captureLightTest("03_point_only", pointOnly, 8);
        captureLightTest("04_spot_only", spotOnly, 8);

        SpotLight movedSpot = spot;

        movedSpot.position = glm::vec3(4.0f, 3.0f, 3.0f);
        movedSpot.direction =
            glm::vec3(2.0f, 0.0f, -1.0f) - movedSpot.position;

        spotOnly.setSpot(spotIndex, movedSpot);

        captureLightTest("05_spot_moved", spotOnly, 8);
        captureLightTest("06_all_direct_lights", allLights, 8);
        captureLightTest("07_all_combined", allLights, 0);

        point.enabled = false;
        pointOnly.setPoint(pointIndex, point);

        captureLightTest("08_point_disabled", pointOnly, 8);

        std::cout
            << "9 lighting diagnostic images captured.\n"
            << "Automatic lighting capture completed.\n";

        return;
    }

    // ==================================================
    // PRESERVED MATERIAL DIAGNOSTICS
    // ==================================================

    if (!options.diagnosticDirectory.empty()) {
        fs::path directory(options.diagnosticDirectory);
        fs::create_directories(directory);

        const std::array<const char*, 10> modeNames = {
            "00_combined",
            "01_base_color",
            "02_metallic",
            "03_roughness",
            "04_geometric_normals",
            "05_mapped_normals",
            "06_diffuse_ibl",
            "07_specular_ibl",
            "08_direct_lighting",
            "09_f0_reflectance"
        };

        struct CaptureView {
            CameraMode mode;
            const char* name;
        };

        const std::array<CaptureView, 2> views = {{
            {CameraMode::Orbit, "orbit"},
            {CameraMode::FirstPerson, "cockpit"}
        }};

        RenderSettings diagnosticSettings;
        diagnosticSettings.skyboxEnabled = false;
        diagnosticSettings.bodyRotationEnabled = false;
        diagnosticSettings.shadowsEnabled = false;
        diagnosticSettings.contactEnabled = false;

        car.setSteeringAngle(0.0f);

        for (const auto& captureView : views) {
            Camera captureCamera;
            captureCamera.setMode(captureView.mode);
            captureCamera.update(cameraTarget, 0.0f);

            for (int mode = 0; mode < 10; ++mode) {
                std::string fileName =
                    std::string(captureView.name) + "_" +
                    modeNames[mode] + ".ppm";

                captureFrame(
                    directory / fileName,
                    captureCamera, diagnosticSettings,
                    sceneLights, mode
                );
            }
        }

        std::cout << "20 diagnostic images captured successfully.\n";
        return;
    }

    // ==================================================
    // RUNTIME HEADLAMP INITIALIZATION
    // ==================================================

    HeadlampRuntimeSettings lampSettings =
        loadHeadlampSettings();

    car.setHeadlampTargets(
        lampSettings.requested.posX,
        lampSettings.requested.negX
    );

    independentHeadlamps = car.hasIndependentHeadlamps();

    auto lampCounts = car.getHeadlampBindingCounts();

    if (!independentHeadlamps &&
        (lampSettings.demoEnabled ||
         lampSettings.explicitOverride ||
         options.nightPreview ||
         options.beamMotion)) {

        throw std::runtime_error(
            "The selected vehicle does not support "
            "independent automotive headlights"
        );
    }

    std::cout
        << "\n========== INTEGRATED HEADLIGHTS ==========\n"
        << "Positive-X material bindings: " << lampCounts[0] << '\n'
        << "Negative-X material bindings: " << lampCounts[1] << '\n'
        << "Independent lamp control: "
        << (independentHeadlamps ? "ENABLED" : "UNAVAILABLE") << '\n'
        << "Automotive beam array: 2\n"
        << "Ordinary scene lights: PRESERVED\n"
        << "Maximum beam range: " << HeadlightBeams::RANGE << " m\n"
        << "Maximum beam intensity: "
        << HeadlightBeams::MAX_INTENSITY << '\n'
        << "Vehicle transform synchronization: ENABLED\n"
        << "Projector intensity synchronization: ENABLED\n"
        << "Night preview: "
        << (options.nightPreview ? "ENABLED" : "DISABLED") << '\n'
        << "Scripted motion test: "
        << (options.beamMotion ? "ENABLED" : "DISABLED") << '\n'
        << "Automatic lamp demonstration: "
        << (lampSettings.demoEnabled ? "ENABLED" : "DISABLED") << '\n'
        << "===========================================\n";

    // ==================================================
    // PHASE 6.5.4.3.3 REAR RUNTIME
    // ==================================================

    const std::string rearAssetName =
        fs::path(modelPath).filename().string();

    const std::array<std::string, 6> staticRearAssets = {
        "car_rear_off.glb", "car_rear_tail.glb", "car_rear_brake.glb",
        "car_rear_v2_off.glb", "car_rear_v2_tail.glb", "car_rear_v2_brake.glb"
    };

    const bool staticRearPreview =
        std::find(staticRearAssets.begin(), staticRearAssets.end(),
                  rearAssetName) != staticRearAssets.end();

    const bool tailRequired = options.nightPreview;
    bool rearBraking = options.rearBrakePreview;
    bool independentRearLamps = false;
    double rearDemoElapsed = 0.0;
    bool rearReportPending = false;

    if (!staticRearPreview) {
        car.setRearLampDrivingState(tailRequired, rearBraking);
        independentRearLamps = car.hasIndependentRearLamps();

        const auto counts = car.getRearLampBindingCounts();
        const bool anyRearBinding = std::any_of(
            counts.begin(), counts.end(),
            [](std::size_t count) { return count > 0; }
        );

        if (!independentRearLamps &&
            (anyRearBinding || rearAssetName == "car_rear_v2_emissive.glb" ||
             options.rearBrakeDemo || options.rearBrakeOverride)) {
            throw std::runtime_error(
                "Rear runtime requires all five emissive material bindings"
            );
        }

        std::cout << "\n========== INTEGRATED REAR LAMPS ==========\n"
                  << "Tail +X bindings: " << counts[0] << '\n'
                  << "Tail -X bindings: " << counts[1] << '\n'
                  << "Brake +X bindings: " << counts[2] << '\n'
                  << "Brake -X bindings: " << counts[3] << '\n'
                  << "Center brake bindings: " << counts[4] << '\n'
                  << "Rear runtime: "
                  << (independentRearLamps ? "ENABLED" : "UNAVAILABLE") << '\n'
                  << "Automatic night taillights: "
                  << (tailRequired ? "ON" : "OFF") << '\n'
                  << "Brake demo: "
                  << (options.rearBrakeDemo ? "ENABLED" : "DISABLED") << '\n'
                  << "Initial brake target: " << (rearBraking ? "ON" : "OFF")
                  << "\n==========================================\n";

        rearReportPending = independentRearLamps;
    } else {
        if (options.rearBrakeDemo || options.rearBrakeOverride)
            throw std::runtime_error(
                "Use the fully emissive V2 asset for runtime brake previews"
            );

        std::cout << "Rear lamps: STATIC ASSET PREVIEW\n";
    }

    // ==================================================
    // NORMAL INTERACTIVE SIMULATOR
    // ==================================================

    InputState input;

    glfwSetWindowUserPointer(window, &input);
    glfwSetScrollCallback(window, scrollCallback);


    // The new default vehicle must retain the existing
    // two headlamp and five rear-lamp bindings.

    if (
        runtimeShader &&
        fs::path(modelPath).filename().string() ==
            "car_signal_emissive.glb"
    ) {
        if (
            !car.hasIndependentHeadlamps() ||
            !car.hasIndependentRearLamps() ||
            !signalRuntime
        ) {
            throw std::runtime_error(
                "Complete vehicle lighting binding failed"
            );
        }

        std::cout
            << "Complete vehicle lighting bindings: "
            << "13/13 available\n";
    }


    // PHASE 6.5.6.3 AUTOMATIC LIGHTING

    automaticLightingEnabled =
        runtimeShader && independentHeadlamps &&
        independentRearLamps && signalRuntime &&
        !staticRearPreview && !lampSettings.explicitOverride &&
        !lampSettings.demoEnabled && !options.beamMotion;

    const bool automaticDemo =
        readFlag("NEONDRIVE_AUTO_LIGHT_DEMO");

    const bool brightnessOverride =
        std::getenv("NEONDRIVE_AUTO_BRIGHTNESS") != nullptr;

    const bool visibilityOverride =
        std::getenv("NEONDRIVE_AUTO_VISIBILITY") != nullptr;

    if (!automaticLightingEnabled &&
        (automaticDemo || brightnessOverride || visibilityOverride)) {

        throw std::runtime_error(
            "Automatic lighting preview requires a complete vehicle "
            "without headlamp or motion overrides"
        );
    }

    if (automaticDemo &&
        (brightnessOverride || visibilityOverride ||
         options.rearBrakeDemo || options.rearBrakeOverride ||
         signalPreviewMode != "off" || signalPreviewReverse)) {

        throw std::runtime_error(
            "Automatic lighting demo cannot be combined with "
            "fixed environment, brake or signal previews"
        );
    }

    const float automaticBrightness = readLampLevel(
        "NEONDRIVE_AUTO_BRIGHTNESS",
        options.nightPreview ? 0.1f : 1.0f
    );

    float automaticVisibility = 1000.0f;

    if (visibilityOverride) {

        const std::string value =
            readEnvironmentVariable(
                "NEONDRIVE_AUTO_VISIBILITY"
            );

        std::size_t consumed = 0;

        automaticVisibility =
            std::stof(value, &consumed);

        if (
            consumed != value.size() ||
            !std::isfinite(automaticVisibility) ||
            automaticVisibility < 0.0f
        ) {
            throw std::runtime_error(
                "NEONDRIVE_AUTO_VISIBILITY must be finite and nonnegative"
            );
        }
    }

    double automaticElapsed = 0.0;

    int previousAutomaticStage = -1;

    bool firstAutomaticUpdate = true;

    std::cout
        << "\n========== AUTOMATIC LIGHTING MANAGEMENT ==========\n"
        << "Mode: "
        << (
            automaticLightingEnabled
            ? "CENTRALIZED"
            : "LEGACY/PREVIEW"
        )
        << '\n'
        << "Automatic demo: "
        << (automaticDemo ? "ON" : "OFF")
        << '\n'
        << "Initial environment brightness: "
        << automaticBrightness
        << '\n'
        << "Initial visibility: "
        << automaticVisibility
        << " m\n"
        << "===================================================\n";

    const auto interiorReceivers =
        car.getInteriorReceiverCount();

    if (automaticLightingEnabled &&
        !interiorOff && interiorReceivers == 0)
        throw std::runtime_error(
            "No interior receiver materials found"
        );

    std::cout
        << "Interior receiver mesh parts: "
        << interiorReceivers << '\n'

        << "Interior lighting: "
        << (automaticLightingEnabled && !interiorOff ? "AUTO" : "OFF")
        << '\n';


    // PHASE 6.7 FINAL LIGHTING VALIDATION

    const auto finalMode =
        readEnvironmentVariable("NEONDRIVE_FINAL_LIGHTING");

    const bool finalSuite = finalMode == "suite";
    const bool finalBench = finalMode == "benchmark";
    const bool finalTest = finalSuite || finalBench;

    if (!finalMode.empty() && !finalTest)
        throw std::runtime_error("Invalid final lighting mode");

    fs::path finalOutput;
    std::ofstream finalCSV;

    unsigned finalFrames = 0;
    unsigned finalStageMask = 0;
    unsigned finalCameraMask = 0;
    unsigned finalBlinkMask = 0;
    unsigned finalOptionsMask = 0;

    bool finalBasicSeen = false;
    bool finalRestored = false;
    bool finalRotated = false;
    bool finalDone = false;

    int finalWidth = 0;
    int finalHeight = 0;

    double finalRenderStart = 0.0;

    if (finalTest) {

        if (!automaticLightingEnabled ||

            (finalSuite && (
                !automaticDemo ||
                !interiorAudit ||
                !readFlag("NEONDRIVE_EXTERIOR_AUDIT") ||
                options.nightPreview ||
                interiorOff
            )) ||

            (finalBench && (
                automaticDemo ||
                interiorAudit ||
                readFlag("NEONDRIVE_EXTERIOR_AUDIT")
            ))) {

            throw std::runtime_error(
                "Invalid final lighting test configuration"
            );
        }

        finalOutput =
            readEnvironmentVariable("NEONDRIVE_FINAL_OUTPUT");

        if (finalOutput.empty())
            throw std::runtime_error(
                "Missing final output directory"
            );

        fs::create_directories(finalOutput);

        finalCSV.open(finalOutput / "frames.csv");

        if (!finalCSV)
            throw std::runtime_error(
                "Cannot create final test CSV"
            );

        finalCSV
            << std::fixed
            << std::setprecision(9)
            << "frame,stage,sim_stage_time,camera,"
            << "pbr,ibl,skybox,yaw,"
            << "head,tail,brake,left,right,reverse,"
            << "cabin,render_ms,width,height\n";

        // Disable refresh-rate throttling only
        // during performance measurements.

        if (finalBench)
            glfwSwapInterval(0);

        std::cout
            << "Final lighting test: "
            << finalMode << '\n';
    }

    // PHASE 7 VEHICLE DRIVING

    VehicleDrivingController driving;

    const bool drivingEnabled =
        automaticLightingEnabled &&
        !finalTest &&
        !automaticDemo &&
        !options.rearBrakeDemo &&
        !options.rearBrakeOverride &&
        signalPreviewMode == "off" &&
        !signalPreviewReverse &&
        rearAssetName == "car_signal_emissive.glb" &&
        !readFlag("NEONDRIVE_DRIVING_OFF");

    const bool drivingAudit =
        readFlag("NEONDRIVE_DRIVING_AUDIT");

    if (drivingEnabled) {

        if (std::abs(assetCorrectionYaw) > 0.01f)
            throw std::runtime_error(
                "Driving requires +Z vehicle orientation"
            );

        car.configureWheelRolling(
            glm::length(glm::vec3(normalizationMatrix[0]))
        );

        groundTransform.scale =
            glm::vec3(160, 1, 160);
    }

    std::cout << "Vehicle driving: "
              << (drivingEnabled ? "ENABLED" : "LEGACY/TEST")
              << std::endl;

    const bool physicsAudit =
        readFlag("NEONDRIVE_PHYSICS_AUDIT");

    std::uint64_t reportedCollisions = 0;
    double reportedHealth = 100.0;
    std::uint64_t reportedDestructions = 0;
    std::uint64_t reportedRespawns = 0;

    const bool roadAudit = readFlag("NEONDRIVE_ROAD_AUDIT");
    double roadAuditElapsed = 0.25;

    if (drivingEnabled) {

        if (
            std::abs(
                normalizedDimensions.x -
                2 * VehiclePhysics::halfWidth
            ) > 0.01 ||

            std::abs(
                normalizedDimensions.z -
                2 * VehiclePhysics::halfLength
            ) > 0.01
        ) {
            throw std::runtime_error(
                "Physics footprint does not match vehicle asset"
            );
        }

        driving.enableHealth();

        fxRenderer =
            std::make_unique<VehicleFX::Renderer>();

        std::cout
            << "PHASES 16-18 ADVANCED VEHICLE EFFECTS: ENABLED | capacity=1536"
            << std::endl;

        std::cout
            << "PHASE 15 VEHICLE HEALTH: ENABLED"
            << " | health=100 | respawn_s=5"
            << std::endl;

        const bool trainingPad =
            readFlag("NEONDRIVE_TRAINING_PAD");

        if (trainingPad) {

            driving.enableTrainingObstacles(true);
            physicsSceneEnabled = true;

        } else {

            driving.enableCity();

            camera.setCityCollision(true);

            roadGraph = std::make_unique<RoadGraph::Graph>(true);

            cityMap =
                std::make_unique<CityNav::MapScene>(
                    *roadGraph
                );

            hud = std::make_unique<CityNav::GameHUD>(
                *cityMap, 

                !returningToMenu &&

                readFlag("NEONDRIVE_SKIP_MENU")
            );

            hud->setNight(

                automaticBrightness<=.25f ||

                readFlag("NEONDRIVE_CITY_NIGHT")
            );

            std::cout
                << "PHASE 30 HUD AND MENUS: ENABLED"
                << " | ESC pauses"
                << std::endl;

            if(!readFlag("NEONDRIVE_FREE_DRIVE")){

                passenger=
                    std::make_unique<Passenger::System>(
                        *roadGraph,cityMap->nav
                    );

                passengerRenderer =
                std::make_unique<Passenger::Renderer>(
                    PROJECT_ROOT +
                    "/assets/models/passengers/avery.glb"
                );

                cityMap->missionMode=true;

                std::cout
                    << "PASSENGER MISSIONS: ENABLED"
                    << " | stops="
                    << passenger->stops().size()
                    << std::endl;
            }

            std::cout
                << "PHASES 24-26 NAVIGATION AND MAP: ENABLED"
                << " | M opens map"
                << std::endl;

            const auto spawn = roadGraph->locate(
                {CityLayout::spawnX, CityLayout::spawnZ}, 0.0
            );

            if (spawn.lane < 0)
                throw std::runtime_error("City spawn has no road lane");

            std::cout << "PHASE 10 ROAD GRAPH: ENABLED"
                      << " | nodes=" << roadGraph->nodes.size()
                      << " | lanes=" << roadGraph->lanes.size()
                      << " | connectors=" << roadGraph->connectors.size()
                      << " | spawn_lane=" << spawn.lane << std::endl;

            cityRenderer = std::make_unique<CityRenderer>(
                PROJECT_ROOT + "/assets/textures/city_visual", shaderDirectory
            );
            trafficSignals = std::make_unique<TrafficSignalScene>(*roadGraph);

            if (!readFlag("NEONDRIVE_NO_NPC_TRAFFIC")) {

                npcTraffic = std::make_unique<NPCTraffic::CityTrafficScene>(
                    *roadGraph,
                    trafficSignals->system().controller
                );

                driving.setDynamicSweep([&npcTraffic](
                    const VehiclePhysics::Pose& from,
                    const VehiclePhysics::Pose& to
                ) {
                    return npcTraffic->sweep(from,to).fraction;
                });
            }

            std::cout
                << "CITY SHADOW: 56 m coverage | "
                << "0.1 to 480 m depth | "
                << CityLayout::buildings.size() << " solid building casters"
                << std::endl;

            carTransform.position = glm::vec3(
                CityLayout::spawnX, 0, CityLayout::spawnZ
            );

            updateCameraTarget();
            camera.reset();
            camera.update(cameraTarget, 0.0f);

            std::cout << "PHASE 9 CITY: ENABLED | "
                      << CityLayout::buildings.size() << " buildings | "
                      << (CityLayout::xRoads.size() * CityLayout::zRoads.size())
                      << " intersections | "
                      << CityLayout::solids.size()
                      << " base static colliders | 4 boundary walls" << std::endl;
        }

        std::cout
            << "PHASE 8 PHYSICS: ENABLED"
            << std::endl;

        std::cout
            << "Mass: " << VehiclePhysics::mass
            << " kg | Grip coefficient: "
            << VehiclePhysics::friction
            << (trainingPad ? " | Static obstacles: " : " | City colliders: ")
            << (trainingPad ? VehiclePhysics::obstacles.size() : VehiclePhysics::cityColliderCount)
            << " | Boundary walls: 4"
            << std::endl;
    }

    std::unique_ptr<NeonAudio::GameAudio> audio;

    if (
        drivingEnabled &&
        !finalTest &&
        !readFlag("NEONDRIVE_AUDIO_OFF")
    ){

        audio =
            std::make_unique<NeonAudio::GameAudio>(

                readLampLevel(
                    "NEONDRIVE_AUDIO_VOLUME",0.65f
                ),

                readLampLevel(
                    "NEONDRIVE_EFFECTS_VOLUME",1.0f
                )
            );
    }

    printControls(drivingEnabled);

    double lastFrameTime = glfwGetTime();
    double fpsTimer = lastFrameTime;
    double titleTimer = lastFrameTime;

    double motionTime = 0.0;
    double motionVerificationTimer = 0.0;

    int frameCount = 0;
    double currentFps = 0.0;

    bool beamVerificationPending = independentHeadlamps;

    std::cout
        << "Starting Phase 6.5.6.3 automatic lighting render loop...\n";

    while (!glfwWindowShouldClose(window)) {

        const double perfStart=glfwGetTime();

        perfCounts={};

        glfwPollEvents();

        if(

            session.finished() &&

            glfwGetTime()-resultStarted>=

                NeonSession::resultSeconds

        ){

            restartSession=true;

            break;
        }

        if (glfwWindowShouldClose(window))
            break;

        double currentTime = glfwGetTime();

        float deltaTime = std::clamp(
            static_cast<float>(currentTime - lastFrameTime),
            0.0f, 0.1f
        );

        if (finalTest) deltaTime = 1.0f / 30.0f;
        const double sessionDt=

            std::max(

                0.0,currentTime-lastFrameTime
            );

        lastFrameTime=currentTime;

        int width = 0, height = 0;
        glfwGetFramebufferSize(window, &width, &height);

        if (width <= 0 || height <= 0) {
            if (audio) audio->pause();

            perf.pause();

            perfLastSwap=0;
            if (finalTest) throw std::runtime_error("Keep test window visible");
            glfwWaitEvents();

            lastFrameTime = glfwGetTime();
            fpsTimer = lastFrameTime;
            titleTimer = lastFrameTime;

            frameCount = 0;
            input.mouseDragging = false;
            input.scrollOffset = 0.0;

            continue;
        }

        if (finalTest && glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS)
            throw std::runtime_error("Final lighting test interrupted");
        if (audio) audio->muteKey(
            glfwGetKey(window, GLFW_KEY_V)==GLFW_PRESS
        );

        if(hud && !finalTest &&

            !session.finished() && hud->input(window,width,height)) {
            if (audio) audio->pause();

            perf.pause();

            perfLastSwap=0;

            input.mouseDragging = false;
            input.scrollOffset = 0;

            if (hud->quit()) {

                glfwSetWindowShouldClose(
                    window,GLFW_TRUE
                );

                break;
            }

            if (!hud->playing()) {

                hud->draw(width,height,{});

                glfwSwapBuffers(window);
            }

            fpsTimer = titleTimer = currentTime;
            frameCount = 0;

            continue;
        }

        if (cityMap && !finalTest) {

            const auto& p = driving.state();

            if(!session.finished() && cityMap->input(
                window,width,height,deltaTime,
                input.scrollOffset,{p.x,p.z}
            )) {
                if (audio) audio->pause();

            perf.pause();

            perfLastSwap=0;

                input.mouseDragging = false;

                if (cityMap->opened()) {

                    cityMap->draw(
                        {p.x,p.z},p.yaw,true
                    );

                    glfwSwapBuffers(window);
                }

                fpsTimer = titleTimer = currentTime;

                frameCount = 0;

                continue;
            }
        }

        if(

            hud && cityMap &&

            !session.started &&

            !finalTest &&

            !readFlag("NEONDRIVE_FREE_DRIVE")

        ){

            session.start(

                hud->timeChallenge()

                    ?NeonSession::Mode::Time

                    :NeonSession::Mode::Taxi
            );


            if(session.timed()){

                // Time Challenge does not have
                // passenger pickups or drop-offs.

                passenger.reset();


                auto& nav=cityMap->nav;

                nav.clear();

                cityMap->missionStop.reset();

                cityMap->missionMode=true;


                const auto& p=driving.state();

                RoadGraph::Point start{

                    p.x,p.z
                };


                challengeTarget=

                    NeonSession::chooseDestination(

                        nav.network,

                        start,

                        challengeRandom
                    );


                if(challengeTarget){

                    nav.setDestination(

                        *challengeTarget,

                        start
                    );


                    cityMap->missionStatus=

                        "Destination";


                    std::cout

                        <<"TIME CHALLENGE STARTED"

                        <<" | route_m="

                        <<nav.route.length

                        <<" | time_limit=60"

                        <<'\n';

                }else{

                    session.result=

                        NeonSession::Result::NoRoute;

                    resultStarted=glfwGetTime();
                }

            }else{

                std::cout

                    <<"TAXI CAREER STARTED"

                    <<" | target_rides=2"

                    <<'\n';
            }
        }


        if(!finalTest && !session.finished())

            processInput(
            window, input, camera, steering, settings,
            vehicleYaw, assetCorrectionYaw, deltaTime,
            drivingEnabled, bool(hud)
        );

        // ----------------------------------------------
        // Developer-only vehicle transform test.
        // Not actual vehicle physics or driving.
        // ----------------------------------------------

        if (options.beamMotion) {
            motionTime += deltaTime;

            float t = static_cast<float>(
                std::fmod(motionTime, 20.0)
            );

            float phase =
                glm::radians(t * 18.0f);

            carTransform.position = glm::vec3(
                3.0f * std::sin(phase),
                0.0f,
                5.0f * std::sin(phase)
            );

            vehicleYaw = 45.0f * std::sin(phase);

            motionVerificationTimer += deltaTime;

            if (motionVerificationTimer >= 5.0) {
                beamVerificationPending = true;
                motionVerificationTimer = 0.0;
            }
        }

        if (drivingEnabled) {

            const bool focused =
                glfwGetWindowAttrib(window, GLFW_FOCUSED)
                == GLFW_TRUE;

            VehicleDrivingController::Input controls;

            controls.forward =
                focused && input.keyDown(window, GLFW_KEY_W);

            controls.backward =
                focused && input.keyDown(window, GLFW_KEY_S);

            controls.left =
                focused && input.keyDown(window, GLFW_KEY_A);

            controls.right =
                focused && input.keyDown(window, GLFW_KEY_D);

            controls.brake =
                !focused || input.keyDown(window, GLFW_KEY_SPACE);

            if(!session.finished()){

                driving.update(controls,deltaTime);
            }

            const auto& health = driving.health();

            if (health.value() != reportedHealth) {

                reportedHealth = health.value();

                std::cout
                    << "VEHICLE_HEALTH | health="
                    << reportedHealth
                    << " | damage="
                    << health.lastDamage()
                    << std::endl;
            }

            if (health.destructions() != reportedDestructions) {

                reportedDestructions = health.destructions();

                std::cout
                    << "VEHICLE_DESTROYED | count="
                    << reportedDestructions
                    << " | x=" << driving.state().x
                    << " | z=" << driving.state().z
                    << std::endl;
            }

            if (health.respawns() != reportedRespawns) {

                reportedRespawns = health.respawns();

                std::cout
                    << "VEHICLE_RESPAWNED | count="
                    << reportedRespawns
                    << " | health=" << health.value()
                    << std::endl;
            }
            if (trafficSignals) trafficSignals->update(deltaTime);

            const auto& physics = driving.state();

            if(passenger){

                const auto oldStage=passenger->stage();

                const auto oldCount=passenger->completed();

                {

                if(!session.finished()){

                    passenger->update(
                    deltaTime,
                    {physics.x,physics.z},
                    physics.speed,
                    driving.health().destroyed()
                );

                }
            }

                cityMap->missionStatus=
                    passenger->label(
                        {physics.x,physics.z}
                    );

                const auto* stop=passenger->target();

                cityMap->missionStop=
                    stop &&
                    passenger->stage()!=Passenger::Stage::Exiting
                        ? std::optional<RoadGraph::Point>(stop->car)
                        : std::nullopt;

                if(
                    oldStage!=passenger->stage() ||
                    oldCount!=passenger->completed()
                ){

                    std::cout
                        << "PASSENGER | state="
                        << cityMap->missionStatus
                        << " | completed="
                        << passenger->completed()
                        << " | cancelled="
                        << passenger->cancelled()
                        << std::endl;
                }

            }else if(cityMap){

                cityMap->nav.update(
                    {physics.x,physics.z},
                    deltaTime
                );
            }

            const auto beforeExplosion =
                vehicleFX.explosions();

            vehicleFX.update(
                deltaTime,
                physics.x,
                physics.z,
                physics.yaw*VehiclePhysics::pi/180.0,
                driving.health()
            );

            car.setBurnt(driving.health().destroyed());

            if (vehicleFX.explosions()!=beforeExplosion)
                std::cout
                    << "VEHICLE_EXPLOSION | count="
                    << vehicleFX.explosions()
                    << std::endl;

            if (npcTraffic) {

                npcTraffic->update(deltaTime, {
                    physics.x,
                    physics.z,
                    physics.yaw * VehiclePhysics::pi / 180.0
                });
            }


            if (audio) {

                NeonAudio::Controls sound;

                sound.speed=float(physics.speed);

                sound.throttle=

                    !physics.braking &&
                    (controls.forward || controls.backward)

                    ?1.f:0.f;

                sound.brake = physics.braking
                    ? (controls.brake ? 1.f : .75f)
                    : 0.f;

                sound.skid=
                    physics.tractionLimited?1.f:0.f;

                sound.destroyed=health.destroyed();

                sound.city=bool(cityMap);

                sound.active=focused;


                // Four loudest nearby NPC vehicles.

                if (npcTraffic) {

                    const double yaw=

                        physics.yaw*
                        VehiclePhysics::pi/180.0;


                    for (
                        const auto& entry :
                        npcTraffic->simulation()
                                  .fleet().vehicles()
                    ){

                        const auto& v=entry.second;

                        auto voice=NeonAudio::trafficVoice(

                            v.pose.x-physics.x,

                            v.pose.z-physics.z,

                            yaw,v.speed
                        );


                        for (auto& slot:sound.traffic) {

                            if (voice.gain>slot.gain)
                                std::swap(voice,slot);
                        }
                    }
                }


                audio->update(

                    sound,

                    physics.collisionCount,

                    float(physics.impactEnergy),

                    health.destructions(),

                    passenger &&
                    passenger->stage()==Passenger::Stage::Dropoff,

                    passenger?passenger->completed():0
                );
            }

            if (roadGraph && roadAudit) {

                roadAuditElapsed += deltaTime;

                if (roadAuditElapsed >= 0.25) {

                    roadAuditElapsed = 0;

                    const auto m = roadGraph->locate(
                        {physics.x, physics.z}, physics.yaw
                    );

                    const bool matched =
                        m.lane >= 0 || m.connector >= 0;

                    std::cout << "ROAD_MATCH x=" << physics.x
                              << " z=" << physics.z
                              << " yaw=" << physics.yaw
                              << " speed_mps=" << physics.speed
                              << " lane=" << m.lane
                              << " connector=" << m.connector
                              << " progress=" << (matched ? m.progress : -1.0)
                              << " distance_m=" << (matched ? m.distance : -1.0)
                              << std::endl;
                }
            }

            if (physics.collisionCount != reportedCollisions) {

                reportedCollisions = physics.collisionCount;

                std::cout
                    << "COLLISION count=" << reportedCollisions
                    << " x=" << physics.x
                    << " z=" << physics.z
                    << " impact_mps=" << physics.impactSpeed
                    << " energy_j=" << physics.impactEnergy
                    << " impulse_ns=" << physics.impactImpulse
                    << std::endl;
            }

            if (physicsAudit) {

                std::cout
                    << "PHYSICS x=" << physics.x
                    << " z=" << physics.z
                    << " yaw=" << physics.yaw
                    << " speed_mps=" << physics.speed
                    << " steering=" << physics.steering
                    << " blocked=" << physics.blocked
                    << " brake=" << physics.braking
                    << " count=" << physics.collisionCount
                    << " grip_limited=" << physics.tractionLimited
                    << " ax=" << physics.longitudinalAcceleration
                    << " ay=" << physics.lateralAcceleration
                    << std::endl;
            }

            const auto& d = driving.state();

            carTransform.position =
                glm::vec3(d.x, 0.0, d.z);

            vehicleYaw =
                static_cast<float>(d.yaw);

            car.setSteeringAngle(
                static_cast<float>(d.steering)
            );

            car.setCockpitSteeringInput(
                driving.cockpitSteeringInputAngle()
            );

            car.advanceWheelRoll(d.travel);

        } else {

            car.setSteeringAngle(steering.getAngle());
        }

        carTransform.rotation.y = vehicleYaw;



        if (automaticLightingEnabled) {

            // Advance only simulated input sequences here.
            // The manager alone advances the actual lamp controllers.

            if (signalDemo) {

                signalPreviewElapsed = std::fmod(
                    signalPreviewElapsed + deltaTime,
                    24.0
                );
            }

            if (options.rearBrakeDemo) {

                rearDemoElapsed = std::fmod(
                    rearDemoElapsed + deltaTime,
                    10.0
                );

                rearBraking = rearDemoElapsed >= 5.0;
            }

            auto lightingState =
                getSignalPreviewState();

            lightingState.ambientBrightness =
                

                hud

                    ? (hud->night()? .10f : 1.0f)

                    : automaticBrightness;

            lightingState.visibilityMeters =
                automaticVisibility;

            lightingState.brakeApplied = rearBraking;

            if (drivingEnabled) {

                const auto& d = driving.state();

                using Gear = VehicleDrivingController::Gear;

                lightingState.brakeApplied = d.braking;

                lightingState.gear =
                    d.gear == Gear::Reverse
                    ? VehicleLightingGear::Reverse
                    : d.gear == Gear::Forward
                        ? VehicleLightingGear::Forward
                        : VehicleLightingGear::Neutral;
            }

            // ======================================
            // AUTOMATIC LIGHTING DEMONSTRATION
            // ======================================

            bool stageChanged = false;

            if (automaticDemo) {

                automaticElapsed = std::fmod(
                    automaticElapsed + deltaTime,
                    32.0
                );

                const int stage =
                    static_cast<int>(
                        automaticElapsed / 4.0
                    );

                lightingState = VehicleLightingState{};

                lightingState.gear =
                    VehicleLightingGear::Forward;

                switch (stage) {

                    case 1:

                        lightingState.ambientBrightness = 0.1f;

                        break;

                    case 2:

                        lightingState.ambientBrightness = 0.30f;

                        break;

                    case 3:

                        lightingState.visibilityMeters = 50.0f;

                        break;

                    case 4:

                        lightingState.visibilityMeters = 125.0f;

                        break;

                    case 5:

                        lightingState.brakeApplied = true;

                        lightingState.turnRequest =
                            TurnSignalRequest::Left;

                        break;

                    case 6:

                        lightingState.gear =
                            VehicleLightingGear::Reverse;

                        lightingState.emergency = true;

                        break;

                    default:

                        break;
                }

                if (stage != previousAutomaticStage) {

                    const char* names[] = {

                        "CLEAR DAY",
                        "DARK",
                        "TWILIGHT HOLD",
                        "FOG",
                        "VISIBILITY HOLD",
                        "BRAKE + LEFT",
                        "REVERSE + EMERGENCY",
                        "CLEAR DAY RECOVERY"
                    };

                    std::cout
                        << "Automatic lighting stage: "
                        << stage
                        << " | "
                        << names[stage]
                        << '\n';

                    previousAutomaticStage = stage;

                    stageChanged = true;
                }
            }

            // ======================================
            // SINGLE CENTRALIZED CONTROLLER UPDATE
            // ======================================

            const auto previous =
                automaticLightingSnapshot.targets;

            

            const bool previousCityNight=cityNight;

            if (cityRenderer) {

                const float b = lightingState.ambientBrightness;

                if (!std::isfinite(b) || b <= 0.25f)
                    cityNight = true;

                else if (b >= 0.35f)
                    cityNight = false;
            }

            if(cityNight!=previousCityNight){

                std::cout

                    <<"CITY MODE: "

                    <<(cityNight?"NIGHT":"DAY")

                    <<'\n';
            }

            automaticLightingSnapshot =
                lightingManager.update(
                    lightingState,
                    deltaTime
                );

            const auto& targets =
                automaticLightingSnapshot.targets;

            // Request existing GPU verification when
            // automatic lighting targets change.

            if (
                firstAutomaticUpdate ||
                targets.headlights != previous.headlights
            ) {
                beamVerificationPending = true;
            }

            if (
                firstAutomaticUpdate ||
                targets.taillights != previous.taillights ||
                targets.brake != previous.brake
            ) {
                rearReportPending = true;
            }

            // Log inputs and targets at each stage,
            // including hysteresis stages.

            if (
                firstAutomaticUpdate ||
                stageChanged ||
                targets.headlights != previous.headlights ||
                targets.taillights != previous.taillights ||
                targets.brake != previous.brake ||
                targets.turn != previous.turn ||
                targets.hazards != previous.hazards ||
                targets.reverse != previous.reverse
            ) {

                std::cout
                    << "Automatic lighting inputs: brightness="
                    << lightingState.ambientBrightness
                    << " visibility="
                    << lightingState.visibilityMeters
                    << " m\n";

                std::cout
                    << "Automatic lighting targets: head="
                    << targets.headlights
                    << " tail="
                    << targets.taillights
                    << " brake="
                    << targets.brake
                    << " turn="
                    << static_cast<int>(targets.turn)
                    << " hazards="
                    << targets.hazards
                    << " reverse="
                    << targets.reverse
                    << '\n';
            }

            firstAutomaticUpdate = false;

            // ======================================
            // EXISTING HEADLIGHT GPU VERIFICATION
            // ======================================

            const auto head =
                automaticLightingSnapshot.headlamps;

            const float headTarget =
                targets.headlights ? 1.0f : 0.0f;

            if (
                beamVerificationPending &&
                settings.pbrEnabled &&
                std::abs(head.posX - headTarget) < 0.00001f &&
                std::abs(head.negX - headTarget) < 0.00001f
            ) {

                verifyBeamUpload = true;

                beamVerificationPending = false;
            }

            // ======================================
            // EXISTING REAR LIGHT VERIFICATION
            // ======================================

            const auto rear =
                automaticLightingSnapshot.rearLamps;

            if (
                rearReportPending &&
                std::abs(
                    rear.tail -
                    (targets.taillights ? 1.0f : 0.0f)
                ) < 0.00001f &&
                std::abs(
                    rear.brake -
                    (targets.brake ? 1.0f : 0.0f)
                ) < 0.00001f
            ) {

                std::cout
                    << "Rear lamps settled: tail="
                    << rear.tail
                    << " brake="
                    << rear.brake
                    << '\n';

                rearReportPending = false;
            }

        } else {
            // Advance the model's existing controller once.
            // No independent environmental blinking timer.

            if (signalRuntime) {

                car.updateSignalLamps(deltaTime);

                if (signalDemo) {

                    signalPreviewElapsed = std::fmod(
                        signalPreviewElapsed + deltaTime,
                        24.0
                    );

                    applySignalPreview();
                }
            }


            // ----------------------------------------------
            // Update emission and beam intensity together.
            // ----------------------------------------------

            if (independentHeadlamps) {
                bool changed = updateHeadlampRuntime(
                    car, lampSettings, deltaTime
                );

                if (changed)
                    beamVerificationPending = true;

                HeadlampLevels current = car.getHeadlampLevels();
                HeadlampLevels target = car.getHeadlampTargets();

                bool settled =
                    std::abs(current.posX - target.posX) < 0.00001f &&
                    std::abs(current.negX - target.negX) < 0.00001f;

                if (beamVerificationPending &&
                    settled && settings.pbrEnabled) {

                    verifyBeamUpload = true;
                    beamVerificationPending = false;
                }
            }

            // Update rear emission before rendering the current frame.
            if (independentRearLamps) {
                if (options.rearBrakeDemo) {
                    // Development only: 5 seconds released, 5 seconds braking.
                    rearDemoElapsed = std::fmod(
                        rearDemoElapsed + deltaTime, 10.0
                    );

                    const bool nextBrake = rearDemoElapsed >= 5.0;

                    if (nextBrake != rearBraking) {
                        rearBraking = nextBrake;
                        rearReportPending = true;
                        std::cout << "Rear brake demo: "
                                  << (rearBraking ? "ON" : "OFF") << '\n';
                    }
                }

                // Phase 7 will supply the actual vehicle braking state.
                car.setRearLampDrivingState(tailRequired, rearBraking);
                car.updateRearLamps(deltaTime);

                const auto current = car.getRearLampLevels();
                const auto target = car.getRearLampTargets();

                if (rearReportPending &&
                    std::abs(current.tail - target.tail) < 0.00001f &&
                    std::abs(current.brake - target.brake) < 0.00001f) {
                    std::cout << "Rear lamps settled: tail=" << current.tail
                              << " brake=" << current.brake << '\n';
                    rearReportPending = false;
                }
            }

        }


        int finalStage = -1;

        double finalStageTime = 0.0;

        float finalCabin = 0.0f;

        std::size_t finalLitBefore =
            interiorLitFrames;

        std::size_t finalDarkBefore =
            interiorDarkFrames;

        if (finalTest) {

            if (finalWidth == 0) {

                finalWidth = width;
                finalHeight = height;
            }

            if (
                width != finalWidth ||
                height != finalHeight
            ) {

                throw std::runtime_error(
                    "Final test framebuffer resized"
                );
            }

            const auto& s =
                automaticLightingSnapshot;

            if (finalSuite) {

                finalStage = previousAutomaticStage;

                if (finalStage < 0 || finalStage > 7)
                    throw std::runtime_error(
                        "Invalid automatic stage"
                    );

                finalStageTime =
                    automaticElapsed - 4.0 * finalStage;

                // Independent expected targets for
                // the existing eight-stage demonstration.

                const bool head =
                    finalStage >= 1 && finalStage <= 4;

                const bool brake =
                    finalStage == 5;

                const bool hazard =
                    finalStage == 6;

                const auto turn =
                    brake
                    ? TurnSignalRequest::Left
                    : TurnSignalRequest::Off;

                const auto& t = s.targets;

                if (
                    t.headlights != head ||
                    t.taillights != head ||
                    t.brake != brake ||
                    t.turn != turn ||
                    t.hazards != hazard ||
                    t.reverse != hazard
                ) {

                    throw std::runtime_error(
                        "Final automatic target mismatch"
                    );
                }

                // ==============================
                // AUTOMATIC CAMERA COVERAGE
                // ==============================

                const int cameras[8] = {
                    0, 1, 2, 3, 4, 0, 1, 4
                };

                const auto mode =
                    static_cast<CameraMode>(
                        cameras[finalStage]
                    );

                if (camera.getMode() != mode)
                    camera.setMode(mode);

                finalCameraMask |=
                    1u << static_cast<unsigned>(
                        camera.getMode()
                    );

                // ==============================
                // RENDERING MODE COVERAGE
                // ==============================

                settings.pbrEnabled = !(
                    finalStage == 2 &&
                    finalStageTime >= 2.0 &&
                    finalStageTime < 3.0
                );

                settings.iblEnabled = !(
                    finalStage == 3 &&
                    finalStageTime >= 2.0
                );

                settings.skyboxEnabled = !(
                    finalStage == 4 &&
                    finalStageTime >= 2.0
                );

                if (!settings.pbrEnabled)
                    finalBasicSeen = true;

                if (finalBasicSeen && settings.pbrEnabled)
                    finalRestored = true;

                if (!settings.iblEnabled)
                    finalOptionsMask |= 1u;

                if (
                    (finalOptionsMask & 1u) &&
                    settings.iblEnabled
                )
                    finalOptionsMask |= 2u;

                if (!settings.skyboxEnabled)
                    finalOptionsMask |= 4u;

                if (
                    (finalOptionsMask & 4u) &&
                    settings.skyboxEnabled
                )
                    finalOptionsMask |= 8u;

                // ==============================
                // VEHICLE TRANSFORM COVERAGE
                // ==============================

                if (
                    (finalStage == 1 || hazard) &&
                    finalStageTime >= 2.0
                ) {

                    const float yaw =
                        hazard ? 90.0f : 45.0f;

                    if (vehicleYaw != yaw) {

                        vehicleYaw = yaw;

                        carTransform.position =
                            glm::vec3(
                                1.5f, 0.0f, -1.0f
                            );

                        carTransform.rotation.y =
                            vehicleYaw;

                        // Request fresh GPU readback
                        // after changing the transform.

                        verifyBeamUpload = true;

                        lastVerifiedRear =
                            RearLampLevels{
                                -1.0f, -1.0f
                            };

                        signalVerifiedStates = 0u;

                        finalRotated = true;
                    }
                }

                // ==============================
                // SETTLED LIGHT INTENSITIES
                // ==============================

                if (finalStageTime >= 1.0) {

                    auto near = [](float a, float b) {

                        return std::isfinite(a) &&
                            std::abs(a - b) < 0.00001f;
                    };

                    if (
                        !near(
                            s.headlamps.posX,
                            head ? 1.f : 0.f
                        ) ||

                        !near(
                            s.headlamps.negX,
                            head ? 1.f : 0.f
                        ) ||

                        !near(
                            s.rearLamps.tail,
                            head ? 1.f : 0.f
                        ) ||

                        !near(
                            s.rearLamps.brake,
                            brake ? 1.f : 0.f
                        ) ||

                        !near(
                            s.signals.reverse,
                            hazard ? 1.f : 0.f
                        )
                    ) {

                        throw std::runtime_error(
                            "Final settled level mismatch"
                        );
                    }

                    // Verify independent signal channels.

                    if (
                        (
                            !brake && !hazard &&
                            (
                                s.signals.left != 0 ||
                                s.signals.right != 0
                            )
                        ) ||

                        (
                            brake &&
                            s.signals.right != 0
                        ) ||

                        (
                            hazard &&
                            s.signals.left != s.signals.right
                        )
                    ) {

                        throw std::runtime_error(
                            "Final signal channel mismatch"
                        );
                    }

                    // Both ON and OFF phases are required.

                    if (brake)
                        finalBlinkMask |=
                            s.signals.left > 0 ? 1u : 2u;

                    if (hazard)
                        finalBlinkMask |=
                            s.signals.left > 0 ? 4u : 8u;
                }

            } else {

                // Fixed camera for matched benchmarks.

                if (camera.getMode() != CameraMode::FirstPerson)
                    camera.setMode(CameraMode::FirstPerson);
            }

            finalCabin =
                !interiorOff && settings.pbrEnabled
                ? VehicleInteriorLighting::level(
                    s.headlamps.posX,
                    s.headlamps.negX
                )
                : 0.f;
        }

        updateCameraTarget();
        camera.update(cameraTarget, deltaTime);

        if (finalBench) {
            glFinish();
            finalRenderStart = glfwGetTime();
        }
        if(session.started && !session.finished()){

            const auto& p=driving.state();

            bool reached=false;


            if(session.timed() && challengeTarget){

                RoadGraph::Point player{

                    p.x,p.z
                };


                auto& nav=cityMap->nav;

                nav.update(player,deltaTime);


                double distance=std::hypot(

                    player.x-challengeTarget->x,

                    player.z-challengeTarget->z
                );


                reached=distance<=5.0;


                cityMap->missionMode=true;

                cityMap->missionStop.reset();


                double shownDistance=

                    nav.route.valid

                        ?nav.route.length

                        :distance;


                cityMap->missionStatus=

                    "Destination "+

                    std::to_string(

                        int(std::round(shownDistance))

                    )+" m";
            }


            session.update(

                sessionDt,

                passenger?passenger->completed():0,

                reached,

                driving.health().destroyed()
            );


            if(session.finished()){

                resultStarted=glfwGetTime();


                std::cout

                    <<"MISSION "

                    <<(

                        session.result==

                            NeonSession::Result::Completed

                        ?"COMPLETED":"FAILED"
                    )

                    <<" | rides="

                    <<(passenger?passenger->completed():0)

                    <<" | remaining_s="

                    <<session.remaining

                    <<'\n';
            }
        }


        const double perfRenderStart=glfwGetTime();
        renderFrame(
            camera, settings, sceneLights, width, height, 0
        );

        if (cityMap && !finalTest) {

            const auto& p = driving.state();

            cityMap->draw(
                {p.x,p.z},p.yaw,false
            );
        }

        if (hud && !finalTest) {

            const auto& p = driving.state();

            using Gear =
                VehicleDrivingController::Gear;

            NeonHUD::Telemetry t;

            t.speed = p.speed;

            t.gear =
                p.gear == Gear::Forward ? 'D' :
                p.gear == Gear::Reverse ? 'R' : 'N';

            t.braking = p.braking;

            t.health = driving.health().value();

            t.destroyed =
                driving.health().destroyed();

            t.deadTime =
                driving.health().destroyedSeconds();

            t.respawnDelay =
                VehicleHealth::respawnDelay;

            if (passenger) {

                t.mission = true;

                t.status = cityMap->missionStatus;

                if (
                    (t.status == "PICKUP" ||
                     t.status == "DROPOFF") &&
                    cityMap->nav.route.valid
                ){

                    t.status +=
                        " " +
                        std::to_string(
                            int(std::round(
                                cityMap->nav.route.length
                            ))
                        ) + " M";
                }

                t.rides = passenger->completed();

                t.cancelled = passenger->cancelled();

                t.hold = passenger->hold();

                t.dwell = Passenger::System::dwell;
            }

            t.sessionActive=session.started;

            t.timeChallenge=session.timed();


            if(session.timed()){

                t.mission=true;

                t.countdown=session.clock();

                t.status=cityMap->missionStatus;

                t.hold=session.remaining;

                t.dwell=NeonSession::duration;
            }


            if(session.finished()){

                bool success=

                    session.result==

                        NeonSession::Result::Completed;


                std::string reason;


                switch(session.result){

                    case NeonSession::Result::Completed:

                        reason=session.timed()

                            ?"Destination reached"

                            :"Passenger rides: 2/2";

                        break;


                    case NeonSession::Result::Destroyed:

                        reason="Vehicle destroyed";

                        break;


                    case NeonSession::Result::Timeout:

                        reason="Time expired";

                        break;


                    case NeonSession::Result::NoRoute:

                        reason="No reachable destination";

                        break;


                    default:

                        break;
                }


                hud->drawResult(

                    width,height,

                    success,reason
                );

            }else{

                hud->draw(
                width,height,t,
                camera.getMode()==CameraMode::FirstPerson
            );

            }
        }

        const double perfRenderMs=

            (glfwGetTime()-perfRenderStart)*1000;
        if (finalTest) {

            double renderMs = 0.0;

            if (finalBench) {

                glFinish();

                renderMs = 1000.0 * (
                    glfwGetTime() - finalRenderStart
                );
            }

            if (glGetError() != GL_NO_ERROR)
                throw std::runtime_error(
                    "Final test OpenGL error"
                );

            ++finalFrames;

            if (finalSuite) {

                const bool lit = finalCabin > 0.0f;

                if (
                    interiorLitFrames - finalLitBefore
                        != (lit ? 1u : 0u) ||

                    interiorDarkFrames - finalDarkBefore
                        != (lit ? 0u : 1u)
                ) {

                    throw std::runtime_error(
                        "Final cabin activation mismatch"
                    );
                }

                // Capture one settled framebuffer
                // during each demonstration stage.

                if (
                    finalStageTime >= 1.0 &&
                    !(finalStageMask & (1u << finalStage))
                ) {

                    saveFramebuffer(
                        finalOutput / (
                            "stage_" +
                            std::to_string(finalStage) +
                            ".ppm"
                        ),
                        width,
                        height
                    );

                    finalStageMask |= 1u << finalStage;
                }

                // Do not allow the suite to finish until
                // all required coverage has been obtained.

                if (
                    finalStage == 7 &&
                    finalStageTime >= 3.8
                ) {

                    if (
                        finalStageMask != 255u ||
                        finalCameraMask != 31u ||
                        finalBlinkMask != 15u ||
                        finalOptionsMask != 15u ||
                        !finalBasicSeen ||
                        !finalRestored ||
                        !finalRotated ||
                        interiorLitFrames == 0 ||
                        interiorDarkFrames == 0
                    ) {

                        throw std::runtime_error(
                            "Incomplete final lighting coverage"
                        );
                    }

                    finalDone = true;
                }

            } else if (finalFrames == 240u) {

                saveFramebuffer(
                    finalOutput / "cockpit.ppm",
                    width,
                    height
                );

                finalDone = true;
            }

            // First 60 benchmark frames are warmup.
            // The following 180 frames are measured.

            if (finalSuite || finalFrames > 60u) {

                const auto& s =
                    automaticLightingSnapshot;

                finalCSV
                    << finalFrames << ','
                    << finalStage << ','
                    << finalStageTime << ','

                    << static_cast<int>(
                        camera.getMode()
                    ) << ','

                    << settings.pbrEnabled << ','
                    << settings.iblEnabled << ','
                    << settings.skyboxEnabled << ','
                    << vehicleYaw << ','

                    << s.headlamps.posX << ','
                    << s.rearLamps.tail << ','
                    << s.rearLamps.brake << ','

                    << s.signals.left << ','
                    << s.signals.right << ','
                    << s.signals.reverse << ','

                    << finalCabin << ','
                    << renderMs << ','
                    << width << ','
                    << height << '\n';

                if (!finalCSV)
                    throw std::runtime_error(
                        "Final CSV write failed"
                    );
            }

            if (finalDone)
                glfwSetWindowShouldClose(
                    window,
                    GLFW_TRUE
                );
        }


        glfwSwapBuffers(window);
        ++frameCount;

        double now = glfwGetTime();

        const double perfFrameMs=

            (now-(perfLastSwap>0
                ?perfLastSwap:perfStart))*1000;

        perfLastSwap=now;


        if(perfLog && cityMap && !finalTest &&

            perf.record(

                perfFrameMs,

                perfRenderMs,

                now,

                perfCounts
            )

        ){

            const auto& m=perf.metrics;

            std::cout

                <<"PERF | opt="<<NeonPerf::enabled()

                <<" | fps="<<m.fps

                <<" | frame_ms="<<m.frameMs

                <<" | p95_ms="<<m.p95Ms

                <<" | render_cpu_ms="<<m.renderMs

                <<" | cpu_pct="<<m.cpu

                <<" | peak_rss_mib="<<m.peakMiB

                <<" | culled="
                <<m.culled<<"/"<<m.tested

                <<'\n';
        }
        double fpsElapsed = now - fpsTimer;

        if (fpsElapsed >= 1.0) {
            currentFps = frameCount / fpsElapsed;
            frameCount = 0;
            fpsTimer = now;
        }

        if (now - titleTimer >= 0.1) {
            const char* renderMode =
                !settings.pbrEnabled ? "Basic" :
                settings.iblEnabled ? "PBR + IBL" : "PBR";

            std::ostringstream title;

            title << "NeonDrive | " << renderMode;
            if (automaticLightingEnabled) title << " | Auto lights";

            if (settings.shadowsEnabled &&
                sceneLights.getPrimaryDirectional() != nullptr)
                title << " + PCF";

            if (settings.pbrEnabled && settings.contactEnabled)
                title << " + AO";

            if (runtimeShader &&
                independentHeadlamps &&
                settings.pbrEnabled)
                title << " + Headlights";

            if (options.nightPreview)
                title << " | Night";

            title << " | " << camera.getModeName();

            if (independentHeadlamps) {
                HeadlampLevels levels = car.getHeadlampLevels();

                title << " | Lamps: +X "
                      << std::fixed << std::setprecision(0)
                      << levels.posX * 100.0f
                      << "% / -X "
                      << levels.negX * 100.0f << "%";
            }

            if (independentRearLamps) {
                const auto rear = car.getRearLampLevels();

                title << " | Tail: " << std::fixed << std::setprecision(0)
                      << rear.tail * 100.0f << "% | Brake: "
                      << rear.brake * 100.0f << "%";
            }


            if (signalRuntime) {

                const auto signalLevels =
                    car.getSignalLampLevels();

                title << " | Signal L:"
                      << (signalLevels.left > 0 ? "ON" : "OFF")
                      << " R:"
                      << (signalLevels.right > 0 ? "ON" : "OFF")
                      << " Rev:"
                      << (signalLevels.reverse > 0 ? "ON" : "OFF");
            }

            if (drivingEnabled) {

                const auto& d = driving.state();

                using Gear = VehicleDrivingController::Gear;

                const char* gear =
                    d.gear == Gear::Reverse ? "R" :
                    d.gear == Gear::Forward ? "D" : "N";

                title << " | "
                      << std::fixed << std::setprecision(1)
                      << std::abs(d.speed) * 3.6
                      << " km/h | Gear: " << gear
                      << " | Health: " << std::setprecision(0)
                      << driving.health().value() << "%";

                if (driving.health().destroyed())
                    title << " | DESTROYED";

                if (drivingAudit) {

                    std::cout << "DRIVE x=" << d.x
                              << " z=" << d.z
                              << " yaw=" << d.yaw
                              << " speed=" << d.speed * 3.6
                              << " gear=" << gear
                              << " brake=" << d.braking
                              << " steering=" << d.steering
                              << " brakeLevel=" << car.getRearLampLevels().brake
                              << " reverseLevel=" << car.getSignalLampLevels().reverse
                              << std::endl;
                }
            }

            title << " | Steering: "
                  << std::fixed << std::setprecision(1)
                  << car.getSteeringAngle()
                  << " deg | Exposure: "
                  << std::setprecision(2)
                  << settings.exposure
                  << " | FPS: "
                  << std::setprecision(0)
                  << currentFps;

            glfwSetWindowTitle(window, title.str().c_str());

            titleTimer = now;
        }
    }

    if (interiorAudit) {

        std::cout
            << "Interior audit checks: "
            << interiorChecks << '\n'

            << "Interior lit frames: "
            << interiorLitFrames << '\n'

            << "Interior dark frames: "
            << interiorDarkFrames << '\n';

        if (interiorChecks == 0)
            throw std::runtime_error(
                "No interior audit checks executed"
            );

        std::cout << "INTERIOR PASS AUDIT PASSED\n";
    }

    exteriorAudit.report();

    if (finalTest) {

        finalCSV.close();

        if (!finalDone || !finalCSV)
            throw std::runtime_error(
                "Final lighting test interrupted"
            );

        std::cout
            << "FINAL LIGHTING TEST PASSED: "
            << finalMode << '\n';
    }

    glfwSetScrollCallback(window, nullptr);
    glfwSetWindowUserPointer(window, nullptr);
}

// ==================================================
// ENTRY POINT
// ==================================================

int main(int argc, char* argv[]) {
    ExecutionOptions options;

    try {
        options = loadExecutionOptions();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return -1;
    }

    glfwSetErrorCallback(errorCallback);

    if (!glfwInit()) {
        std::cerr << "Failed to initialize GLFW\n";
        return -1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
    glfwWindowHint(GLFW_DEPTH_BITS, 24);
    glfwWindowHint(GLFW_SAMPLES, 4);

    GLFWwindow* window = glfwCreateWindow(
        WINDOW_WIDTH, WINDOW_HEIGHT,
        "NeonDrive | Integrated Vehicle Lights",
        nullptr, nullptr
    );

    if (!window) {
        std::cerr << "Failed to create window\n";
        glfwTerminate();
        return -1;
    }

    glfwMakeContextCurrent(window);

    if (!gladLoadGL(
        reinterpret_cast<GLADloadfunc>(glfwGetProcAddress)
    )) {
        std::cerr << "Failed to initialize GLAD\n";

        glfwDestroyWindow(window);
        glfwTerminate();

        return -1;
    }

    glfwSwapInterval(1);

    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glEnable(GL_MULTISAMPLE);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    glFrontFace(GL_CCW);
    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);
    glEnable(GL_TEXTURE_CUBE_MAP_SEAMLESS);
    glDisable(GL_FRAMEBUFFER_SRGB);

    printGraphicsInformation();

    std::string defaultModel = options.diagnosticCount() > 0
        ? PROJECT_ROOT + "/assets/models/car_final.glb"
        : PROJECT_ROOT + "/assets/models/car_signal_emissive.glb";

    std::string modelPath = argc > 1 ? argv[1] : defaultModel;

    std::string hdrPath = argc > 2
        ? argv[2]
        : PROJECT_ROOT + "/assets/skyboxes/studio_small_03.hdr";

    int exitCode = 0;

    try {
        // Explicit HDR arguments always win.
        // Preserve legacy test environments.

        const auto signal =
            readEnvironmentVariable("NEONDRIVE_SIGNAL_MODE");

        if (
            argc <= 2 &&
            fs::path(modelPath).filename() == "car_signal_emissive.glb" &&
            options.diagnosticCount() == 0 &&
            !options.nightPreview &&
            !options.beamMotion &&
            !options.rearBrakeDemo &&
            !options.rearBrakeOverride &&
            !readFlag("NEONDRIVE_HEADLAMP_DEMO") &&
            !std::getenv("NEONDRIVE_HEADLAMP_POSX") &&
            !std::getenv("NEONDRIVE_HEADLAMP_NEGX") &&
            !readFlag("NEONDRIVE_AUTO_LIGHT_DEMO") &&
            readEnvironmentVariable("NEONDRIVE_FINAL_LIGHTING").empty() &&
            (signal.empty() || signal == "off") &&
            !readFlag("NEONDRIVE_SIGNAL_REVERSE") &&
            !readFlag("NEONDRIVE_DRIVING_OFF") &&
            !readFlag("NEONDRIVE_TRAINING_PAD")
        ) {

            hdrPath =
                PROJECT_ROOT +
                "/assets/skyboxes/city_day.hdr";

            if (!fs::is_regular_file(hdrPath)) {

                throw std::runtime_error(
                    "Missing outdoor HDR: " + hdrPath
                );
            }
        }

        std::cout
            << "HDR environment: "
            << hdrPath
            << std::endl;

        bool restartSession=false;

        bool returningToMenu=false;


        do{

            restartSession=false;

            if(returningToMenu){

                // Keep the existing GLFW window.

                glfwMakeContextCurrent(window);

                glfwSetScrollCallback(window,nullptr);

                glfwSetWindowUserPointer(window,nullptr);

                glfwSetInputMode(

                    window,

                    GLFW_CURSOR,

                    GLFW_CURSOR_NORMAL
                );


                // Clear old graphics bindings.

                glUseProgram(0);

                glBindVertexArray(0);

                glBindFramebuffer(GL_FRAMEBUFFER,0);

                glBindRenderbuffer(GL_RENDERBUFFER,0);

                glBindBuffer(GL_ARRAY_BUFFER,0);

                glBindBuffer(GL_PIXEL_PACK_BUFFER,0);

                glBindBuffer(GL_PIXEL_UNPACK_BUFFER,0);


                // Reset pixel transfer settings.

                glPixelStorei(GL_PACK_ALIGNMENT,4);

                glPixelStorei(GL_UNPACK_ALIGNMENT,4);

                glPixelStorei(GL_PACK_ROW_LENGTH,0);

                glPixelStorei(GL_UNPACK_ROW_LENGTH,0);

                glPixelStorei(GL_PACK_SKIP_ROWS,0);

                glPixelStorei(GL_UNPACK_SKIP_ROWS,0);

                glPixelStorei(GL_PACK_SKIP_PIXELS,0);

                glPixelStorei(GL_UNPACK_SKIP_PIXELS,0);


                // Restore initial engine rendering state.

                glActiveTexture(GL_TEXTURE0);

                glEnable(GL_DEPTH_TEST);

                glDepthFunc(GL_LESS);

                glDepthMask(GL_TRUE);

                glClearDepth(1.0);

                glColorMask(

                    GL_TRUE,GL_TRUE,

                    GL_TRUE,GL_TRUE
                );

                glEnable(GL_MULTISAMPLE);

                glEnable(GL_CULL_FACE);

                glCullFace(GL_BACK);

                glFrontFace(GL_CCW);

                glEnable(GL_TEXTURE_CUBE_MAP_SEAMLESS);

                glDisable(GL_BLEND);

                glDisable(GL_SCISSOR_TEST);

                glDisable(GL_POLYGON_OFFSET_FILL);

                glDisable(GL_FRAMEBUFFER_SRGB);

                glDisable(GL_STENCIL_TEST);

                glDisable(GL_RASTERIZER_DISCARD);

                glPolygonMode(

                    GL_FRONT_AND_BACK,GL_FILL
                );


                glDrawBuffer(GL_BACK);

                glReadBuffer(GL_BACK);


                int fw=0,fh=0;

                glfwGetFramebufferSize(

                    window,&fw,&fh
                );

                glViewport(0,0,fw,fh);


                // Report stale OpenGL errors.

                for(GLenum e=glGetError();
                    e!=GL_NO_ERROR;
                    e=glGetError()){

                    std::cerr

                        <<"PREVIOUS SESSION GL ERROR: 0x"

                        <<std::hex<<e

                        <<std::dec<<'\n';
                }


                std::cout

                    <<"SESSION GRAPHICS RESET: COMPLETE"

                    <<std::endl;
            }




            runScene(

                window,

                modelPath,

                hdrPath,

                options,

                restartSession,

                returningToMenu
            );


            returningToMenu=restartSession;

        }while(

            restartSession &&

            !glfwWindowShouldClose(window)
        );
    } catch (const std::exception& error) {
        std::cerr << "\nEngine Error: " << error.what() << '\n';
        exitCode = -1;
    }

    glfwSetScrollCallback(window, nullptr);
    glfwSetWindowUserPointer(window, nullptr);

    glfwDestroyWindow(window);
    glfwTerminate();

    if (exitCode == 0)
        std::cout << "\nNeonDrive engine closed successfully.\n";

    return exitCode;
}