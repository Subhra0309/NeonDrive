#pragma once

// =====================================
// NEONDRIVE MODULE: Camera.hpp
// =====================================


// =====================================
// COMPONENT: Camera.hpp
// =====================================


#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>


// ==================================================
// AVAILABLE CAMERA MODES
// ==================================================

enum class CameraMode {

    ThirdPerson = 0,

    FirstPerson = 1,

    Hood = 2,

    Orbit = 3,

    TopDown = 4
};


// ==================================================
// VEHICLE CAMERA TARGET
// ==================================================

struct CameraTarget {

    glm::vec3 position{0.0f};

    float yawDegrees = 0.0f;

    float length = 4.5f;

    float width = 1.8f;

    float height = 1.4f;
};


// ==================================================
// CAMERA CLASS
// ==================================================

class Camera {

public:

    Camera() = default;

    // Camera mode management
    void setMode(CameraMode newMode);

    void nextMode();

    CameraMode getMode() const;

    const char* getModeName() const;


    // Camera input
    void processMouseMovement(
        float xOffset,
        float yOffset
    );

    void processScroll(float scrollOffset);

    void reset();

    void setCityCollision(bool enabled){

        cityCollision_=enabled;

        cityCameraFraction_=1.0f;
    }


    // Update camera relative to vehicle
    void update(
        const CameraTarget& target,
        float deltaTime
    );


    // Rendering matrices
    glm::mat4 getViewMatrix() const;

    glm::mat4 getProjectionMatrix(
        float aspectRatio
    ) const;


    // Current camera properties
    glm::vec3 getPosition() const;

    float getFieldOfView() const;

    float getZoomValue() const;

    bool isOrthographic() const;


private:

    CameraMode mode = CameraMode::ThirdPerson;


    // Current camera transformation
    glm::vec3 position{0.0f, 3.0f, -8.0f};

    glm::quat orientation{
        1.0f, 0.0f, 0.0f, 0.0f
    };


    // PHASE 7: Smoothed camera pose in vehicle coordinates.
    glm::vec3 localPosition{0.0f};
    glm::quat localOrientation{1.0f, 0.0f, 0.0f, 0.0f};

    // Smooth movement parameters
    bool snapNextUpdate = true;

    bool cityCollision_=false;

    float cityCameraFraction_=1.0f;

    float positionResponsiveness = 8.0f;

    float rotationResponsiveness = 10.0f;

    float zoomResponsiveness = 10.0f;


    // Third-person camera
    float chaseDistance = 7.5f;

    float chaseYawOffset = 0.0f;

    float chasePitch = 18.0f;


    // Orbit camera
    float orbitDistance = 8.0f;

    float orbitYawOffset = 135.0f;

    float orbitPitch = 22.0f;


    // First-person and hood camera
    float lookYawOffset = 0.0f;

    float lookPitch = 0.0f;

    float firstPersonFov = 65.0f;

    float hoodFov = 60.0f;


    // Top-down camera
    float targetOrthoSize = 10.0f;

    float currentOrthoSize = 10.0f;


    // Current perspective field of view
    float currentFov = 55.0f;


    // Projection clipping planes
    float nearPlane = 0.07f;

    float farPlane = 300.0f;


    // Internal mathematical functions
    static glm::vec3 directionFromAngles(
        float yawDegrees,
        float pitchDegrees
    );

    static glm::quat createOrientation(
        const glm::vec3& eye,
        const glm::vec3& target,
        const glm::vec3& up
    );

    static float smoothingFactor(
        float responsiveness,
        float deltaTime
    );

    static bool isExteriorMode(
        CameraMode cameraMode
    );
};
