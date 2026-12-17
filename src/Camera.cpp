#include "Camera.hpp"
#include "City.hpp"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <cmath>

namespace {

const glm::vec3 WORLD_UP(0.0f, 1.0f, 0.0f);

constexpr float MOUSE_SENSITIVITY = 0.22f;
constexpr float ZOOM_SENSITIVITY = 0.16f;

}


// ==================================================
// CAMERA MODE MANAGEMENT
// ==================================================

void Camera::setMode(CameraMode newMode) {

    if (mode == newMode) {
        return;
    }

    // Switch directly to the selected camera's local pose.
    snapNextUpdate = true;

    mode = newMode;
}


void Camera::nextMode() {

    int next = (static_cast<int>(mode) + 1) % 5;

    setMode(static_cast<CameraMode>(next));
}


CameraMode Camera::getMode() const {

    return mode;
}


const char* Camera::getModeName() const {

    switch (mode) {

        case CameraMode::ThirdPerson:
            return "Third Person";

        case CameraMode::FirstPerson:
            return "First Person";

        case CameraMode::Hood:
            return "Hood";

        case CameraMode::Orbit:
            return "Orbit";

        case CameraMode::TopDown:
            return "Top Down";

        default:
            return "Unknown";
    }
}


bool Camera::isExteriorMode(
    CameraMode cameraMode
) {

    return cameraMode == CameraMode::ThirdPerson ||
           cameraMode == CameraMode::Orbit;
}


// ==================================================
// DIRECTION VECTOR
// ==================================================

glm::vec3 Camera::directionFromAngles(
    float yawDegrees,
    float pitchDegrees
) {

    float yaw = glm::radians(yawDegrees);
    float pitch = glm::radians(pitchDegrees);

    glm::vec3 direction;

    direction.x =
        std::sin(yaw) * std::cos(pitch);

    direction.y =
        std::sin(pitch);

    direction.z =
        std::cos(yaw) * std::cos(pitch);

    return glm::normalize(direction);
}


// ==================================================
// QUATERNION CAMERA ORIENTATION
// ==================================================

glm::quat Camera::createOrientation(
    const glm::vec3& eye,
    const glm::vec3& target,
    const glm::vec3& up
) {

    glm::vec3 forward =
        glm::normalize(target - eye);

    glm::vec3 right =
        glm::normalize(glm::cross(forward, up));

    glm::vec3 correctedUp =
        glm::normalize(glm::cross(right, forward));

    glm::mat3 rotationMatrix(
        right,
        correctedUp,
        -forward
    );

    return glm::normalize(
        glm::quat_cast(rotationMatrix)
    );
}


// ==================================================
// FRAME-RATE-INDEPENDENT SMOOTHING
// ==================================================

float Camera::smoothingFactor(
    float responsiveness,
    float deltaTime
) {

    float safeDeltaTime =
        std::max(deltaTime, 0.0f);

    return 1.0f -
        std::exp(-responsiveness * safeDeltaTime);
}


// ==================================================
// MOUSE INPUT
// ==================================================

void Camera::processMouseMovement(
    float xOffset,
    float yOffset
) {

    float horizontal =
        xOffset * MOUSE_SENSITIVITY;

    float vertical =
        yOffset * MOUSE_SENSITIVITY;

    switch (mode) {

        case CameraMode::ThirdPerson:

            chaseYawOffset -= horizontal;

            chaseYawOffset = std::clamp(
                chaseYawOffset,
                -175.0f,
                175.0f
            );

            chasePitch = std::clamp(
                chasePitch + vertical,
                5.0f,
                75.0f
            );

            break;


        case CameraMode::Orbit:

            orbitYawOffset -= horizontal;

            orbitYawOffset = std::remainder(
                orbitYawOffset,
                360.0f
            );

            orbitPitch = std::clamp(
                orbitPitch + vertical,
                5.0f,
                80.0f
            );

            break;


        case CameraMode::FirstPerson:
        case CameraMode::Hood:

            lookYawOffset -= horizontal;

            lookYawOffset = std::clamp(
                lookYawOffset,
                -85.0f,
                85.0f
            );

            lookPitch = std::clamp(
                lookPitch - vertical,
                -40.0f,
                40.0f
            );

            break;


        case CameraMode::TopDown:

            // Keep the top-down camera north-up.
            break;
    }
}


// ==================================================
// CONTINUOUS CAMERA ZOOM
// ==================================================

void Camera::processScroll(float scrollOffset) {

    float safeOffset = std::clamp(
        scrollOffset,
        -20.0f,
        20.0f
    );

    float zoomMultiplier =
        std::exp(-safeOffset * ZOOM_SENSITIVITY);

    switch (mode) {

        case CameraMode::ThirdPerson:

            chaseDistance = std::clamp(
                chaseDistance * zoomMultiplier,
                4.5f,
                18.0f
            );

            break;


        case CameraMode::Orbit:

            orbitDistance = std::clamp(
                orbitDistance * zoomMultiplier,
                4.5f,
                25.0f
            );

            break;


        case CameraMode::FirstPerson:

            firstPersonFov = std::clamp(
                firstPersonFov * zoomMultiplier,
                40.0f,
                85.0f
            );

            break;


        case CameraMode::Hood:

            hoodFov = std::clamp(
                hoodFov * zoomMultiplier,
                40.0f,
                85.0f
            );

            break;


        case CameraMode::TopDown:

            targetOrthoSize = std::clamp(
                targetOrthoSize * zoomMultiplier,
                3.0f,
                35.0f
            );

            break;
    }
}


// ==================================================
// RESET CAMERA SETTINGS
// ==================================================

void Camera::reset() {

    chaseDistance = 7.5f;
    chaseYawOffset = 0.0f;
    chasePitch = 18.0f;

    orbitDistance = 8.0f;
    orbitYawOffset = 135.0f;
    orbitPitch = 22.0f;

    lookYawOffset = 0.0f;
    lookPitch = 0.0f;

    firstPersonFov = 65.0f;
    hoodFov = 60.0f;

    targetOrthoSize = 10.0f;
}


// ==================================================
// MAIN CAMERA UPDATE
// ==================================================

void Camera::update(
    const CameraTarget& worldTarget,
    float deltaTime
) {
    // Calculate the desired camera pose in vehicle-local space.
    CameraTarget target = worldTarget;
    target.position = glm::vec3(0.0f);
    target.yawDegrees = 0.0f;

    // Preserve the original north-up top-down view.
    const float referenceYaw =
        mode == CameraMode::TopDown ? 0.0f : worldTarget.yawDegrees;

    const glm::quat vehicleRotation = glm::angleAxis(
        glm::radians(referenceYaw), WORLD_UP
    );

    // Apply the CURRENT vehicle pose, without world-space smoothing.
    const auto publishPose = [&]() {
        position = worldTarget.position + vehicleRotation * localPosition;
        orientation = glm::normalize(vehicleRotation * localOrientation);

        if(cityCollision_ && isExteriorMode(mode)){

            const glm::vec3 anchor=

                worldTarget.position+

                vehicleRotation*glm::vec3(

                    0.f,

                    std::max(worldTarget.height,.1f)*

                    (mode==CameraMode::ThirdPerson
                        ?.60f:.55f),

                    mode==CameraMode::ThirdPerson
                        ?.5f:0.f
                );


            const auto desired=position;


            // Check the entire camera path.

            const double limit=

                CityVisual::safeFraction(

                    {anchor.x,anchor.y,anchor.z},

                    {desired.x,desired.y,desired.z}
                );


            // Immediate contraction.
            // Smooth distance recovery.

            cityCameraFraction_=float(

                CityVisual::recover(

                    cityCameraFraction_,

                    limit,

                    deltaTime
                )
            );


            cityCameraFraction_=std::min(

                cityCameraFraction_,

                float(limit)
            );


            if(cityCameraFraction_<.9999f){

                position=glm::mix(

                    anchor,

                    desired,

                    cityCameraFraction_
                );


                // Continue looking toward the vehicle.

                if(glm::length(position-anchor)>.05f){

                    orientation=createOrientation(

                        position,

                        anchor,

                        WORLD_UP
                    );
                }
            }

        }else{

            cityCameraFraction_=1.f;
        }
    };

    glm::vec3 vehicleForward =
        directionFromAngles(
            target.yawDegrees,
            0.0f
        );

    glm::vec3 vehicleRight =
        glm::normalize(
            glm::cross(vehicleForward, WORLD_UP)
        );

    float vehicleLength =
        std::max(target.length, 0.1f);

    float vehicleWidth =
        std::max(target.width, 0.1f);

    float vehicleHeight =
        std::max(target.height, 0.1f);

    glm::vec3 desiredPosition(0.0f);
    glm::vec3 desiredTarget(0.0f);
    glm::vec3 desiredUp = WORLD_UP;

    float desiredFov = 55.0f;


    // ==================================================
    // THIRD-PERSON CAMERA
    // ==================================================

    if (mode == CameraMode::ThirdPerson) {

        desiredTarget =
            target.position +
            WORLD_UP * (vehicleHeight * 0.60f) +
            vehicleForward * 0.5f;

        glm::vec3 horizontalDirection =
            directionFromAngles(
                target.yawDegrees + chaseYawOffset,
                0.0f
            );

        float pitch = glm::radians(chasePitch);

        glm::vec3 cameraOffset =
            -horizontalDirection *
                (chaseDistance * std::cos(pitch)) +
            WORLD_UP *
                (chaseDistance * std::sin(pitch));

        desiredPosition =
            desiredTarget + cameraOffset;

        desiredFov = 55.0f;
    }


    // ==================================================
    // UPDATED FIRST-PERSON CAMERA
    // ==================================================

    else if (mode == CameraMode::FirstPerson) {

        // Camera height remains unchanged.
        constexpr float heightRatio = 0.78f;

        // Left-hand-drive seat position.
        constexpr float lateralRatio = 0.19f;

        // Previous forward offset: +0.06
        // Updated forward offset:  -0.04
        //
        // Moves the camera backward by 10%
        // of the vehicle's total length.

        constexpr float forwardRatio = -0.04f;

        desiredPosition =
            target.position +
            WORLD_UP * (vehicleHeight * heightRatio) -
            vehicleRight * (vehicleWidth * lateralRatio) +
            vehicleForward * (vehicleLength * forwardRatio);

        glm::vec3 lookDirection =
            directionFromAngles(
                target.yawDegrees + lookYawOffset,
                lookPitch
            );

        desiredTarget =
            desiredPosition + lookDirection;

        desiredFov = firstPersonFov;
    }


    // ==================================================
    // HOOD CAMERA
    // ==================================================

    else if (mode == CameraMode::Hood) {

        desiredPosition =
            target.position +
            vehicleForward * (vehicleLength * 0.23f) +
            WORLD_UP * (vehicleHeight * 1.02f);

        glm::vec3 lookDirection =
            directionFromAngles(
                target.yawDegrees + lookYawOffset,
                lookPitch
            );

        desiredTarget =
            desiredPosition + lookDirection;

        desiredFov = hoodFov;
    }


    // ==================================================
    // ORBIT CAMERA
    // ==================================================

    else if (mode == CameraMode::Orbit) {

        desiredTarget =
            target.position +
            WORLD_UP * (vehicleHeight * 0.55f);

        glm::vec3 horizontalDirection =
            directionFromAngles(
                target.yawDegrees + orbitYawOffset,
                0.0f
            );

        float pitch = glm::radians(orbitPitch);

        glm::vec3 cameraOffset =
            -horizontalDirection *
                (orbitDistance * std::cos(pitch)) +
            WORLD_UP *
                (orbitDistance * std::sin(pitch));

        desiredPosition =
            desiredTarget + cameraOffset;

        desiredFov = 45.0f;
    }


    // ==================================================
    // TOP-DOWN CAMERA
    // ==================================================

    else if (mode == CameraMode::TopDown) {

        desiredTarget = target.position;

        desiredPosition =
            target.position +
            glm::vec3(0.0f, 30.0f, 0.0f);

        desiredUp =
            glm::vec3(0.0f, 0.0f, -1.0f);
    }


    // ==================================================
    // CAMERA ORIENTATION
    // ==================================================

    glm::quat desiredOrientation =
        createOrientation(
            desiredPosition,
            desiredTarget,
            desiredUp
        );


    // ==================================================
    // INITIALIZE OR SWITCH CAMERA
    // ==================================================

    if (snapNextUpdate) {

        cityCameraFraction_=1.0f;

        localPosition = desiredPosition;
        localOrientation = desiredOrientation;
        currentFov = desiredFov;
        currentOrthoSize = targetOrthoSize;

        snapNextUpdate = false;
        publishPose();

        return;
    }


    // ==================================================
    // SMOOTH CAMERA POSITION
    // ==================================================

    float positionFactor =
        smoothingFactor(
            positionResponsiveness,
            deltaTime
        );

    localPosition = glm::mix(
        localPosition,
        desiredPosition,
        positionFactor
    );


    // ==================================================
    // SMOOTH CAMERA ROTATION
    // ==================================================

    float rotationFactor =
        smoothingFactor(
            rotationResponsiveness,
            deltaTime
        );

    localOrientation = glm::normalize(
        glm::slerp(
            localOrientation,
            desiredOrientation,
            rotationFactor
        )
    );


    // ==================================================
    // SMOOTH CAMERA ZOOM
    // ==================================================

    float zoomFactor =
        smoothingFactor(
            zoomResponsiveness,
            deltaTime
        );

    currentFov = glm::mix(
        currentFov,
        desiredFov,
        zoomFactor
    );

    currentOrthoSize = glm::mix(
        currentOrthoSize,
        targetOrthoSize,
        zoomFactor
    );

    publishPose();
}


// ==================================================
// VIEW MATRIX
// ==================================================

glm::mat4 Camera::getViewMatrix() const {

    glm::mat4 inverseRotation =
        glm::mat4_cast(
            glm::conjugate(orientation)
        );

    glm::mat4 inverseTranslation =
        glm::translate(
            glm::mat4(1.0f),
            -position
        );

    return inverseRotation * inverseTranslation;
}


// ==================================================
// PROJECTION MATRIX
// ==================================================

glm::mat4 Camera::getProjectionMatrix(
    float aspectRatio
) const {

    float safeAspectRatio =
        std::max(aspectRatio, 0.01f);

    if (isOrthographic()) {

        float halfHeight = currentOrthoSize;

        float halfWidth =
            halfHeight * safeAspectRatio;

        return glm::ortho(
            -halfWidth,
             halfWidth,
            -halfHeight,
             halfHeight,
            nearPlane,
            farPlane
        );
    }

    return glm::perspective(
        glm::radians(currentFov),
        safeAspectRatio,

        cityCollision_ &&

        (mode==CameraMode::ThirdPerson ||
         mode==CameraMode::Orbit)

            ? 0.20f : nearPlane,

        cityCollision_ ? 680.0f : farPlane
    );
}


// ==================================================
// PROPERTY GETTERS
// ==================================================

glm::vec3 Camera::getPosition() const {

    return position;
}


float Camera::getFieldOfView() const {

    return currentFov;
}


float Camera::getZoomValue() const {

    switch (mode) {

        case CameraMode::ThirdPerson:
            return chaseDistance;

        case CameraMode::Orbit:
            return orbitDistance;

        case CameraMode::FirstPerson:
        case CameraMode::Hood:
            return currentFov;

        case CameraMode::TopDown:
            return currentOrthoSize;

        default:
            return 0.0f;
    }
}


bool Camera::isOrthographic() const {

    return mode == CameraMode::TopDown;
}