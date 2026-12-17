#pragma once

// =====================================
// NEONDRIVE MODULE: Foundation.hpp
// =====================================


// =====================================
// COMPONENT: Transform.hpp
// =====================================


#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>


struct Transform {

    glm::vec3 position = {
        0.0f,
        0.0f,
        0.0f
    };

    // Rotation stored in degrees
    glm::vec3 rotation = {
        0.0f,
        0.0f,
        0.0f
    };

    glm::vec3 scale = {
        1.0f,
        1.0f,
        1.0f
    };


    glm::mat4 getModelMatrix() const {

        glm::mat4 model(1.0f);


        // Translation
        model = glm::translate(
            model,
            position
        );


        // Rotation around Y-axis
        model = glm::rotate(
            model,
            glm::radians(rotation.y),
            glm::vec3(0.0f, 1.0f, 0.0f)
        );


        // Rotation around X-axis
        model = glm::rotate(
            model,
            glm::radians(rotation.x),
            glm::vec3(1.0f, 0.0f, 0.0f)
        );


        // Rotation around Z-axis
        model = glm::rotate(
            model,
            glm::radians(rotation.z),
            glm::vec3(0.0f, 0.0f, 1.0f)
        );


        // Scaling
        model = glm::scale(
            model,
            scale
        );

        return model;
    }
};
