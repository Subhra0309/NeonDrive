#pragma once

// =====================================
// NEONDRIVE MODULE: Rendering.hpp
// =====================================


// =====================================
// COMPONENT: Shader.hpp
// =====================================

#include "Performance.hpp"

#include <glad/gl.h>
#include <glm/glm.hpp>

#include <string>

class Shader {

public:

    Shader(
        const std::string& vertexPath,
        const std::string& fragmentPath
    );

    ~Shader();

    // Prevent duplicate ownership of GPU resources
    Shader(const Shader&) = delete;
    Shader& operator=(const Shader&) = delete;

    // Activate shader program
    void use() const;

    GLuint getID() const;

    // Uniform functions
    void setBool(
        const std::string& name,
        bool value
    ) const;

    void setInt(
        const std::string& name,
        int value
    ) const;

    void setFloat(
        const std::string& name,
        float value
    ) const;

    void setVec3(
        const std::string& name,
        const glm::vec3& value
    ) const;

    void setMat4(
        const std::string& name,
        const glm::mat4& value
    ) const;

private:

    GLuint programID = 0;

    static std::string readFile(
        const std::string& filePath
    );

    static GLuint compileShader(
        GLenum type,
        const std::string& source
    );

    mutable NeonPerf::Locations locations_;

    GLint queryUniformLocation(
        const std::string& name
    ) const;

    GLint uniformLocation(
        const std::string& name
    ) const {

        return locations_.get(

            name,

            [&](){
                return queryUniformLocation(name);
            },

            NeonPerf::enabled()
        );
    }
};


// =====================================
// COMPONENT: Mesh.hpp
// =====================================


#include <glad/gl.h>
#include <glm/glm.hpp>
#include <vector>

struct Vertex {
    glm::vec3 position{0.0f};
    glm::vec3 normal{0.0f};

    glm::vec2 texCoords{0.0f};
    glm::vec2 normalTexCoords{0.0f};
    glm::vec2 metallicRoughnessTexCoords{0.0f};

    // Independent emissive texture UV coordinates.
    glm::vec2 emissiveTexCoords{0.0f};
};

class Mesh {
public:
    Mesh(
        const std::vector<Vertex>& vertices,
        const std::vector<unsigned int>& indices
    );

    ~Mesh();

    Mesh(const Mesh&) = delete;
    Mesh& operator=(const Mesh&) = delete;

    void draw() const;

    static Mesh createCube();
    static Mesh createPlane();

private:
    GLuint VAO = 0;
    GLuint VBO = 0;
    GLuint EBO = 0;

    GLsizei indexCount = 0;
};
