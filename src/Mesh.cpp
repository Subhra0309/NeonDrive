#include "Rendering.hpp"

#include <cstddef>
#include <limits>
#include <stdexcept>

Mesh::Mesh(
    const std::vector<Vertex>& vertices,
    const std::vector<unsigned int>& indices
) {
    if (vertices.empty() || indices.empty() ||
        indices.size() >
        static_cast<std::size_t>(
            std::numeric_limits<GLsizei>::max()
        )) {
        throw std::runtime_error("Invalid mesh data");
    }

    indexCount = static_cast<GLsizei>(indices.size());

    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    glGenBuffers(1, &EBO);

    glBindVertexArray(VAO);

    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(
        GL_ARRAY_BUFFER,
        vertices.size() * sizeof(Vertex),
        vertices.data(),
        GL_STATIC_DRAW
    );

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    glBufferData(
        GL_ELEMENT_ARRAY_BUFFER,
        indices.size() * sizeof(unsigned int),
        indices.data(),
        GL_STATIC_DRAW
    );

    // Position
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(
        0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex),
        reinterpret_cast<void*>(offsetof(Vertex, position))
    );

    // Normal
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(
        1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex),
        reinterpret_cast<void*>(offsetof(Vertex, normal))
    );

    // Base-color UV
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(
        2, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex),
        reinterpret_cast<void*>(offsetof(Vertex, texCoords))
    );

    // Normal-map UV
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(
        3, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex),
        reinterpret_cast<void*>(offsetof(Vertex, normalTexCoords))
    );

    // Metallic-roughness UV
    glEnableVertexAttribArray(4);
    glVertexAttribPointer(
        4, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex),
        reinterpret_cast<void*>(
            offsetof(Vertex, metallicRoughnessTexCoords)
        )
    );

    // Emissive UV
    glEnableVertexAttribArray(5);
    glVertexAttribPointer(
        5, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex),
        reinterpret_cast<void*>(offsetof(Vertex, emissiveTexCoords))
    );

    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

Mesh::~Mesh() {
    glDeleteBuffers(1, &EBO);
    glDeleteBuffers(1, &VBO);
    glDeleteVertexArrays(1, &VAO);
}

void Mesh::draw() const {
    glBindVertexArray(VAO);
    glDrawElements(GL_TRIANGLES, indexCount, GL_UNSIGNED_INT, nullptr);
    glBindVertexArray(0);
}

// Generate cube.
Mesh Mesh::createCube() {
    std::vector<Vertex> vertices;
    std::vector<unsigned int> indices;

    const glm::vec3 normals[] = {
        { 1.0f,  0.0f,  0.0f},
        {-1.0f,  0.0f,  0.0f},
        { 0.0f,  1.0f,  0.0f},
        { 0.0f, -1.0f,  0.0f},
        { 0.0f,  0.0f,  1.0f},
        { 0.0f,  0.0f, -1.0f}
    };

    const glm::vec2 uv[] = {
        {0.0f, 0.0f},
        {1.0f, 0.0f},
        {1.0f, 1.0f},
        {0.0f, 1.0f}
    };

    for (const auto& normal : normals) {
        glm::vec3 reference =
            glm::abs(normal.y) > 0.9f
                ? glm::vec3(0.0f, 0.0f, 1.0f)
                : glm::vec3(0.0f, 1.0f, 0.0f);

        glm::vec3 right = glm::normalize(glm::cross(reference, normal));
        glm::vec3 up = glm::cross(normal, right);
        glm::vec3 center = normal * 0.5f;

        const glm::vec3 positions[] = {
            center - right * 0.5f - up * 0.5f,
            center + right * 0.5f - up * 0.5f,
            center + right * 0.5f + up * 0.5f,
            center - right * 0.5f + up * 0.5f
        };

        unsigned int base = static_cast<unsigned int>(vertices.size());

        for (int i = 0; i < 4; ++i) {
            Vertex vertex;

            vertex.position = positions[i];
            vertex.normal = normal;
            vertex.texCoords = uv[i];
            vertex.normalTexCoords = uv[i];
            vertex.metallicRoughnessTexCoords = uv[i];
            vertex.emissiveTexCoords = uv[i];

            vertices.push_back(vertex);
        }

        indices.insert(indices.end(), {
            base, base + 1, base + 2,
            base, base + 2, base + 3
        });
    }

    return Mesh(vertices, indices);
}

// Generate ground plane.
Mesh Mesh::createPlane() {
    const glm::vec3 normal(0.0f, 1.0f, 0.0f);

    const glm::vec3 positions[] = {
        {-0.5f, 0.0f, -0.5f},
        {-0.5f, 0.0f,  0.5f},
        { 0.5f, 0.0f,  0.5f},
        { 0.5f, 0.0f, -0.5f}
    };

    const glm::vec2 uv[] = {
        {0.0f, 0.0f},
        {0.0f, 8.0f},
        {8.0f, 8.0f},
        {8.0f, 0.0f}
    };

    std::vector<Vertex> vertices(4);

    for (int i = 0; i < 4; ++i) {
        vertices[i].position = positions[i];
        vertices[i].normal = normal;
        vertices[i].texCoords = uv[i];
        vertices[i].normalTexCoords = uv[i];
        vertices[i].metallicRoughnessTexCoords = uv[i];
        vertices[i].emissiveTexCoords = uv[i];
    }

    const std::vector<unsigned int> indices = {
        0, 1, 2,
        0, 2, 3
    };

    return Mesh(vertices, indices);
}