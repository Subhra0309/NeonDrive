#include "VehicleModel.hpp"
#include "VehicleEffects.hpp"

#define TINYGLTF_IMPLEMENTATION
#define TINYGLTF_NO_STB_IMAGE_WRITE

#include <tiny_gltf.h>
#include <stb_image.h>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <iostream>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

namespace {

template<typename T>
T readValue(const unsigned char* data) {
    T value{};
    std::memcpy(&value, data, sizeof(T));
    return value;
}

// ==================================================
// GLTF ACCESSOR READER
// ==================================================

class AccessorReader {
public:
    const tinygltf::Accessor& accessor;

    AccessorReader(
        const tinygltf::Model& model,
        int accessorIndex,
        int expectedType
    ) : accessor(model.accessors.at(accessorIndex)) {
        if (accessor.sparse.isSparse)
            throw std::runtime_error("Sparse accessors unsupported");

        if (accessor.type != expectedType ||
            accessor.bufferView < 0 || accessor.count == 0)
            throw std::runtime_error("Invalid accessor");

        const auto& view = model.bufferViews.at(accessor.bufferView);
        const auto& buffer = model.buffers.at(view.buffer);

        int byteStride = accessor.ByteStride(view);
        int componentSize =
            tinygltf::GetComponentSizeInBytes(accessor.componentType);
        int componentCount =
            tinygltf::GetNumComponentsInType(accessor.type);

        if (byteStride <= 0 || componentSize <= 0 || componentCount <= 0)
            throw std::runtime_error("Invalid accessor layout");

        stride = static_cast<std::size_t>(byteStride);
        componentBytes = static_cast<std::size_t>(componentSize);

        std::size_t elementSize = componentBytes * componentCount;

        if (view.byteOffset > buffer.data.size() ||
            view.byteLength > buffer.data.size() - view.byteOffset ||
            accessor.byteOffset > view.byteLength ||
            stride < elementSize)
            throw std::runtime_error("Invalid buffer boundaries");

        std::size_t available = view.byteLength - accessor.byteOffset;

        if (available < elementSize ||
            accessor.count - 1 > (available - elementSize) / stride)
            throw std::runtime_error("Accessor exceeds buffer size");

        data = buffer.data.data() + view.byteOffset + accessor.byteOffset;
    }

    float component(std::size_t index, int channel) const {
        const unsigned char* ptr =
            data + index * stride + channel * componentBytes;

        switch (accessor.componentType) {
            case TINYGLTF_COMPONENT_TYPE_FLOAT:
                return readValue<float>(ptr);

            case TINYGLTF_COMPONENT_TYPE_BYTE: {
                auto v = readValue<std::int8_t>(ptr);
                return accessor.normalized
                    ? std::max(v / 127.0f, -1.0f)
                    : static_cast<float>(v);
            }

            case TINYGLTF_COMPONENT_TYPE_UNSIGNED_BYTE: {
                auto v = readValue<std::uint8_t>(ptr);
                return accessor.normalized
                    ? v / 255.0f : static_cast<float>(v);
            }

            case TINYGLTF_COMPONENT_TYPE_SHORT: {
                auto v = readValue<std::int16_t>(ptr);
                return accessor.normalized
                    ? std::max(v / 32767.0f, -1.0f)
                    : static_cast<float>(v);
            }

            case TINYGLTF_COMPONENT_TYPE_UNSIGNED_SHORT: {
                auto v = readValue<std::uint16_t>(ptr);
                return accessor.normalized
                    ? v / 65535.0f : static_cast<float>(v);
            }

            default:
                throw std::runtime_error("Unsupported vertex component");
        }
    }

    glm::vec3 vec3(std::size_t i) const {
        return {component(i, 0), component(i, 1), component(i, 2)};
    }

    glm::vec2 vec2(std::size_t i) const {
        return {component(i, 0), component(i, 1)};
    }

    unsigned int index(std::size_t i) const {
        const unsigned char* ptr = data + i * stride;

        switch (accessor.componentType) {
            case TINYGLTF_COMPONENT_TYPE_UNSIGNED_BYTE:
                return readValue<std::uint8_t>(ptr);

            case TINYGLTF_COMPONENT_TYPE_UNSIGNED_SHORT:
                return readValue<std::uint16_t>(ptr);

            case TINYGLTF_COMPONENT_TYPE_UNSIGNED_INT:
                return readValue<std::uint32_t>(ptr);

            default:
                throw std::runtime_error("Unsupported index component");
        }
    }

private:
    const unsigned char* data = nullptr;
    std::size_t stride = 0;
    std::size_t componentBytes = 0;
};

// ==================================================
// GEOMETRY HELPERS
// ==================================================

glm::mat4 getNodeMatrix(const tinygltf::Node& node) {
    if (node.matrix.size() == 16) {
        glm::mat4 matrix(1.0f);

        for (int c = 0; c < 4; ++c)
            for (int r = 0; r < 4; ++r)
                matrix[c][r] = static_cast<float>(node.matrix[c * 4 + r]);

        return matrix;
    }

    glm::vec3 translation(0.0f);
    glm::vec3 scale(1.0f);
    glm::quat rotation(1.0f, 0.0f, 0.0f, 0.0f);

    if (node.translation.size() == 3)
        translation = glm::vec3(
            node.translation[0], node.translation[1], node.translation[2]
        );

    if (node.scale.size() == 3)
        scale = glm::vec3(node.scale[0], node.scale[1], node.scale[2]);

    if (node.rotation.size() == 4)
        rotation = glm::quat(
            node.rotation[3], node.rotation[0],
            node.rotation[1], node.rotation[2]
        );

    return glm::translate(glm::mat4(1.0f), translation) *
           glm::mat4_cast(glm::normalize(rotation)) *
           glm::scale(glm::mat4(1.0f), scale);
}

void generateNormals(
    std::vector<Vertex>& vertices,
    const std::vector<unsigned int>& indices
) {
    for (auto& v : vertices)
        v.normal = glm::vec3(0.0f);

    for (std::size_t i = 0; i + 2 < indices.size(); i += 3) {
        Vertex& a = vertices[indices[i]];
        Vertex& b = vertices[indices[i + 1]];
        Vertex& c = vertices[indices[i + 2]];

        glm::vec3 normal = glm::cross(
            b.position - a.position, c.position - a.position
        );

        a.normal += normal;
        b.normal += normal;
        c.normal += normal;
    }

    for (auto& v : vertices) {
        float length = glm::length(v.normal);

        v.normal = length > 0.000001f
            ? v.normal / length : glm::vec3(0.0f, 1.0f, 0.0f);
    }
}

glm::mat4 rotateAroundPivot(
    const glm::vec3& pivot,
    const glm::vec3& axis,
    float angle
) {
    return glm::translate(glm::mat4(1.0f), pivot) *
           glm::rotate(glm::mat4(1.0f), glm::radians(angle), axis) *
           glm::translate(glm::mat4(1.0f), -pivot);
}

// ==================================================
// MATERIAL LIGHTING METADATA
// ==================================================

glm::vec3 readLightingVisibility(const tinygltf::Material& material) {
    const auto& extras = material.extras;

    if (!extras.IsObject() ||
        !extras.Has("neondriveLightingVisibility"))
        return glm::vec3(1.0f);

    const auto& value = extras.Get("neondriveLightingVisibility");

    if (!value.IsArray() || value.ArrayLen() != 3)
        throw std::runtime_error(
            "Invalid lighting visibility: " + material.name
        );

    glm::vec3 result(1.0f);

    for (int i = 0; i < 3; ++i) {
        if (!value.Get(i).IsNumber())
            throw std::runtime_error("Non-numeric lighting visibility");

        double factor = value.Get(i).GetNumberAsDouble();

        if (!std::isfinite(factor) || factor < 0.0 || factor > 1.0)
            throw std::runtime_error("Lighting visibility outside [0, 1]");

        result[i] = static_cast<float>(factor);
    }

    return result;
}

// ==================================================
// GLTF EMISSIVE MATERIAL HELPERS
// ==================================================

glm::vec3 readEmissiveFactor(const tinygltf::Material& material) {
    const auto& values = material.emissiveFactor;

    if (values.empty())
        return glm::vec3(0.0f);

    if (values.size() != 3)
        throw std::runtime_error(
            "Invalid emissive factor: " + material.name
        );

    glm::vec3 result(0.0f);

    for (int i = 0; i < 3; ++i) {
        double value = values[i];

        if (!std::isfinite(value) || value < 0.0 || value > 1.0)
            throw std::runtime_error(
                "Emissive factor outside [0, 1]: " + material.name
            );

        result[i] = static_cast<float>(value);
    }

    return result;
}

float readEmissiveStrength(const tinygltf::Material& material) {
    auto it = material.extensions.find("KHR_materials_emissive_strength");

    if (it == material.extensions.end())
        return 1.0f;

    const auto& extension = it->second;

    if (!extension.IsObject())
        throw std::runtime_error(
            "Invalid emissive strength extension: " + material.name
        );

    if (!extension.Has("emissiveStrength"))
        return 1.0f;

    const auto& value = extension.Get("emissiveStrength");

    if (!value.IsNumber())
        throw std::runtime_error(
            "Non-numeric emissive strength: " + material.name
        );

    double strength = value.GetNumberAsDouble();

    // Practical safety limit for the current float-based tone mapper.
    if (!std::isfinite(strength) || strength < 0.0 || strength > 1000000.0)
        throw std::runtime_error(
            "Unsupported emissive strength: " + material.name
        );

    return static_cast<float>(strength);
}

} // namespace

// ==================================================
// VEHICLE NODE IDENTIFICATION
// ==================================================

Model::WheelGroup Model::identifyWheelGroup(const std::string& name) {
    if (name == "3DWheel Front L") return WheelGroup::FrontLeft;
    if (name == "3DWheel Front R") return WheelGroup::FrontRight;
    if (name == "3DWheel Rear L") return WheelGroup::RearLeft;
    if (name == "3DWheel Rear R") return WheelGroup::RearRight;

    return WheelGroup::None;
}

Model::WheelGroup Model::identifyCaliperGroup(const std::string& name) {
    if (name == "Calliper Front L_02") return WheelGroup::FrontLeft;
    if (name == "Calliper Front R_03") return WheelGroup::FrontRight;
    if (name == "Calliper Rear L_04") return WheelGroup::RearLeft;
    if (name == "Calliper Rear R_05") return WheelGroup::RearRight;

    return WheelGroup::None;
}

bool Model::identifyCockpitSteering(const std::string& name) {
    return name == "ND_SteeringWheel" ||
           name.rfind("ND_SteeringWheel_", 0) == 0 ||
           name.rfind("ND_SteeringWheel.", 0) == 0;
}

// ==================================================
// GLB MODEL LOADER
// ==================================================

Model::Model(const std::string& filePath) {
    std::cout << "\nLoading GLB: " << filePath << '\n';

    tinygltf::TinyGLTF loader;
    tinygltf::Model gltf;
    std::string error, warning;

    stbi_set_flip_vertically_on_load(false);

    bool loaded = loader.LoadBinaryFromFile(
        &gltf, &error, &warning, filePath
    );

    if (!warning.empty())
        std::cerr << "GLB warning: " << warning << '\n';

    if (!loaded)
        throw std::runtime_error("GLB loading failed: " + error);

    for (const auto& extension : gltf.extensionsRequired) {
        if (extension != "KHR_materials_unlit" &&
            extension != "KHR_materials_emissive_strength")
            throw std::runtime_error(
                "Unsupported required extension: " + extension
            );
    }

    for (const auto& extension : gltf.extensionsUsed) {
        if (extension == "KHR_materials_specular")
            std::cout << "Using specular material factors.\n";
        else if (extension == "KHR_materials_emissive_strength")
            std::cout << "Using emissive strength extension.\n";
        else if (extension != "KHR_materials_unlit")
            std::cout << "Extension deferred: " << extension << '\n';
    }

    // Valid fallback textures for every active sampler.
    const unsigned char white[] = {255, 255, 255, 255};
    const unsigned char neutralNormal[] = {128, 128, 255, 255};

    auto whiteTexture = std::make_shared<Texture>(1, 1, white, true);

    fallbackMetallicRoughness =
        std::make_shared<Texture>(1, 1, white, false);

    fallbackNormal =
        std::make_shared<Texture>(1, 1, neutralNormal, false);

    // White represents a neutral emission texture.
    // Non-emissive materials use a zero emissive factor.
    fallbackEmissive = whiteTexture;

    const auto soot = VehicleFX::charTexture();

    burntTexture_ = std::make_shared<Texture>(
        VehicleFX::charSize,
        VehicleFX::charSize,
        soot.data(),
        true
    );

    std::array<std::vector<std::shared_ptr<Texture>>, 2> textureCache;

    for (auto& cache : textureCache)
        cache.resize(gltf.textures.size());

    std::size_t loadedColorTextures = 0;
    std::size_t loadedDataTextures = 0;

    auto loadTexture = [&](int index, bool srgb) -> std::shared_ptr<Texture> {
        if (index < 0)
            return nullptr;

        auto& cached = textureCache[srgb ? 1 : 0].at(index);

        if (cached)
            return cached;

        const auto& source = gltf.textures.at(index);
        const auto& image = gltf.images.at(source.source);

        if (image.width <= 0 || image.height <= 0 ||
            image.component != 4 || image.bits != 8 ||
            image.image.size() !=
                static_cast<std::size_t>(image.width) * image.height * 4)
            throw std::runtime_error("Unsupported embedded image format");

        cached = std::make_shared<Texture>(
            image.width, image.height, image.image.data(), srgb
        );

        cached->bind(0);

        if (source.sampler >= 0) {
            const auto& sampler = gltf.samplers.at(source.sampler);

            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, sampler.wrapS);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, sampler.wrapT);

            if (sampler.minFilter >= 0)
                glTexParameteri(
                    GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, sampler.minFilter
                );

            if (sampler.magFilter >= 0)
                glTexParameteri(
                    GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, sampler.magFilter
                );
        }

        glBindTexture(GL_TEXTURE_2D, 0);

        if (srgb) ++loadedColorTextures;
        else ++loadedDataTextures;

        return cached;
    };

    boundsMin = glm::vec3(std::numeric_limits<float>::max());
    boundsMax = glm::vec3(std::numeric_limits<float>::lowest());

    std::size_t totalVertices = 0;
    std::size_t totalTriangles = 0;
    std::size_t normalMappedParts = 0;
    std::size_t metallicRoughnessParts = 0;
    std::size_t occludedParts = 0;

    // Emissive-material statistics.
    std::size_t emissiveParts = 0;
    std::size_t emissiveMappedParts = 0;

    std::set<int> emissiveMaterials;
    std::set<int> emissiveTextures;
    std::set<int> occludedMaterials;

    std::vector<bool> visiting(gltf.nodes.size(), false);

    // Recursive scene traversal.
    std::function<void(int, const glm::mat4&, WheelGroup, bool, bool)>
        processNode;

    processNode = [&](
        int nodeIndex,
        const glm::mat4& parentTransform,
        WheelGroup inheritedWheel,
        bool inheritedCaliper,
        bool inheritedCockpit
    ) {
        const auto& node = gltf.nodes.at(nodeIndex);

        if (visiting.at(nodeIndex))
            throw std::runtime_error("Cyclic node hierarchy");

        visiting.at(nodeIndex) = true;

        if (node.skin >= 0)
            throw std::runtime_error("Skeletal animation not supported yet");

        glm::mat4 worldTransform =
            parentTransform * getNodeMatrix(node);

        glm::vec3 nodeOrigin = glm::vec3(
            worldTransform * glm::vec4(0.0f, 0.0f, 0.0f, 1.0f)
        );

        // Cockpit steering reference markers.
        if (node.name == "ND_SteeringPivot") {
            if (cockpit.pivotFound)
                throw std::runtime_error("Duplicate cockpit pivot");

            cockpit.pivotFound = true;
            cockpit.pivot = nodeOrigin;
        }

        if (node.name == "ND_SteeringAxis") {
            if (cockpit.axisFound)
                throw std::runtime_error("Duplicate cockpit axis");

            cockpit.axisFound = true;
            cockpit.axisPoint = nodeOrigin;
        }

        bool isCockpit =
            inheritedCockpit || identifyCockpitSteering(node.name);

        WheelGroup activeWheel = inheritedWheel;
        bool isCaliper = inheritedCaliper;

        WheelGroup detectedWheel = identifyWheelGroup(node.name);
        WheelGroup detectedCaliper = identifyCaliperGroup(node.name);

        if (detectedWheel != WheelGroup::None) {
            activeWheel = detectedWheel;
            isCaliper = false;

            auto& wheel = wheels.at(
                static_cast<std::size_t>(detectedWheel)
            );

            if (wheel.found)
                throw std::runtime_error(
                    "Duplicate wheel assembly: " + node.name
                );

            wheel.found = true;
            wheel.pivot = nodeOrigin;

        } else if (detectedCaliper != WheelGroup::None) {
            activeWheel = detectedCaliper;
            isCaliper = true;
        }

        if (node.mesh >= 0) {
            const auto& sourceMesh = gltf.meshes.at(node.mesh);

            for (const auto& primitive : sourceMesh.primitives) {
                if (primitive.mode != -1 &&
                    primitive.mode != TINYGLTF_MODE_TRIANGLES)
                    throw std::runtime_error("Only triangle meshes supported");

                if (!primitive.targets.empty())
                    throw std::runtime_error("Morph targets unsupported");

                ModelPart part;
                part.name = node.name + "/" + sourceMesh.name;
                part.nodeTransform = worldTransform;
                part.wheelGroup = activeWheel;
                part.cockpitSteering = isCockpit;
                part.rollingWheel = !isCockpit && !isCaliper &&
                    activeWheel != WheelGroup::None;

                auto& mat = part.material;
                mat.baseColorTexture = whiteTexture;

                if (isCockpit) {
                    ++cockpit.meshCount;
                    part.wheelGroup = WheelGroup::None;

                } else if (activeWheel != WheelGroup::None) {
                    auto& wheel = wheels.at(
                        static_cast<std::size_t>(activeWheel)
                    );

                    if (isCaliper) ++wheel.caliperMeshCount;
                    else ++wheel.meshCount;
                }

                int baseUV = 0;
                int normalUV = 0;
                int metallicUV = 0;
                int emissiveUV = 0;

                bool hasBaseTexture = false;

                // ======================================
                // MATERIAL LOADING
                // ======================================

                if (primitive.material >= 0) {
                    const auto& material =
                        gltf.materials.at(primitive.material);

                    const auto& pbr = material.pbrMetallicRoughness;

                    mat.name = material.name;

                    if (pbr.baseColorFactor.size() == 4) {
                        const auto& color = pbr.baseColorFactor;

                        mat.baseColor = glm::vec4(
                            color[0], color[1], color[2], color[3]
                        );
                    }

                    mat.metallic = std::clamp(
                        static_cast<float>(pbr.metallicFactor), 0.0f, 1.0f
                    );

                    mat.roughness = std::clamp(
                        static_cast<float>(pbr.roughnessFactor), 0.0f, 1.0f
                    );

                    mat.normalScale =
                        static_cast<float>(material.normalTexture.scale);

                    mat.doubleSided = material.doubleSided;
                    mat.alphaCutoff = static_cast<float>(material.alphaCutoff);

                    mat.unlit =
                        material.extensions.count("KHR_materials_unlit") > 0;

                    if (material.alphaMode == "MASK") mat.alphaMode = 1;
                    else if (material.alphaMode == "BLEND") mat.alphaMode = 2;

                    mat.lightingVisibility = readLightingVisibility(material);

                    if (glm::any(glm::lessThan(
                            mat.lightingVisibility, glm::vec3(1.0f)))) {
                        ++occludedParts;
                        occludedMaterials.insert(primitive.material);
                    }

                    if (pbr.baseColorTexture.index >= 0) {
                        hasBaseTexture = true;
                        baseUV = pbr.baseColorTexture.texCoord;

                        mat.baseColorTexture =
                            loadTexture(pbr.baseColorTexture.index, true);
                    }

                    if (pbr.metallicRoughnessTexture.index >= 0) {
                        metallicUV = pbr.metallicRoughnessTexture.texCoord;

                        mat.metallicRoughnessTexture = loadTexture(
                            pbr.metallicRoughnessTexture.index, false
                        );

                        ++metallicRoughnessParts;
                    }

                    if (material.normalTexture.index >= 0) {
                        normalUV = material.normalTexture.texCoord;

                        mat.normalTexture =
                            loadTexture(material.normalTexture.index, false);

                        ++normalMappedParts;
                    }

                    // ==================================
                    // PHASE 6.5.2.2: EMISSIVE MATERIAL
                    // ==================================

                    // KHR_materials_unlit keeps its existing base-color
                    // rendering behavior.
                    if (!mat.unlit) {
                        mat.emissiveFactor = readEmissiveFactor(material);

                        mat.emissiveStrength =
                            readEmissiveStrength(material);

                        if (material.emissiveTexture.index >= 0) {
                            const auto& info = material.emissiveTexture;

                            if (info.extensions.count("KHR_texture_transform"))
                                throw std::runtime_error(
                                    "Emissive texture transform unsupported: "
                                    + mat.name
                                );

                            if (info.texCoord < 0)
                                throw std::runtime_error(
                                    "Invalid emissive UV set: " + mat.name
                                );

                            emissiveUV = info.texCoord;

                            // Emissive color textures are stored as sRGB.
                            mat.emissiveTexture =
                                loadTexture(info.index, true);

                            ++emissiveMappedParts;
                            emissiveTextures.insert(info.index);
                        }

                        bool emits =
                            mat.emissiveStrength > 0.0f &&
                            glm::any(glm::greaterThan(
                                mat.emissiveFactor, glm::vec3(0.0f)
                            ));

                        if (emits) {
                            ++emissiveParts;

                            bool firstOccurrence =
                                emissiveMaterials.insert(
                                    primitive.material
                                ).second;

                            if (firstOccurrence) {
                                std::cout
                                    << "Emissive material: " << mat.name
                                    << " | factor: "
                                    << mat.emissiveFactor.x << ", "
                                    << mat.emissiveFactor.y << ", "
                                    << mat.emissiveFactor.z
                                    << " | strength: "
                                    << mat.emissiveStrength
                                    << " | texture: "
                                    << (mat.emissiveTexture ? "YES" : "NO")
                                    << '\n';
                            }
                        }
                    }

                    // Existing specular material factors.
                    auto specular = material.extensions.find(
                        "KHR_materials_specular"
                    );

                    if (specular != material.extensions.end()) {
                        const auto& extension = specular->second;

                        if (extension.Has("specularFactor") &&
                            extension.Get("specularFactor").IsNumber()) {
                            mat.specularFactor = std::clamp(
                                static_cast<float>(
                                    extension.Get("specularFactor")
                                             .GetNumberAsDouble()
                                ), 0.0f, 1.0f
                            );
                        }

                        if (extension.Has("specularColorFactor")) {
                            const auto& value =
                                extension.Get("specularColorFactor");

                            if (value.IsArray() && value.ArrayLen() == 3) {
                                for (int i = 0; i < 3; ++i) {
                                    if (value.Get(i).IsNumber()) {
                                        mat.specularColor[i] = std::clamp(
                                            static_cast<float>(
                                                value.Get(i).GetNumberAsDouble()
                                            ), 0.0f, 1.0f
                                        );
                                    }
                                }
                            }
                        }
                    }
                }

                // ======================================
                // VERTEX POSITIONS AND BOUNDS
                // ======================================

                auto positionAttribute = primitive.attributes.find("POSITION");

                if (positionAttribute == primitive.attributes.end())
                    throw std::runtime_error("Missing POSITION attribute");

                AccessorReader positions(
                    gltf, positionAttribute->second, TINYGLTF_TYPE_VEC3
                );

                if (positions.accessor.count >
                    std::numeric_limits<unsigned int>::max())
                    throw std::runtime_error("Too many vertices");

                std::vector<Vertex> vertices(positions.accessor.count);

                glm::vec3 localMin(std::numeric_limits<float>::max());
                glm::vec3 localMax(std::numeric_limits<float>::lowest());

                for (std::size_t i = 0; i < vertices.size(); ++i) {
                    vertices[i].position = positions.vec3(i);

                    localMin = glm::min(localMin, vertices[i].position);
                    localMax = glm::max(localMax, vertices[i].position);

                    glm::vec3 worldPosition = glm::vec3(
                        worldTransform * glm::vec4(vertices[i].position, 1.0f)
                    );

                    if (part.rollingWheel) {
                        auto& wheel = wheels.at(
                            static_cast<std::size_t>(activeWheel)
                        );
                        wheel.rawRadius = std::max(
                            wheel.rawRadius,
                            std::abs(worldPosition.y - wheel.pivot.y)
                        );
                    }
                    boundsMin = glm::min(boundsMin, worldPosition);
                    boundsMax = glm::max(boundsMax, worldPosition);
                }

                part.localCenter = (localMin + localMax) * 0.5f;

                // Surface normals.
                auto normalAttribute = primitive.attributes.find("NORMAL");

                bool hasNormals =
                    normalAttribute != primitive.attributes.end();

                if (hasNormals) {
                    AccessorReader normals(
                        gltf, normalAttribute->second, TINYGLTF_TYPE_VEC3
                    );

                    if (normals.accessor.count != vertices.size())
                        throw std::runtime_error("Normal count mismatch");

                    for (std::size_t i = 0; i < vertices.size(); ++i)
                        vertices[i].normal = normals.vec3(i);
                }

                // Independent UV coordinates for all material maps.
                auto loadUV = [&](
                    int uvSet,
                    glm::vec2 Vertex::* destination,
                    bool required
                ) {
                    std::string name = "TEXCOORD_" + std::to_string(uvSet);
                    auto attribute = primitive.attributes.find(name);

                    if (attribute == primitive.attributes.end()) {
                        if (required)
                            throw std::runtime_error(
                                "Missing required UV: " + name + " in " + part.name
                            );

                        return;
                    }

                    AccessorReader uv(
                        gltf, attribute->second, TINYGLTF_TYPE_VEC2
                    );

                    if (uv.accessor.count != vertices.size())
                        throw std::runtime_error("UV count mismatch");

                    for (std::size_t i = 0; i < vertices.size(); ++i)
                        vertices[i].*destination = uv.vec2(i);
                };

                loadUV(baseUV, &Vertex::texCoords, hasBaseTexture);

                if (mat.normalTexture)
                    loadUV(normalUV, &Vertex::normalTexCoords, true);

                if (mat.metallicRoughnessTexture)
                    loadUV(
                        metallicUV, &Vertex::metallicRoughnessTexCoords, true
                    );

                if (mat.emissiveTexture)
                    loadUV(
                        emissiveUV, &Vertex::emissiveTexCoords, true
                    );

                // Triangle indices.
                std::vector<unsigned int> indices;

                if (primitive.indices >= 0) {
                    AccessorReader reader(
                        gltf, primitive.indices, TINYGLTF_TYPE_SCALAR
                    );

                    indices.reserve(reader.accessor.count);

                    for (std::size_t i = 0; i < reader.accessor.count; ++i) {
                        unsigned int index = reader.index(i);

                        if (index >= vertices.size())
                            throw std::runtime_error("Index out of bounds");

                        indices.push_back(index);
                    }

                } else {
                    for (std::size_t i = 0; i < vertices.size(); ++i)
                        indices.push_back(static_cast<unsigned int>(i));
                }

                if (indices.empty() || indices.size() % 3 != 0)
                    throw std::runtime_error("Invalid triangle count");

                if (!hasNormals)
                    generateNormals(vertices, indices);

                part.mesh = std::make_unique<Mesh>(vertices, indices);

                totalVertices += vertices.size();
                totalTriangles += indices.size() / 3;

                parts.push_back(std::move(part));
            }
        }

        for (int child : node.children)
            processNode(
                child, worldTransform, activeWheel, isCaliper, isCockpit
            );

        visiting.at(nodeIndex) = false;
    };

    // Load the default scene.
    if (gltf.scenes.empty())
        throw std::runtime_error("GLB contains no scene");

    int sceneIndex = gltf.defaultScene >= 0 ? gltf.defaultScene : 0;

    for (int root : gltf.scenes.at(sceneIndex).nodes)
        processNode(
            root, glm::mat4(1.0f), WheelGroup::None, false, false
        );

    if (parts.empty())
        throw std::runtime_error("No renderable meshes found");

    if (cockpit.pivotFound && cockpit.axisFound) {
        glm::vec3 direction = cockpit.pivot - cockpit.axisPoint;
        float length = glm::length(direction);

        if (std::isfinite(length) && length > 0.00000001f)
            cockpit.rotationAxis = direction / length;
        else
            cockpit.axisFound = false;
    }

    glm::vec3 dimensions = getOriginalDimensions();

    std::cout
        << "\nGLB loaded successfully.\n"
        << "Scene nodes: " << gltf.nodes.size() << '\n'
        << "Renderable mesh parts: " << parts.size() << '\n'
        << "Vertices: " << totalVertices << '\n'
        << "Triangles: " << totalTriangles << '\n'
        << "Dimensions: " << dimensions.x << " x "
        << dimensions.y << " x " << dimensions.z << '\n'
        << "\n========== PBR MATERIAL REPORT ==========\n"
        << "Source materials: " << gltf.materials.size() << '\n'
        << "sRGB color textures: " << loadedColorTextures << '\n'
        << "Linear data textures: " << loadedDataTextures << '\n'
        << "Normal-mapped mesh parts: " << normalMappedParts << '\n'
        << "Metallic-roughness mapped parts: "
        << metallicRoughnessParts << '\n'
        << "Neutral fallback textures: ENABLED\n"
        << "Lighting visibility materials: "
        << occludedMaterials.size() << '\n'
        << "Lighting visibility mesh parts: " << occludedParts << '\n'
        << "PBR materials initialized successfully.\n"
        << "=========================================\n"
        << "\n========== EMISSIVE MATERIAL REPORT ==========\n"
        << "Emissive materials: " << emissiveMaterials.size() << '\n'
        << "Emissive mesh parts: " << emissiveParts << '\n'
        << "Emissive-mapped mesh parts: " << emissiveMappedParts << '\n'
        << "Unique emissive textures: " << emissiveTextures.size() << '\n'
        << "Emissive texture color space: sRGB\n"
        << "Independent emissive UV coordinates: ENABLED\n"
        << "Emissive strength support: ENABLED\n"
        << "Emissive material loading completed.\n"
        << "==============================================\n"
        << "Front-wheel steering: "
        << (hasSteerableWheels() ? "ENABLED" : "DISABLED") << '\n'
        << "Cockpit steering: "
        << (hasCockpitSteering() ? "ENABLED" : "DISABLED") << '\n'
        << "Cockpit steering mesh parts: " << cockpit.meshCount << '\n';
}

// ==================================================
// STEERING SYSTEM
// ==================================================

// PHASE 7 WHEEL ROLLING
void Model::configureWheelRolling(float scale) {
    for (auto& wheel : wheels) {

        wheel.radius = double(wheel.rawRadius) * scale;
        wheel.roll = 0;

        if (!wheel.found || wheel.meshCount == 0 ||
            !std::isfinite(wheel.radius) ||
            wheel.radius < 0.20 || wheel.radius > 0.50)
            throw std::runtime_error(
                "Invalid rolling wheel geometry"
            );

        std::cout << "Wheel rolling radius: "
                  << wheel.radius << " m" << std::endl;
    }
}

void Model::advanceWheelRoll(double distance) {

    if (!std::isfinite(distance))
        return;

    for (auto& wheel : wheels) {
        if (wheel.radius > 0)
            wheel.roll = std::remainder(
                wheel.roll +
                distance / wheel.radius * 57.29577951308232,
                360.0
            );
    }
}

void Model::setSteeringAngle(float angleDegrees) {
    if (!std::isfinite(angleDegrees))
        angleDegrees = 0.0f;

    steeringAngle = std::clamp(
        angleDegrees, -maxFrontSteering, maxFrontSteering
    );

    // Keep existing preview and diagnostic callers synchronized.
    cockpitSteeringInputAngle = steeringAngle;
}

void Model::setCockpitSteeringInput(float angleDegrees) {
    if (!std::isfinite(angleDegrees))
        angleDegrees = 0.0f;

    cockpitSteeringInputAngle = std::clamp(
        angleDegrees, -maxFrontSteering, maxFrontSteering
    );
}

float Model::getSteeringAngle() const {
    return steeringAngle;
}

bool Model::hasSteerableWheels() const {
    return wheels[0].found && wheels[1].found &&
           wheels[0].meshCount > 0 && wheels[1].meshCount > 0;
}

bool Model::hasCockpitSteering() const {
    return cockpit.pivotFound && cockpit.axisFound &&
           cockpit.meshCount > 0;
}

float Model::getCockpitSteeringAngle() const {
    return cockpitSteeringInputAngle / maxFrontSteering * maxCockpitSteering;
}

glm::mat4 Model::getPartTransform(const ModelPart& part) const {
    if (part.cockpitSteering) {
        if (!hasCockpitSteering())
            return part.nodeTransform;

        return rotateAroundPivot(
            cockpit.pivot, cockpit.rotationAxis, getCockpitSteeringAngle()
        ) * part.nodeTransform;
    }

    if (part.wheelGroup == WheelGroup::None)
        return part.nodeTransform;

    const auto& wheel = wheels.at(
        static_cast<std::size_t>(part.wheelGroup)
    );

    if (!wheel.found)
        return part.nodeTransform;

    glm::mat4 transform(1.0f);

    if ((part.wheelGroup == WheelGroup::FrontLeft ||
         part.wheelGroup == WheelGroup::FrontRight) &&
        hasSteerableWheels()) {

        transform = rotateAroundPivot(
            wheel.pivot,
            glm::vec3(0, 1, 0),
            steeringAngle
        );
    }

    if (part.rollingWheel && wheel.roll != 0.0) {

        transform = transform * rotateAroundPivot(
            wheel.pivot,
            glm::vec3(1, 0, 0),
            static_cast<float>(wheel.roll)
        );
    }

    return transform * part.nodeTransform;
}

// ==================================================
// MODEL RENDERING
// ==================================================

void Model::draw(
    const Shader& shader,
    const glm::mat4& rootTransform,
    const glm::vec3& cameraPosition
) const {
    shader.use();
    shader.setVec3("uCameraPosition", cameraPosition);

    // Unit 6 is independent of the material, IBL and shadow samplers.
    shader.setInt("uEmissiveMap", emissiveTextureUnit);

    // PHASE 6.6 INTERIOR LIGHTING

    const GLint interiorLoc = glGetUniformLocation(
        shader.getID(), "uInteriorReceiver"
    );

    bool interiorReceiver = false;

    if (interiorLoc >= 0)
        glUniform1i(interiorLoc, 0);

    auto drawPart = [&](const ModelPart& part) {
        const auto& mat = part.material;

        if (interiorLoc >= 0) {

            const bool receiver = VehicleInteriorLighting::receiver(
                mat.name, part.cockpitSteering,
                mat.unlit, mat.alphaMode
            );

            if (receiver != interiorReceiver) {

                glUniform1i(interiorLoc, receiver ? 1 : 0);

                interiorReceiver = receiver;
            }
        }

        glm::mat4 matrix = rootTransform * getPartTransform(part);

        glFrontFace(
            glm::determinant(glm::mat3(matrix)) < 0.0f ? GL_CW : GL_CCW
        );

        if (mat.doubleSided) glDisable(GL_CULL_FACE);
        else glEnable(GL_CULL_FACE);

        shader.setMat4("uModel", matrix);
        shader.setVec3("uTint", glm::vec3(mat.baseColor));

        shader.setFloat("uAlpha", mat.baseColor.a);
        shader.setFloat("uMetallic", mat.metallic);
        shader.setFloat("uRoughness", mat.roughness);
        shader.setFloat("uNormalScale", mat.normalScale);
        shader.setFloat("uSpecularFactor", mat.specularFactor);

        shader.setVec3("uSpecularColor", mat.specularColor);

        // Existing local lighting visibility.
        shader.setVec3("uLightingVisibility", mat.lightingVisibility);

        shader.setInt("uAlphaMode", mat.alphaMode);
        shader.setFloat("uAlphaCutoff", mat.alphaCutoff);
        shader.setBool("uUnlit", mat.unlit);

        shader.setBool(
            "uHasNormalMap", static_cast<bool>(mat.normalTexture)
        );

        shader.setBool(
            "uHasMetallicRoughnessMap",
            static_cast<bool>(mat.metallicRoughnessTexture)
        );

        // Phase 6.5.2.2: linear emission multiplier.
        glm::vec3 emission = mat.unlit
            ? glm::vec3(0.0f)
            : mat.emissiveFactor * mat.emissiveStrength;

        shader.setVec3("uEmissiveRadiance", emission);

        mat.baseColorTexture->bind(0);

        if (mat.metallicRoughnessTexture)
            mat.metallicRoughnessTexture->bind(1);
        else
            fallbackMetallicRoughness->bind(1);

        if (mat.normalTexture)
            mat.normalTexture->bind(2);
        else
            fallbackNormal->bind(2);

        // Valid texture for both mapped and factor-only emission.
        if (mat.emissiveTexture)
            mat.emissiveTexture->bind(emissiveTextureUnit);
        else
            fallbackEmissive->bind(emissiveTextureUnit);

        if (burnt_) {

            burntTexture_->bind(0);

            shader.setVec3(
                "uTint", glm::vec3(1.0f)
            );

            shader.setFloat("uAlpha", 1.0f);

            shader.setInt("uAlphaMode", 0);

            shader.setFloat("uMetallic", 0.08f);

            shader.setFloat("uRoughness", 0.96f);

            shader.setFloat("uSpecularFactor", 0.28f);

            shader.setVec3(
                "uSpecularColor", glm::vec3(1.0f)
            );

            shader.setFloat("uNormalScale", 0.65f);

            shader.setBool(
                "uHasMetallicRoughnessMap", false
            );

            fallbackMetallicRoughness->bind(1);

            shader.setBool("uUnlit", false);

            shader.setVec3(
                "uEmissiveRadiance", glm::vec3(0.0f)
            );
        }

        part.mesh->draw();
    };

    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);

    std::vector<const ModelPart*> transparent;

    for (const auto& part : parts) {
        if (!burnt_ && part.material.alphaMode == 2)
            transparent.push_back(&part);
        else
            drawPart(part);
    }

    auto distanceSquared = [&](const ModelPart* part) {
        glm::vec3 center = glm::vec3(
            rootTransform * getPartTransform(*part) *
            glm::vec4(part->localCenter, 1.0f)
        );

        glm::vec3 delta = center - cameraPosition;
        return glm::dot(delta, delta);
    };

    std::sort(
        transparent.begin(), transparent.end(),
        [&](const ModelPart* a, const ModelPart* b) {
            return distanceSquared(a) > distanceSquared(b);
        }
    );

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);

    for (const auto* part : transparent)
        drawPart(*part);

    if (interiorLoc >= 0)
        glUniform1i(interiorLoc, 0);

    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glEnable(GL_CULL_FACE);
    glFrontFace(GL_CCW);

    // Prevent material-state leakage into the ground or other objects.
    shader.setVec3("uLightingVisibility", glm::vec3(1.0f));
    shader.setVec3("uEmissiveRadiance", glm::vec3(0.0f));

    // Use the valid base-color sampler for subsequent non-emissive
    // ground draws. The zero radiance multiplier disables emission.
    shader.setInt("uEmissiveMap", 0);

    glActiveTexture(GL_TEXTURE0);
}

// ==================================================
// MODEL NORMALIZATION
// ==================================================

glm::mat4 Model::getNormalizationMatrix(float targetLength) const {
    glm::vec3 dimensions = getOriginalDimensions();
    float horizontalSize = std::max(dimensions.x, dimensions.z);

    if (horizontalSize <= 0.000001f || targetLength <= 0.0f)
        return glm::mat4(1.0f);

    float scale = targetLength / horizontalSize;

    glm::vec3 center(
        (boundsMin.x + boundsMax.x) * 0.5f,
        boundsMin.y,
        (boundsMin.z + boundsMax.z) * 0.5f
    );

    return glm::scale(glm::mat4(1.0f), glm::vec3(scale)) *
           glm::translate(glm::mat4(1.0f), -center);
}

glm::vec3 Model::getOriginalDimensions() const {
    return boundsMax - boundsMin;
}

std::size_t Model::getMeshCount() const {
    return parts.size();
}
#include "GLBNightSky.inc"
