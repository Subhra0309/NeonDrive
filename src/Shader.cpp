#include "Rendering.hpp"

#include <glm/gtc/type_ptr.hpp>

#include <fstream>
#include <sstream>
#include <stdexcept>
#include <vector>
#include <algorithm>


std::string Shader::readFile(
    const std::string& filePath
) {

    const auto separator = filePath.rfind('#');

    const std::string diskPath =
        filePath.substr(0, separator);

    std::ifstream file(diskPath);

    if (!file.is_open()) {

        throw std::runtime_error(
            "Failed to open shader: " + filePath
        );
    }

    std::stringstream buffer;
    buffer << file.rdbuf();

    std::string source = buffer.str();

    if (separator != std::string::npos) {

        const std::string variant =
            filePath.substr(separator + 1);

        if (
            variant.rfind("ND_", 0) != 0 ||

            variant.find_first_not_of(
                "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_"
            ) != std::string::npos
        ) {

            throw std::runtime_error(
                "Invalid shader variant: " + filePath
            );
        }

        const auto line = source.find('\n');

        if (
            line == std::string::npos ||

            source.compare(0, 8, "#version") != 0
        ) {

            throw std::runtime_error(
                "Missing shader version: " + diskPath
            );
        }

        source.insert(
            line + 1,
            "#define " + variant + " 1\n"
        );
    }

    return source;
}


GLuint Shader::compileShader(
    GLenum type,
    const std::string& source
) {

    GLuint shader = glCreateShader(type);

    const char* shaderSource = source.c_str();

    glShaderSource(
        shader,
        1,
        &shaderSource,
        nullptr
    );

    glCompileShader(shader);

    GLint success = GL_FALSE;

    glGetShaderiv(
        shader,
        GL_COMPILE_STATUS,
        &success
    );

    if (!success) {

        GLint logLength = 0;

        glGetShaderiv(
            shader,
            GL_INFO_LOG_LENGTH,
            &logLength
        );

        std::vector<char> log(
            std::max(1, logLength),
            '\0'
        );

        glGetShaderInfoLog(
            shader,
            static_cast<GLsizei>(log.size()),
            nullptr,
            log.data()
        );

        glDeleteShader(shader);

        throw std::runtime_error(
            std::string("Shader compilation failed:\n") +
            log.data()
        );
    }

    return shader;
}


Shader::Shader(
    const std::string& vertexPath,
    const std::string& fragmentPath
) {

    const std::string vertexSource =
        readFile(vertexPath);

    const std::string fragmentSource =
        readFile(fragmentPath);

    GLuint vertexShader = compileShader(
        GL_VERTEX_SHADER,
        vertexSource
    );

    GLuint fragmentShader = 0;

    try {

        fragmentShader = compileShader(
            GL_FRAGMENT_SHADER,
            fragmentSource
        );

    }
    catch (...) {

        glDeleteShader(vertexShader);
        throw;
    }

    programID = glCreateProgram();

    glAttachShader(programID, vertexShader);
    glAttachShader(programID, fragmentShader);

    glLinkProgram(programID);

    glDeleteShader(vertexShader);
    glDeleteShader(fragmentShader);

    GLint success = GL_FALSE;

    glGetProgramiv(
        programID,
        GL_LINK_STATUS,
        &success
    );

    if (!success) {

        GLint logLength = 0;

        glGetProgramiv(
            programID,
            GL_INFO_LOG_LENGTH,
            &logLength
        );

        std::vector<char> log(
            std::max(1, logLength),
            '\0'
        );

        glGetProgramInfoLog(
            programID,
            static_cast<GLsizei>(log.size()),
            nullptr,
            log.data()
        );

        glDeleteProgram(programID);
        programID = 0;

        throw std::runtime_error(
            std::string("Shader linking failed:\n") +
            log.data()
        );
    }
}


Shader::~Shader() {

    if (programID != 0) {
        glDeleteProgram(programID);
    }
}


void Shader::use() const {

    glUseProgram(programID);
}


GLuint Shader::getID() const {

    return programID;
}


GLint Shader::queryUniformLocation(
    const std::string& name
) const {

    return glGetUniformLocation(
        programID,
        name.c_str()
    );
}


void Shader::setBool(
    const std::string& name,
    bool value
) const {

    glUniform1i(
        uniformLocation(name),
        static_cast<int>(value)
    );
}


void Shader::setInt(
    const std::string& name,
    int value
) const {

    glUniform1i(
        uniformLocation(name),
        value
    );
}


void Shader::setFloat(
    const std::string& name,
    float value
) const {

    glUniform1f(
        uniformLocation(name),
        value
    );
}


void Shader::setVec3(
    const std::string& name,
    const glm::vec3& value
) const {

    glUniform3fv(
        uniformLocation(name),
        1,
        glm::value_ptr(value)
    );
}


void Shader::setMat4(
    const std::string& name,
    const glm::mat4& value
) const {

    glUniformMatrix4fv(
        uniformLocation(name),
        1,
        GL_FALSE,
        glm::value_ptr(value)
    );
}