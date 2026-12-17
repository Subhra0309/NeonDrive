#include "Environment.hpp"

#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>

#include <iostream>
#include <stdexcept>
#include <memory>

Texture::Texture(
    const std::string& filePath,
    bool srgb
) {
    int channels = 0;

    stbi_set_flip_vertically_on_load(true);

    unsigned char* pixels = stbi_load(
        filePath.c_str(),
        &width,
        &height,
        &channels,
        STBI_rgb_alpha
    );

    stbi_set_flip_vertically_on_load(false);

    if (!pixels) {
        const char* reason = stbi_failure_reason();

        throw std::runtime_error(
            "Failed to load texture: " + filePath +
            " | " + (reason ? reason : "Unknown error")
        );
    }

    std::unique_ptr<
        unsigned char,
        decltype(&stbi_image_free)
    > image(pixels, stbi_image_free);

    upload(image.get(), srgb);

    std::cout
        << "Texture loaded: " << filePath
        << " (" << width << " x " << height << ")"
        << (srgb ? " [sRGB]" : " [Linear]")
        << '\n';
}

Texture::Texture(
    int imageWidth,
    int imageHeight,
    const unsigned char* pixels,
    bool srgb
) : width(imageWidth), height(imageHeight) {

    if (width <= 0 || height <= 0 || !pixels) {
        throw std::runtime_error(
            "Invalid embedded texture"
        );
    }

    upload(pixels, srgb);
}

void Texture::upload(
    const unsigned char* pixels,
    bool srgb
) {
    glGenTextures(1, &textureID);
    glBindTexture(GL_TEXTURE_2D, textureID);

    glTexParameteri(
        GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT
    );

    glTexParameteri(
        GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT
    );

    glTexParameteri(
        GL_TEXTURE_2D,
        GL_TEXTURE_MIN_FILTER,
        GL_LINEAR_MIPMAP_LINEAR
    );

    glTexParameteri(
        GL_TEXTURE_2D,
        GL_TEXTURE_MAG_FILTER,
        GL_LINEAR
    );

    GLint internalFormat =
        srgb ? GL_SRGB8_ALPHA8 : GL_RGBA8;

    glTexImage2D(
        GL_TEXTURE_2D,
        0,
        internalFormat,
        width,
        height,
        0,
        GL_RGBA,
        GL_UNSIGNED_BYTE,
        pixels
    );

    glGenerateMipmap(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, 0);
}

Texture::~Texture() {
    glDeleteTextures(1, &textureID);
}

void Texture::bind(unsigned int slot) const {
    glActiveTexture(GL_TEXTURE0 + slot);
    glBindTexture(GL_TEXTURE_2D, textureID);
}

GLuint Texture::getID() const {
    return textureID;
}

int Texture::getWidth() const {
    return width;
}

int Texture::getHeight() const {
    return height;
}