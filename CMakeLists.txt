cmake_minimum_required(VERSION 3.16)

project(NeonDrive VERSION 1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(glfw3 3.3 REQUIRED)
find_package(glm CONFIG REQUIRED)

# OpenGL loader
add_library(glad STATIC
    external/glad/src/gl.c
)

target_include_directories(glad PUBLIC
    external/glad/include
)

# Shared rendering engine
set(NEONDRIVE_ENGINE_SOURCES
    src/Shader.cpp
    src/Mesh.cpp
    src/Texture.cpp
    src/Model.cpp
    src/Camera.cpp
    src/Environment.cpp
)

function(configure_neondrive_target target)
    target_include_directories(${target} PRIVATE
        include
    )

    target_include_directories(${target} SYSTEM PRIVATE
        external/stb
        external/tinygltf
    )

    target_link_libraries(${target} PRIVATE
        glad
        glfw
        glm::glm
        ${CMAKE_DL_LIBS}
    )

    target_compile_definitions(${target} PRIVATE
        GLFW_INCLUDE_NONE
        NEONDRIVE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}"
    )

    target_compile_options(${target} PRIVATE
        -Wall
        -Wextra
    )
endfunction()

# Main simulator
add_executable(NeonDrive
    src/main.cpp
    ${NEONDRIVE_ENGINE_SOURCES}
)

configure_neondrive_target(NeonDrive)

if(APPLE)

    find_library(
        NEONDRIVE_AUDIOTOOLBOX AudioToolbox
    )

    if(NOT NEONDRIVE_AUDIOTOOLBOX)

        message(
            FATAL_ERROR
            "AudioToolbox framework not found"
        )

    endif()

    target_link_libraries(
        NeonDrive PRIVATE
        ${NEONDRIVE_AUDIOTOOLBOX}
    )

endif()
