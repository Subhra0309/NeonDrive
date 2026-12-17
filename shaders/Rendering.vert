#version 410 core

#if defined(ND_SCENE_VERT)

// =====================================
// COMPONENT: scene.vert
// =====================================
#line 2

// Vertex attributes
layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aTexCoords;
layout(location = 3) in vec2 aNormalTexCoords;
layout(location = 4) in vec2 aMetallicRoughnessTexCoords;
layout(location = 5) in vec2 aEmissiveTexCoords;

// Outputs to the fragment shader
out vec3 FragPosition;
out vec3 Normal;

out vec2 TexCoords;
out vec2 NormalTexCoords;
out vec2 MetallicRoughnessTexCoords;
out vec2 EmissiveTexCoords;

// Transformation matrices
uniform mat4 uModel;
uniform mat4 uView;
uniform mat4 uProjection;

void main() {
    vec4 worldPosition = uModel * vec4(aPosition, 1.0);

    FragPosition = worldPosition.xyz;

    // Correct normal transformation for non-uniform scaling.
    mat3 normalMatrix = transpose(inverse(mat3(uModel)));

    Normal = normalMatrix * aNormal;

    TexCoords = aTexCoords;
    NormalTexCoords = aNormalTexCoords;
    MetallicRoughnessTexCoords = aMetallicRoughnessTexCoords;
    EmissiveTexCoords = aEmissiveTexCoords;

    gl_Position = uProjection * uView * worldPosition;
}

#elif defined(ND_CITY_LAMP_FIELD_VERT)

// =====================================
// COMPONENT: city_lamp_field.vert
// =====================================
#line 2

layout(location=0) in vec3 aPosition;

uniform mat4 uView;
uniform mat4 uProjection;

out vec2 worldXZ;

void main(){

    worldXZ=aPosition.xz;

    gl_Position=

        uProjection*

        uView*

        vec4(aPosition,1.0);
}

#elif defined(ND_NIGHT_GLB_VERT)

// =====================================
// COMPONENT: night_glb.vert
// =====================================
#line 2

layout(location=0) in vec3 position;
layout(location=1) in vec2 uv;
layout(location=2) in vec4 color;

uniform mat4 uVP;

out vec2 tex;
out vec4 tint;

void main(){

    vec4 p=uVP*vec4(position,1.0);

    // Render the sky at the far depth plane.

    gl_Position=p.xyww;

    tex=uv;
    tint=color;
}

#else
#error Missing or invalid NeonDrive shader variant
#endif
