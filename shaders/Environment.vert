#version 410 core

#if defined(ND_FULLSCREEN_VERT)

// =====================================
// COMPONENT: fullscreen.vert
// =====================================
#line 2

out vec2 UV;

void main() {
    vec2 corner = vec2(
        float((gl_VertexID << 1) & 2),
        float(gl_VertexID & 2)
    );

    UV = corner;

    gl_Position = vec4(
        corner * 2.0 - 1.0,
        1.0,
        1.0
    );
}

#else
#error Missing or invalid NeonDrive shader variant
#endif
