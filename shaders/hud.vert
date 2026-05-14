#version 460
#extension GL_EXT_buffer_reference : require
#extension GL_EXT_buffer_reference2 : require

// Per-quad data stored in a GPU buffer
struct HUDQuad {
    vec4  rect;         // x, y, width, height in NDC (-1..1)
    vec4  uvRect;       // u0, v0, u1, v1 (ignored for solid color quads)
    vec4  color;        // RGBA tint / solid color
    uint  textureIndex; // Index into bindless array; ~0u = solid color
    uint  _pad0;
    uint  _pad1;
    uint  _pad2;
};

layout(buffer_reference, std430, buffer_reference_align = 16) readonly buffer HUDQuadBuffer {
    HUDQuad quads[];
};

layout(push_constant) uniform PushConstants {
    HUDQuadBuffer quadBuffer;
} pc;

layout(location = 0) out vec2 outUV;
layout(location = 1) out vec4 outColor;
layout(location = 2) flat out uint outTextureIndex;

// Emit a fullscreen quad per instance using gl_VertexIndex (0..5, two triangles)
void main() {
    // Two triangles from 6 vertices, no VBO needed
    const vec2 corners[4] = vec2[](
        vec2(0.0, 0.0),
        vec2(1.0, 0.0),
        vec2(0.0, 1.0),
        vec2(1.0, 1.0)
    );
    const int indices[6] = int[](0, 1, 2, 2, 1, 3);

    HUDQuad quad   = pc.quadBuffer.quads[gl_InstanceIndex];
    vec2    corner = corners[indices[gl_VertexIndex]];

    // Expand rect from (x, y, w, h) to NDC position
    vec2 pos = quad.rect.xy + corner * quad.rect.zw;
    gl_Position = vec4(pos, 0.0, 1.0);

    // Interpolate UVs across the quad
    outUV           = vec2(mix(quad.uvRect.x, quad.uvRect.z, corner.x),
                           mix(quad.uvRect.y, quad.uvRect.w, corner.y));
    outColor        = quad.color;
    outTextureIndex = quad.textureIndex;
}