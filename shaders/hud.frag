#version 460
#extension GL_ARB_separate_shader_objects : enable
#extension GL_EXT_nonuniform_qualifier : enable  
#extension GL_EXT_buffer_reference : enable
#extension GL_EXT_buffer_reference_uvec2 : enable
#extension GL_EXT_scalar_block_layout : enable

layout(set = 0, binding = 0) uniform sampler2D textures[]; // Bindless array

layout(location = 0) in  vec2 inUV;
layout(location = 1) in  vec4 inColor;
layout(location = 2) flat in uint inTextureIndex;

layout(location = 0) out vec4 outColor;

const uint SOLID_COLOR_FLAG = 0;

void main() {
    if (inTextureIndex == SOLID_COLOR_FLAG) {
        // Solid color quad — just output the tint color directly
        outColor = inColor;
    } else {
        // Textured quad — sample bindless texture and modulate by tint color
        vec4 texSample = texture(textures[inTextureIndex], inUV);
        outColor = texSample * inColor;
    }
}