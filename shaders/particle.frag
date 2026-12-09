#version 460

#extension GL_EXT_nonuniform_qualifier : enable

layout(set = 0, binding = 0) uniform sampler2D textures[];

layout(location = 0) in vec2 inUV;
layout(location = 1) in vec4 inColor;
layout(location = 2) flat in uint inTextureIndex;

layout(location = 0) out vec4 outColor;

const uint SOLID_COLOR_FLAG = ~0u;

void main() {
    if (inTextureIndex == SOLID_COLOR_FLAG) {
        outColor = inColor;
    } else {
        vec4 texel = texture(
            textures[nonuniformEXT(inTextureIndex)],
            inUV
        );

        outColor = texel * inColor;
    }

    // Optional alpha cutout for sprite textures.
    if (outColor.a <= 0.001) {
        discard;
    }
}