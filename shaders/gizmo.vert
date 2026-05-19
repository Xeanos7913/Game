#version 450
#extension GL_ARB_separate_shader_objects : enable
#extension GL_EXT_buffer_reference : enable
#extension GL_EXT_buffer_reference_uvec2 : enable
#extension GL_EXT_scalar_block_layout : enable
#extension GL_EXT_shader_explicit_arithmetic_types_int64 : enable

// ── Outputs ────────────────────────────────────────────────────────────────
layout(location = 0) out vec4 color;

// ── Buffer reference structs ────────────────────────────────────────────────
struct PackedIndex {
    uint pos;
    uint norm;
    uint uv;
    uint pad;
};

layout(buffer_reference, std430, buffer_reference_align = 16) buffer Positions {
    vec3 positions[];
};
layout(buffer_reference, std430, buffer_reference_align = 16) buffer Normals {
    vec3 normals[];
};
layout(buffer_reference, std430, buffer_reference_align = 16) buffer UVs {
    vec2 uvs[];
};
layout(buffer_reference, scalar, buffer_reference_align = 16) buffer PackedIndexBuffer {
    PackedIndex indices[];
};

struct UniformBuf {
    Positions       posBuf;
    Normals         normalBuf;
    UVs             uvBuf;
    PackedIndexBuffer indexBuf;
    UVs dummy;
};

layout(buffer_reference, std430, scalar) buffer UniformBuffer {
    UniformBuf data;
};

// ── Push constants ──────────────────────────────────────────────────────────
layout(push_constant) uniform PushConstant {
    mat4 model; // full mvp matrix
    UniformBuffer uniforms;
    vec4 color;
    int positionOffset;
    int uvOffset;
    int normalOffset;
	int indexOffset;
} pushConstant;

void main() {
    uint idx = gl_VertexIndex;

    PackedIndex packed = pushConstant.uniforms.data.indexBuf.indices[idx + pushConstant.indexOffset];
    vec3 pos    = pushConstant.uniforms.data.posBuf.positions[packed.pos + pushConstant.positionOffset];
    
    gl_Position = pushConstant.model * vec4(pos, 1.0);
    
    color = pushConstant.color;
}