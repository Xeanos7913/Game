#version 450
#extension GL_ARB_separate_shader_objects : enable
#extension GL_EXT_buffer_reference : enable
#extension GL_EXT_buffer_reference_uvec2 : enable
#extension GL_EXT_scalar_block_layout : enable
#extension GL_EXT_shader_explicit_arithmetic_types_int64 : enable

// ── Outputs ────────────────────────────────────────────────────────────────
layout(location = 0) out vec3 outWorldPos;    // world-space fragment position
layout(location = 1) out vec3 outWorldNormal; // world-space normal
layout(location = 2) out vec2 outUV;
layout(location = 3) out flat int mIndex;
layout(location = 4) out flat int frameIndex;
layout(location = 5) out flat int numLights;
layout(location = 6) out flat uint64_t lightsPtr;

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

struct PointLight {
    vec3 position;
    float pad0;
    vec3 color;
    float intensity;
};

layout(buffer_reference, std430, scalar) buffer LightBuffer {
    PointLight lights[];
};

struct UniformBuf {
    Positions       posBuf;
    Normals         normalBuf;
    UVs             uvBuf;
    PackedIndexBuffer indexBuf;
    LightBuffer     lightsBuf;
};

layout(buffer_reference, std430, scalar) buffer UniformBuffer {
    UniformBuf data;
};

// ── Push constants ──────────────────────────────────────────────────────────
layout(push_constant) uniform PushConstant {
    mat4 model;
    UniformBuffer uniforms;
    int frameIndex;
    int materialIndex;
    int positionOffset;
    int uvOffset;
    int normalOffset;
    int indexOffset;
    int nLights;
} pushConstant;

void main() {
    uint idx = gl_VertexIndex;

    PackedIndex packed = pushConstant.uniforms.data.indexBuf.indices[idx + pushConstant.indexOffset];
    vec3 pos    = pushConstant.uniforms.data.posBuf.positions[packed.pos + pushConstant.positionOffset];
    vec3 normal = pushConstant.uniforms.data.normalBuf.normals[packed.norm + pushConstant.normalOffset];
    vec2 uv     = pushConstant.uniforms.data.uvBuf.uvs[packed.uv + pushConstant.uvOffset];

    // World-space position — needed for light distance/direction in fragment shader
    vec4 worldPos   = pushConstant.model * vec4(pos, 1.0);

    // Normal matrix: transpose(inverse(M)) applied to the normal.
    // We extract the upper-left 3x3 of model, invert, transpose.
    // This correctly handles non-uniform scale.
    mat3 normalMatrix = transpose(inverse(mat3(pushConstant.model)));
    vec3 worldNormal  = normalize(normalMatrix * normal);

    gl_Position = worldPos;

    outWorldPos    = worldPos.xyz;
    outWorldNormal = worldNormal;
    outUV          = uv;
    mIndex         = pushConstant.materialIndex;
    frameIndex     = pushConstant.frameIndex;
    numLights      = pushConstant.nLights;
    lightsPtr      = uint64_t(pushConstant.uniforms.data.lightsBuf);
}