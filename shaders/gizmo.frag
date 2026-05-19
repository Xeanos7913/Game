#version 450
#extension GL_ARB_separate_shader_objects : enable
#extension GL_KHR_vulkan_glsl : enable
#extension GL_EXT_nonuniform_qualifier : enable
#extension GL_EXT_buffer_reference : enable
#extension GL_EXT_buffer_reference_uvec2 : enable
#extension GL_EXT_scalar_block_layout : enable
#extension GL_EXT_shader_explicit_arithmetic_types_int64 : enable

// ── Inputs (must match vertex shader output locations) ──────────────────────
layout(location = 0) in vec4 color;

// ── Output ──────────────────────────────────────────────────────────────────
layout(location = 0) out vec4 outColor;

void main() {

    outColor = color;
}