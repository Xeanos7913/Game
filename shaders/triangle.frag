#version 450
#extension GL_ARB_separate_shader_objects : enable
#extension GL_KHR_vulkan_glsl : enable
#extension GL_EXT_nonuniform_qualifier : enable
#extension GL_EXT_buffer_reference : enable
#extension GL_EXT_buffer_reference_uvec2 : enable
#extension GL_EXT_scalar_block_layout : enable
#extension GL_EXT_shader_explicit_arithmetic_types_int64 : enable

// ── Inputs (must match vertex shader output locations) ──────────────────────
layout(location = 0) in vec3 fragWorldPos;
layout(location = 1) in vec3 fragWorldNormal;
layout(location = 2) in vec2 fragTexCoord;
layout(location = 3) in flat int fragTexIndex;
layout(location = 4) in flat int frameIndex;
layout(location = 5) in flat int numLights;
layout(location = 6) in flat uint64_t lightsPtr;

// ── Output ──────────────────────────────────────────────────────────────────
layout(location = 0) out vec4 outColor;

// ── Descriptors ─────────────────────────────────────────────────────────────
layout(set = 0, binding = 0) uniform sampler2D depthTex1;
layout(set = 0, binding = 1) uniform sampler2D depthTex2;
layout(set = 0, binding = 2) uniform sampler2D depthTex3;
layout(set = 1, binding = 0) uniform sampler2D textures[];

// ── Buffer reference ─────────────────────────────────────────────────────────
struct PointLight {
    vec3 position;
    float pad0;
    vec3 color;
    float intensity;
};

layout(buffer_reference, std430, scalar) buffer LightBuffer {
    PointLight lights[];
};

void main() {
    // ── Depth pre-pass rejection ────────────────────────────────────────────
    vec2 screenUV = gl_FragCoord.xy / vec2(1920.0, 1080.0); // TODO: push as uniform

    float sceneDepth;
    if      (frameIndex == 0) sceneDepth = texture(depthTex1, screenUV).r;
    else if (frameIndex == 1) sceneDepth = texture(depthTex2, screenUV).r;
    else if (frameIndex == 2) sceneDepth = texture(depthTex3, screenUV).r;
    else discard;

    // Reverse-Z: closer fragments have a HIGHER depth value.
    // Discard if this fragment is behind (further than) what was recorded.
    if (gl_FragCoord.z < sceneDepth) discard;

    // ── Surface data ────────────────────────────────────────────────────────
    vec3 albedo = texture(textures[fragTexIndex], fragTexCoord).rgb;

    // Re-normalize after rasterizer interpolation (interpolated normals
    // lose unit length unless renormalized per fragment)
    vec3 N = normalize(fragWorldNormal);

    // ── Lighting accumulation ────────────────────────────────────────────────
    //LightBuffer lightsBuf = LightBuffer(lightsPtr);
    //vec3 finalColor = vec3(0.0);
//
    //for (int i = 0; i < numLights; i++) {
    //    PointLight light = lightsBuf.lights[i];
//
    //    // All math in world space now — apples to apples
    //    vec3  toLight    = light.position - fragWorldPos;
    //    float dist   = length(toLight);
    //    vec3  L          = toLight / dist;            // normalize by reusing length
//
    //    // Inverse-square falloff: physically correct for point lights
    //    float attenuation = light.intensity / (dist * dist);
//
    //    // Lambertian diffuse: cosine of angle between normal and light direction
    //    float lambert = max(dot(N, L), 0.0);
//
    //    finalColor += albedo * light.color * lambert * attenuation;
    //}

    outColor = vec4(albedo, 1.0);
}