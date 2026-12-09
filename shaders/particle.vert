#version 460

#extension GL_EXT_buffer_reference  : require
#extension GL_EXT_buffer_reference2 : require

struct ParticleSystem {
    vec4  particle;      // xyz = center, w = size
    vec4  uvs;           // u0, v0, u1, v1
    vec4  color;
    uint  textureIndex;
    float speed;
    vec3  direction;
    float damping;
};

layout(buffer_reference, std430, buffer_reference_align = 16)
readonly buffer ParticleSystemBuffer {
    ParticleSystem systems[];
};

layout(push_constant) uniform PushConstants {
    ParticleSystemBuffer systemsBuffer;
    mat4 viewProj;
    mat4 invView;
    float dt;
} pc;

layout(location = 0) out vec2 outUV;
layout(location = 1) out vec4 outColor;
layout(location = 2) flat out uint outTextureIndex;

void main() {
    ParticleSystem particle = pc.systemsBuffer.systems[gl_InstanceIndex];

    vec3 center = particle.particle.xyz;
    float size  = particle.particle.w;

    float halfSize = size * 0.5;

    const vec2 corners[4] = vec2[](
        vec2(-1.0, -1.0),
        vec2( 1.0, -1.0),
        vec2(-1.0,  1.0),
        vec2( 1.0,  1.0)
    );

    vec2 corner = corners[gl_VertexIndex];

    vec3 cameraRight = pc.invView[0].xyz;
    vec3 cameraUp    = pc.invView[1].xyz;
    
    vec3 worldPos =
        center +
        cameraRight * corner.x * halfSize +
        cameraUp    * corner.y * halfSize;

    gl_Position = pc.viewProj * vec4(worldPos, 1.0);

    vec2 uvMin = particle.uvs.xy;
    vec2 uvMax = particle.uvs.zw;

    outUV = mix(uvMin, uvMax, corner * 0.5 + 0.5);

    outColor = particle.color;
    outTextureIndex = particle.textureIndex;
}