#version 330 core

layout (location = 0) in vec3 vs_vert;
layout (location = 1) in vec3 vs_vert_normal;
layout (location = 2) in vec2 vs_vert_uv;

uniform mat4 u_model;
uniform mat4 u_view;
uniform mat4 u_proj;

out vec2 fs_uv;
out vec3 fs_normal;
out vec3 fs_local;
out vec3 fs_view;
out vec3 fs_radial;

void main() {
    vec4 world = u_model * vec4(vs_vert, 1.0);
    vec4 eye = u_view * world;
    fs_uv = vs_vert_uv;
    fs_normal = normalize(mat3(u_model) * vs_vert_normal);
    fs_local = vs_vert;
    fs_view = eye.xyz;
    fs_radial = mat3(u_view) * (world.xyz - u_model[3].xyz);
    gl_Position = u_proj * eye;
}
