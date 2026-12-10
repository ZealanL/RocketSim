#version 330 core

in vec2 fs_uv;
in vec3 fs_normal;
in vec3 fs_view;
in vec3 fs_radial;

uniform sampler2D u_texture;
uniform vec3 u_shot_color;
uniform float u_pace;
uniform bool u_capped;

out vec4 out_frag_color;

void main() {
    vec4 skin = texture(u_texture, fs_uv);
    vec3 sun = normalize(vec3(0.1, 0.2, 1.0));
    float diffuse = max(dot(sun, normalize(fs_normal)), 0.0);
    vec3 base = skin.rgb;
    if (skin.a >= 1.0) {
        base *= vec3(0.21, 0.255, 0.30) + vec3(1.0, 0.85, 0.7) * diffuse;
    }

    // Use the radial direction for the rim, not the normals of the raised panels.
    float edge = 1.0 - max(dot(normalize(fs_radial), normalize(-fs_view)), 0.0);
    float rim = smoothstep(0.04, 0.78, edge);
    float hot = smoothstep(0.27, 0.91, edge);
    vec3 hot_color = mix(u_shot_color, vec3(1.0), u_capped ? 0.95 : 0.48);
    vec3 color = mix(base, 0.54 * base + 0.41 * u_shot_color,
                     0.16 + (0.68 + 0.10 * u_pace) * rim);
    color = mix(color, hot_color, hot * (u_capped ? 0.98 : 0.88));
    out_frag_color = vec4(color, 1.0);
}
