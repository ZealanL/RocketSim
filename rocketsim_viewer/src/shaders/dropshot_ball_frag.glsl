#version 330 core

in vec2 fs_uv;
in vec3 fs_normal;
in vec3 fs_local;
in vec3 fs_view;
in vec3 fs_radial;

uniform sampler2D u_texture;
uniform vec3 u_team;
uniform int u_charge;
uniform float u_time;

out vec4 out_frag_color;

// Use the same twelve panel directions for the solid panels and the bright seams.
float panel_gap(vec3 p, out vec3 normal) {
    const float g = 1.61803399;
    const vec3 axes[6] = vec3[6](vec3(0, 1, g), vec3(0, -1, g),
                                vec3(1, g, 0), vec3(-1, g, 0),
                                vec3(g, 0, 1), vec3(g, 0, -1));
    vec3 surface = normalize(p + 0.017 * sin(p.yzx * 18.0 + sin(p.zxy * 10.0)));
    float best = -1.0;
    float second = -1.0;
    normal = p;
    for (int i = 0; i < 6; ++i) {
        vec3 axis = normalize(axes[i]);
        float d = dot(axis, surface);
        if (abs(d) > best) {
            second = best;
            best = abs(d);
            normal = sign(d) * axis;
        } else {
            second = max(second, abs(d));
        }
    }
    return best - second;
}

vec3 solid_shell(vec3 white_hot, vec3 light_dir) {
    vec3 tex = texture(u_texture, fs_uv).rgb;
    float value = dot(tex, vec3(0.299, 0.587, 0.114));
    float light = 0.48 + 0.52 * max(dot(normalize(fs_normal), light_dir), 0.0);
    vec3 metal = mix(u_team * (0.34 + 0.80 * value), white_hot, 0.31 * value);
    return metal * light + u_team * 0.12;
}

vec3 fractured_shell(vec3 p, vec3 panel_normal, float gap, float facing, vec3 white_hot) {
    float plate = smoothstep(0.040, 0.068, gap);
    float bevel = 1.0 - smoothstep(0.065, 0.128, gap);
    float diffuse = max(dot(normalize(p + 0.56 * panel_normal), normalize(vec3(-0.58, -0.29, 1.0))), 0.0);
    vec3 metal = mix(vec3(0.035, 0.042, 0.053), u_team, 0.15 + 0.22 * diffuse);
    metal = metal * (0.50 + diffuse * 0.50) + u_team * (0.30 * bevel + 0.13 * pow(1.0 - facing, 2.0));
    float flow = 0.5 + 0.5 * sin(10.0 * p.z - 12.0 * p.x + 2.6 * sin(7.0 * p.y) + 4.0 * u_time);
    vec3 exposed = mix(u_team, white_hot, 0.19 + 0.39 * flow + 0.10 * facing);
    return mix(exposed, metal, plate);
}

vec4 energy_shell(vec3 p, float gap, float facing, vec3 white_hot) {
    float rim = exp(-facing * facing * 12.0);
    float core = pow(facing, 5.5);
    float cloud = 0.5 + 0.5 * sin(p.x * 9.0 + p.z * 5.0 + sin(p.y * 6.0));
    vec3 color = mix(u_team * 0.77, white_hot, clamp(core + 0.57 * rim + cloud * 0.10, 0.0, 1.0));
    float alpha = 0.27 + 0.69 * rim + 0.68 * core;
    float edge = 1.0 - smoothstep(0.007, 0.022 + 0.35 * fwidth(gap), gap);
    float glow = 1.0 - smoothstep(0.008, 0.067, gap);
    float pulse = 0.65 + 0.35 * sin(p.x * 8.0 + p.y * 7.0 - p.z * 5.0 + 3.0 * u_time);
    float lines = (0.53 * edge + 0.13 * glow) * (0.75 + 0.25 * pulse);
    return vec4(mix(color, white_hot, lines), clamp(alpha + lines * 0.56, 0.0, 1.0));
}

void main() {
    vec3 white_hot = mix(u_team, vec3(1.0), 0.83);
    if (u_charge == 1) {
        out_frag_color = vec4(solid_shell(white_hot, normalize(vec3(0.1, 0.2, 1.0))), 1.0);
        return;
    }

    vec3 p = normalize(fs_local);
    vec3 panel_normal;
    float gap = panel_gap(p, panel_normal);
    float facing = clamp(dot(normalize(fs_radial), normalize(-fs_view)), 0.0, 1.0);
    if (u_charge == 2) {
        out_frag_color = vec4(fractured_shell(p, panel_normal, gap, facing, white_hot), 1.0);
    } else {
        out_frag_color = energy_shell(p, gap, facing, white_hot);
    }
}
