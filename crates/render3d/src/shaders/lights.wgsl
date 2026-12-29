// Area lights (`lights.rs`): one-sided faces, rectangular or elliptical, fading towards their edge.
// They light and show in reflections; they hide nothing behind them.

struct AreaLight {
    // centre, 1 when round
    centre: vec4<f32>,
    // right, half width; up, half height; way it shines, 1 when the camera sees it
    right: vec4<f32>,
    up: vec4<f32>,
    fwd: vec4<f32>,
    // radiance of the middle of the face, softness
    radiance: vec4<f32>,
};

const MAX_LIGHTS: u32 = 16u;

// Share of the full radiance at `q`, in half sizes from the centre.
fn light_profile(q: vec2<f32>, round: bool, soft: f32) -> f32 {
    var e = 1.0 - abs(q);
    if (round) {
        e = vec2<f32>(1.0 - length(q));
    }
    if (min(e.x, e.y) <= 0.0) {
        return 0.0;
    }
    if (soft <= 0.0) {
        return 1.0;
    }
    let t = smoothstep(vec2<f32>(0.0), vec2<f32>(soft), e);
    return select(t.x * t.y, t.x, round);
}

// Radiance of the face met by a ray and the distance to it (negative: missed).
fn light_hit(L: AreaLight, ro: vec3<f32>, rd: vec3<f32>) -> vec4<f32> {
    let dn = dot(rd, L.fwd.xyz);
    let t = dot(L.centre.xyz - ro, L.fwd.xyz) / min(dn, -1e-9);
    if (dn >= 0.0 || t <= 0.0) {
        return vec4<f32>(0.0, 0.0, 0.0, -1.0);
    }
    let p = ro + rd * t - L.centre.xyz;
    let k = light_profile(vec2<f32>(dot(p, L.right.xyz) / L.right.w, dot(p, L.up.xyz) / L.up.w), L.centre.w > 0.5, L.radiance.w);
    return vec4<f32>(L.radiance.rgb * k, select(-1.0, t, k > 0.0));
}

fn light_area(L: AreaLight) -> f32 {
    return L.right.w * L.up.w * select(4.0, 3.14159265, L.centre.w > 0.5);
}
