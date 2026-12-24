// Exposure and tone mapping of a linear radiance image (cd/m² units) to display sRGB.

struct Params {
    // x: exposure scale (1 / L_max), y: 1 / sample count, z, w: unused
    p: vec4<f32>,
};

@group(0) @binding(0) var hdr: texture_2d<f32>;
@group(0) @binding(1) var<uniform> u: Params;

struct Out {
    @builtin(position) pos: vec4<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) k: u32) -> Out {
    let uv = vec2<f32>(f32((k << 1u) & 2u), f32(k & 2u));
    var o: Out;
    o.pos = vec4<f32>(uv * 2.0 - 1.0, 0.0, 1.0);
    return o;
}

// ACES RRT + ODT fit of S. Hill (MJP BakingLab, "ACES.hlsl", 2016), sRGB primaries in and out.
fn aces(c: vec3<f32>) -> vec3<f32> {
    let a = vec3<f32>(
        dot(vec3<f32>(0.59719, 0.35458, 0.04823), c),
        dot(vec3<f32>(0.07600, 0.90834, 0.01566), c),
        dot(vec3<f32>(0.02840, 0.13383, 0.83777), c));
    let b = (a * (a + 0.0245786) - 0.000090537) / (a * (0.983729 * a + 0.4329510) + 0.238081);
    let o = vec3<f32>(
        dot(vec3<f32>(1.60475, -0.53108, -0.07367), b),
        dot(vec3<f32>(-0.10208, 1.10813, -0.00605), b),
        dot(vec3<f32>(-0.00327, -0.07276, 1.07602), b));
    return clamp(o, vec3<f32>(0.0), vec3<f32>(1.0));
}

@fragment
fn fs_main(i: Out) -> @location(0) vec4<f32> {
    let c = textureLoad(hdr, vec2<i32>(i.pos.xy), 0).rgb * u.p.y;
    let safe = select(c, vec3<f32>(0.0), c != c);
    return vec4<f32>(aces(max(safe, vec3<f32>(0.0)) * u.p.x), 1.0);
}
