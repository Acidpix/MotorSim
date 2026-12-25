// Backdrop seen behind the engine in place of the environment that lights it: a colour or a gradient,
// another environment, or a picture fixed to the screen. Texels are exposed values (1 = display
// white before tone mapping), whatever the lights.

@group(0) @binding(13) var backdrop_tex: texture_2d<f32>;
@group(0) @binding(14) var backdrop_samp: sampler;

const BACKDROP_TAPS: u32 = 32u;

// k-th point of a golden-angle spiral over the unit disc.
fn spiral(k: u32) -> vec2<f32> {
    let a = 2.39996323 * f32(k);
    return sqrt((f32(k) + 0.5) / f32(BACKDROP_TAPS)) * vec2<f32>(cos(a), sin(a));
}

// `b0`: bottom colour, mode (1 gradient, 2 environment, 3 picture); `b1`: top colour, blur;
// `b2`: rotation (environment) or half span of the screen in the picture (x, y), gain, mip level.
fn backdrop(d: vec3<f32>, ndc: vec2<f32>, b0: vec4<f32>, b1: vec4<f32>, b2: vec4<f32>) -> vec3<f32> {
    if (b0.w < 1.5) {
        return mix(b0.rgb, b1.rgb, 0.5 * (ndc.y + 1.0));
    }
    let size = vec2<f32>(textureDimensions(backdrop_tex));
    let taps = select(1u, BACKDROP_TAPS, b1.w > 0.0);
    var sum = vec3<f32>(0.0);
    if (b0.w < 2.5) {
        // Directions spread over a cap of up to 35°, as for the blurred environment.
        let r = 0.61 * b1.w;
        let lod = max(b2.w, log2(max(0.3 * r * size.x / 6.2831853, 1.0)));
        let u = normalize(cross(d, select(vec3<f32>(0.0, 0.0, 1.0), vec3<f32>(1.0, 0.0, 0.0), abs(d.z) > 0.9)));
        let v = cross(d, u);
        for (var k = 0u; k < taps; k += 1u) {
            let o = spiral(k) * r * f32(taps > 1u);
            let q = normalize(d + u * o.x + v * o.y);
            let uv = vec2<f32>(fract((atan2(q.y, q.x) - b2.x) / 6.2831853), acos(clamp(q.z, -1.0, 1.0)) / 3.14159265);
            sum += textureSampleLevel(backdrop_tex, backdrop_samp, uv, lod).rgb;
        }
    } else {
        let uv = 0.5 + vec2<f32>(ndc.x, -ndc.y) * b2.xy;
        if (any(uv < vec2<f32>(0.0)) || any(uv > vec2<f32>(1.0))) {
            return vec3<f32>(0.0);
        }
        // Radius over the height of the screen.
        let r = 0.12 * b1.w;
        let lod = max(b2.w, log2(max(0.6 * r * b2.y * size.y, 1.0)));
        let margin = 0.5 * exp2(lod) / size;
        for (var k = 0u; k < taps; k += 1u) {
            let o = spiral(k) * r * b2.y * f32(taps > 1u);
            sum += textureSampleLevel(backdrop_tex, backdrop_samp, clamp(uv + o * vec2<f32>(size.y / size.x, 1.0), min(margin, vec2<f32>(0.5)), max(1.0 - margin, vec2<f32>(0.5))), lod).rgb;
        }
    }
    return sum / f32(taps) * b2.z;
}
