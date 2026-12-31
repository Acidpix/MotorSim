// Surface finishes: grain, machining marks, honing scratches, computed from the place on the part
// (no image, no texture coordinates), shared by the raster view and the path tracer. The sizes are
// those of the real finishes where a screen can show them; marks finer than that (honing, turning)
// are drawn coarser. Everything here is for the eye only **[S]**: nothing feeds the simulation.
//
// `q`: place in the part's frame, m. Each layer fades away once it is smaller than a pixel.

struct Detail {
    // factor on the albedo or F0
    tint: vec3<f32>,
    // added to the perceptual roughness
    rough: f32,
    // slope of the relief, in the part's frame
    grad: vec3<f32>,
};

fn hash3(p: vec3<i32>) -> f32 {
    var h = bitcast<u32>(p.x) * 0x8da6b343u ^ bitcast<u32>(p.y) * 0xd8163841u ^ bitcast<u32>(p.z) * 0xcb1ab31fu;
    h = (h ^ (h >> 16u)) * 0x7feb352du;
    h = (h ^ (h >> 15u)) * 0x846ca68bu;
    return f32(h >> 8u) * (1.0 / 8388608.0) - 1.0;
}

// Value noise in -1..1 (w) and its gradient (xyz), per cell of size 1.
fn noise(x: vec3<f32>) -> vec4<f32> {
    let i = vec3<i32>(floor(x));
    let f = fract(x);
    let u = f * f * (3.0 - 2.0 * f);
    let du = 6.0 * f * (1.0 - f);
    let a = hash3(i);
    let b = hash3(i + vec3<i32>(1, 0, 0));
    let c = hash3(i + vec3<i32>(0, 1, 0));
    let d = hash3(i + vec3<i32>(1, 1, 0));
    let e = hash3(i + vec3<i32>(0, 0, 1));
    let g = hash3(i + vec3<i32>(1, 0, 1));
    let h = hash3(i + vec3<i32>(0, 1, 1));
    let k = hash3(i + vec3<i32>(1, 1, 1));
    let k1 = b - a;
    let k2 = c - a;
    let k3 = e - a;
    let k4 = a - b - c + d;
    let k5 = a - c - e + h;
    let k6 = a - b - e + g;
    let k7 = -a + b + c - d + e - g - h + k;
    let v = a + k1 * u.x + k2 * u.y + k3 * u.z + k4 * u.x * u.y + k5 * u.y * u.z + k6 * u.z * u.x + k7 * u.x * u.y * u.z;
    let grad = du * vec3<f32>(
        k1 + k4 * u.y + k6 * u.z + k7 * u.y * u.z,
        k2 + k5 * u.z + k4 * u.x + k7 * u.z * u.x,
        k3 + k6 * u.x + k5 * u.y + k7 * u.x * u.y);
    return vec4<f32>(grad, v);
}

// Share of a detail of size `size` left in a pixel of size `px`.
fn seen(size: f32, px: f32) -> f32 {
    return 1.0 - smoothstep(0.25, 0.9, px / size);
}

// Noise of cells of `size`, faded with the distance.
fn grain(q: vec3<f32>, size: f32, px: f32) -> vec4<f32> {
    let s = seen(size, px);
    if (s <= 0.0) {
        return vec4<f32>(0.0);
    }
    return s * noise(q / size + vec3<f32>(17.3, 5.1, 9.7));
}

// One family of honing scratches, winding around the bore (axis z); `way`: ±1.
fn hone(q: vec3<f32>, pitch: f32, way: f32, px: f32, d: ptr<function, Detail>) {
    // 40° between the two families (usual crosshatch: 40 to 60°).
    let ca = 0.940;
    let sa = 0.342;
    let s = seen(pitch, px);
    let rad = length(q.xy);
    if (s <= 0.0 || rad < 1e-4) {
        return;
    }
    // A whole number of scratches around, so that they meet where the angle wraps.
    let n = max(round(TAU * rad * sa / pitch), 1.0);
    let phase = atan2(q.y, q.x) / TAU * n + way * q.z * ca / pitch;
    let cell = floor(phase);
    let line = i32(cell - n * floor(cell / n));
    let depth = max(hash3(vec3<i32>(line, i32(way * 3.0), i32(n))), 0.0);
    // Broken along their length.
    let along = 0.5 + 0.5 * noise(vec3<f32>(q.z / (3.0 * pitch), f32(line) * 7.31, way)).w;
    let x = (fract(phase) - 0.5) / 0.22;
    let g = max(1.0 - x * x, 0.0) * depth * along * s;
    (*d).tint *= 1.0 - 0.10 * g;
    (*d).rough += 0.10 * g;
    let dphase = vec3<f32>(-q.y * n / (TAU * rad * rad), q.x * n / (TAU * rad * rad), way * ca / pitch);
    if (abs(x) < 1.0) {
        (*d).grad += normalize(dphase) * (0.16 * x * depth * along * s);
    }
}

// How much finer than the sizes written below everything is drawn.
const FINE: f32 = 2.5;

// Strokes along the circles about `c`, uneven in depth and broken along their length: slope in xy, tone in w.
fn strokes(q: vec2<f32>, c: vec2<f32>, px: f32, own: f32) -> vec4<f32> {
    let r = length(q - c);
    let out = (q - c) / r;
    let along = atan2(out.x, out.y) * r;
    var tone = 0.0;
    var slope = 0.0;
    var pitch = 0.00017;
    var part = 1.0;
    for (var i = 0; i < 3; i += 1) {
        let s = part * seen(pitch, px);
        if (s > 0.0) {
            let a = noise(vec3<f32>(along / (0.004 + 16.0 * pitch), r / pitch, 3.7 * f32(i) + own));
            tone += s * a.w;
            slope += s * a.y;
        }
        pitch *= 2.1;
        part *= 0.72;
    }
    return vec4<f32>(out * slope, 0.0, tone);
}

// Cut face of a metal part of normal `n` at `p` (world): the marks of a large disc, hardly curved, dressed by hand
// afterwards: uneven from place to place, with a few stray scratches. The slope is in the world frame.
fn cut_detail(p: vec3<f32>, n: vec3<f32>, px: f32, k: f32) -> Detail {
    let e = normalize(cross(n, select(vec3<f32>(0.0, 0.0, 1.0), vec3<f32>(1.0, 0.0, 0.0), abs(n.z) > 0.9)));
    let f = cross(n, e);
    let q = vec2<f32>(dot(p, e), dot(p, f));
    let a = strokes(q, vec2<f32>(-0.38, 0.62), px, 0.0);
    let b = strokes(q, vec2<f32>(0.62, 0.48), px, 19.0);
    // Where the disc bit, and where the hand went over it the other way.
    let wa = noise(vec3<f32>(q / vec2<f32>(0.016, 0.011), 5.0)).w;
    let wb = noise(vec3<f32>(q / vec2<f32>(0.013, 0.017), 15.0)).w;
    let first = 0.85 + 0.45 * wa;
    let second = 0.30 + 0.45 * wb;
    let tone = first * a.w + second * b.w;
    let slope = first * a.xy + second * b.xy;
    let stray = smoothstep(0.62, 0.9, noise(vec3<f32>((0.8 * q.x + 0.6 * q.y) / 0.014, (0.8 * q.y - 0.6 * q.x) / 0.00035, 61.0)).w) * seen(0.0004, px);
    let pore = grain(p, 0.0007, px).w;
    let wave = noise(vec3<f32>(q / vec2<f32>(0.04, 0.03), 41.0));
    var d = Detail(vec3<f32>(1.0), 0.0, vec3<f32>(0.0));
    d.tint = vec3<f32>(1.0 + k * clamp(0.13 * tone + 0.06 * pore + 0.06 * wave.w - 0.14 * stray, -0.45, 0.35));
    d.rough = k * (0.05 * tone + 0.05 * wave.w + 0.08 * stray);
    let g = 0.11 * slope + 0.035 * wave.xy;
    d.grad = k * (e * g.x + f * g.y);
    return d;
}

// Kinds: `scene::finish`.
fn surface_detail(kind: u32, place: vec3<f32>, pixel: f32, k: f32) -> Detail {
    // Drawn in a space blown up by FINE: slopes, being ratios, are unchanged.
    let q = place * FINE;
    let px = pixel * FINE;
    var d = Detail(vec3<f32>(1.0), 0.0, vec3<f32>(0.0));
    switch kind {
        case 1u: {
            // Sand-cast aluminium, bead-blasted clean: an even, faint sand grain.
            let a = grain(q, 0.0016, px);
            d.grad = 0.035 * a.xyz;
            d.rough = 0.015 * a.w;
        }
        case 2u: {
            // Cast iron: the same, a little coarser.
            let a = grain(q, 0.0022, px);
            d.grad = 0.05 * a.xyz;
            d.rough = 0.02 * a.w;
        }
        case 3u: {
            // Turned or milled: fine concentric grooves about the z axis of the part.
            let rad = length(q.xy);
            let pitch = 0.0011;
            let s = seen(pitch, px);
            let phase = TAU * (rad + q.z) / pitch + 2.0 * noise(vec3<f32>((rad + q.z) / 0.004, 0.0, 0.0)).w;
            let radial = select(vec2<f32>(0.0), q.xy / rad, rad > 1e-5);
            d.grad = 0.09 * s * cos(phase) * vec3<f32>(radial, 1.0);
            d.rough = 0.05 * s * sin(phase) + 0.04 * grain(q, 0.009, px).w;
            d.tint *= 1.0 + 0.03 * s * sin(phase);
        }
        case 4u: {
            // Honed liner: two families of fine crossed scratches, close together and hardly deep, over smooth plateaus.
            d.rough = -0.04 + 0.03 * grain(q, 0.008, px).w;
            hone(q, 0.0011, 1.0, px, &d);
            hone(q, 0.0011, -1.0, px, &d);
            hone(q, 0.0006, 1.0, px, &d);
            hone(q, 0.0006, -1.0, px, &d);
        }
        case 5u: {
            // Moulded plastic: the spark-eroded grain of the mould.
            let a = grain(q, 0.0011, px);
            d.grad = 0.04 * a.xyz;
            d.rough = 0.02 * a.w;
        }
        case 6u: {
            // Rubber and silicone.
            let a = grain(q, 0.001, px);
            d.grad = 0.03 * a.xyz;
            d.rough = 0.02 * a.w;
        }
        case 7u: {
            // Wrinkle paint: a network of creases.
            let a = grain(q, 0.0028, px);
            let b = grain(q, 0.0012, px);
            d.grad = -0.15 * sign(a.w) * a.xyz - 0.06 * sign(b.w) * b.xyz;
            d.rough = 0.06 * b.w;
            d.tint *= 1.0 - 0.1 * abs(a.w);
        }
        case 8u: {
            // Forged and shot-peened: shallow dimples.
            let a = grain(q, 0.0018, px);
            let m = grain(q, 0.012, px);
            d.grad = 0.07 * a.xyz;
            d.rough = 0.08 * m.w + 0.05 * a.w;
            d.tint *= 1.0 + 0.06 * m.w;
        }
        case 9u: {
            // Drawn and formed tube: clean, only a faint grain.
            let a = grain(q, 0.0012, px);
            d.grad = 0.008 * a.xyz;
            d.rough = 0.01 * a.w;
        }
        case 10u: {
            // Zinc plating: smooth and even.
            let a = grain(q, 0.0015, px);
            d.grad = 0.01 * a.xyz;
            d.rough = 0.015 * a.w;
        }
        case 11u: {
            // Filter paper: fibres.
            let a = grain(q, 0.0009, px);
            d.grad = 0.22 * a.xyz;
            d.tint *= 1.0 + 0.14 * a.w;
        }
        case 12u: {
            // Face milling: arcs of the cutter (radius `tool`), one feed apart along z.
            let tool = 0.1;
            let feed = 0.0016;
            let s = seen(feed, px);
            let x = clamp(q.x, -0.9 * tool, 0.9 * tool);
            let reach = sqrt(tool * tool - x * x);
            let phase = TAU * (q.z - reach) / feed;
            d.grad = 0.05 * s * cos(phase) * vec3<f32>(x / reach, 0.0, 1.0);
            d.rough = 0.05 * s * sin(phase) + 0.03 * grain(q, 0.012, px).w;
            d.tint *= 1.0 + 0.025 * s * sin(phase);
        }
        default: {}
    }
    d.tint = vec3<f32>(1.0) + k * (d.tint - vec3<f32>(1.0));
    d.rough *= k;
    d.grad *= 0.8 * k;
    return d;
}
