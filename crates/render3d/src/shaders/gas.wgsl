// Gases in the cylinders and ducts, shared by the raster view and the path tracer.
//
// Positions, densities, compositions, temperatures and the flame radius are the simulated ones.
// The simulation is 0D in the cylinders: wrinkling, jets, tints and opacities are illustrative [S].
// Hot gas glows like a black body at its temperature through a small emissivity (soot).

struct Cyl {
    // world → local rows; local: origin on the bore axis at the deck, z up, exhaust towards +x
    w0: vec4<f32>,
    w1: vec4<f32>,
    w2: vec4<f32>,
    // bore radius, crown height, roof height, roof kind (0 flat, 1 pent, 2 hemispherical)
    dims: vec4<f32>,
    // density over that of ambient air, fuel fraction, burned fraction, flame radius
    comp: vec4<f32>,
    // two zones burning, burned fraction of the charge, diesel, number of plugs
    state: vec4<f32>,
    // black-body radiance of the burned and unburned zones, cd/m²; w: their temperature
    glow_b: vec4<f32>,
    glow_u: vec4<f32>,
    // tips of the plugs; plugs[0].w: x of the ridge of a pent roof
    plugs: array<vec4<f32>, 4>,
};

struct GasParams {
    // fresh gas, combustion, exhaust shown (0/1); opacity
    a: vec4<f32>,
    // flame brightness, wrinkling, emissivity of the burned gas per metre, ambient luminance
    b: vec4<f32>,
    // march steps, number of cylinders (0: no gas), natural look (0: black body only), time phase
    c: vec4<f32>,
    // the section plane applies to the gas (0/1), darkness and spacing of the hatching
    d: vec4<f32>,
    cyl: array<Cyl, 32>,
};

struct Medium {
    // light added in front of what is behind, and the fraction of that which gets through
    e: vec3<f32>,
    t: f32,
};

fn hash31(p: vec3<f32>) -> f32 {
    let q = fract(p * vec3<f32>(0.1031, 0.1030, 0.0973));
    let r = q + dot(q, q.yzx + 33.33);
    return fract((r.x + r.y) * r.z);
}

fn vnoise(p: vec3<f32>) -> f32 {
    let i = floor(p);
    let f = fract(p);
    let u = f * f * (3.0 - 2.0 * f);
    let a = mix(hash31(i), hash31(i + vec3<f32>(1.0, 0.0, 0.0)), u.x);
    let b = mix(hash31(i + vec3<f32>(0.0, 1.0, 0.0)), hash31(i + vec3<f32>(1.0, 1.0, 0.0)), u.x);
    let c = mix(hash31(i + vec3<f32>(0.0, 0.0, 1.0)), hash31(i + vec3<f32>(1.0, 0.0, 1.0)), u.x);
    let d = mix(hash31(i + vec3<f32>(0.0, 1.0, 1.0)), hash31(i + vec3<f32>(1.0, 1.0, 1.0)), u.x);
    return mix(mix(a, b, u.y), mix(c, d, u.y), u.z);
}

fn fbm(p: vec3<f32>) -> f32 {
    return (vnoise(p) + 0.5 * vnoise(p * 2.03 + 7.1) + 0.25 * vnoise(p * 4.1 + 3.7)) / 1.75;
}

fn roof_z(c: Cyl, p: vec2<f32>) -> f32 {
    let rb = c.dims.x;
    if (c.dims.w > 1.5) {
        return sqrt(max(rb * rb - dot(p, p), 0.0));
    }
    if (c.dims.w > 0.5) {
        let ridge = c.plugs[0].w;
        return max(min((rb + p.x) / (rb + ridge), (rb - p.x) / (rb - ridge)), 0.0) * c.dims.z;
    }
    return 0.0;
}

// Emission (cd/m² per metre) and extinction (1/m) of the gas of a cylinder at the local point `p`.
fn cyl_gas(c: Cyl, p: vec3<f32>) -> vec4<f32> {
    let natural = GAS.c.z;
    let rho = c.comp.x;
    let amb = GAS.b.w;
    let swirl = fbm(p * 55.0 + vec3<f32>(0.0, 0.0, GAS.c.w * 1.7));
    // Share of burned gas here: 1 behind the flame front.
    var burned = c.comp.z;
    var front = 0.0;
    if (c.state.x > 0.5) {
        if (c.state.z > 0.5) {
            // Diesel: spray plumes from the injector that widen into the bowl as the charge burns.
            let q = p - vec3<f32>(0.0, 0.0, roof_z(c, vec2<f32>(0.0)) - 0.002);
            let r = length(q.xy);
            let lobe = 0.5 + 0.5 * cos(atan2(q.y, q.x) * 7.0);
            let spread = c.state.y;
            let reach = c.dims.x * (0.35 + 0.9 * sqrt(spread));
            let plume = smoothstep(0.75 - spread, 1.0 - 0.6 * spread, lobe + 0.45 * (swirl - 0.5));
            burned = clamp(plume * smoothstep(reach, 0.7 * reach, r) * (0.55 + swirl), 0.0, 1.0);
        } else {
            var sd = 1e3;
            for (var k = 0u; k < min(u32(c.state.w), 4u); k += 1u) {
                sd = min(sd, length(p - c.plugs[k].xyz) - c.comp.w);
            }
            // Wrinkles grow with the flame, up to a fraction of its radius.
            let amp = GAS.b.y * min(0.35 * c.comp.w, 0.010);
            sd += amp * 2.0 * (fbm(p * 240.0 + vec3<f32>(GAS.c.w * 3.1, 0.0, 0.0)) - 0.5) + 0.7 * amp * (swirl - 0.5);
            burned = smoothstep(0.0012, -0.0012, sd);
            let w = 0.0014;
            front = exp(-(sd * sd) / (w * w)) / (w * 1.7725);
        }
    }
    let fresh = 1.0 - burned;
    var emission = vec3<f32>(0.0);
    var ext = 0.0;
    if (GAS.a.y > 0.5) {
        let k = GAS.b.z * (1.0 + 40.0 * c.state.z * c.state.x);
        emission += c.glow_b.rgb * (k * burned * (0.6 + 0.8 * swirl));
        // Blue-green chemiluminescence of the thin reaction zone.
        emission += natural * GAS.b.x * 5.0 * amb * front * vec3<f32>(0.16, 0.42, 1.0);
        ext += k * burned;
    }
    if (natural > 0.5) {
        if (GAS.a.x > 0.5) {
            let s = GAS.a.w * rho * fresh * (1.0 - c.comp.z) * (0.30 + 14.0 * c.comp.y) * (0.55 + 0.9 * swirl);
            emission += s * amb * vec3<f32>(0.42, 0.66, 1.0);
            ext += s;
        }
        if (GAS.a.z > 0.5) {
            let s = GAS.a.w * 0.7 * rho * c.comp.z * (1.0 - c.state.x) * (0.4 + 1.2 * swirl);
            emission += s * amb * vec3<f32>(0.60, 0.52, 0.45);
            ext += s;
        }
    }
    return vec4<f32>(emission, ext);
}

// Interval of the ray inside the bore between crown and roof ridge, in ray parameter.
fn cyl_span(c: Cyl, ro: vec3<f32>, rd: vec3<f32>) -> vec2<f32> {
    let a = dot(rd.xy, rd.xy);
    let b = dot(ro.xy, rd.xy);
    let q = dot(ro.xy, ro.xy) - c.dims.x * c.dims.x;
    let disc = b * b - a * q;
    if (disc <= 0.0) {
        return vec2<f32>(1.0, 0.0);
    }
    var t0 = 0.0;
    var t1 = 1e9;
    if (a > 1e-9) {
        t0 = (-b - sqrt(disc)) / a;
        t1 = (-b + sqrt(disc)) / a;
    } else if (q > 0.0) {
        return vec2<f32>(1.0, 0.0);
    }
    let top = c.dims.z + 1e-4;
    let dz = select(rd.z, 1e-7, abs(rd.z) < 1e-7);
    let za = (c.dims.y - ro.z) / dz;
    let zb = (top - ro.z) / dz;
    return vec2<f32>(max(t0, min(za, zb)), min(t1, max(za, zb)));
}

fn cyl_local(c: Cyl, p: vec3<f32>, w: f32) -> vec3<f32> {
    return vec3<f32>(dot(c.w0.xyz, p) + c.w0.w * w, dot(c.w1.xyz, p) + c.w1.w * w, dot(c.w2.xyz, p) + c.w2.w * w);
}

// Part of [t0, t1] on the kept side of the section plane.
fn clip_plane(ro: vec3<f32>, rd: vec3<f32>, plane: vec4<f32>, span: vec2<f32>) -> vec2<f32> {
    let dn = dot(plane.xyz, rd);
    let h = dot(plane.xyz, ro) + plane.w;
    if (abs(dn) < 1e-7) {
        return select(span, vec2<f32>(1.0, 0.0), h > 0.0);
    }
    let t = -h / dn;
    return select(vec2<f32>(max(span.x, t), span.y), vec2<f32>(span.x, min(span.y, t)), dn > 0.0);
}

// Gas of cylinder `k` along the ray between t0 and t1.
fn cyl_march(k: u32, ro: vec3<f32>, rd: vec3<f32>, span: vec2<f32>, jitter: f32) -> Medium {
    var m: Medium;
    m.e = vec3<f32>(0.0);
    m.t = 1.0;
    let c = GAS.cyl[k];
    let n = max(GAS.c.x, 4.0);
    let dt = (span.y - span.x) / n;
    if (dt <= 0.0) {
        return m;
    }
    let lo = cyl_local(c, ro, 1.0);
    let ld = cyl_local(c, rd, 0.0);
    for (var i = 0.0; i < n; i += 1.0) {
        let p = lo + ld * (span.x + (i + jitter) * dt);
        if (p.z > roof_z(c, p.xy)) {
            continue;
        }
        let g = cyl_gas(c, p);
        m.e += m.t * g.rgb * dt;
        m.t *= exp(-g.a * dt);
    }
    return m;
}

// Gas in front of the inside wall of a duct of radius `r`: a chord of a straight tube of axis `ax`,
// no longer than `reach`. `gas`: tint and extinction, `glow`: emission per metre.
fn duct_film(gas: vec4<f32>, glow: vec3<f32>, n: vec3<f32>, v: vec3<f32>, ax: vec3<f32>, r: f32, reach: f32, p: vec3<f32>) -> Medium {
    var m: Medium;
    let va = dot(v, ax);
    let chord = min(2.0 * max(dot(n, v), 0.0) * r / max(1.0 - va * va, 0.06), reach);
    let q = p + v * (0.5 * chord);
    let puff = 0.45 + 1.1 * fbm(q * 45.0 + vec3<f32>(GAS.c.w * 2.3, 0.0, 0.0));
    let ext = gas.a * GAS.a.w * puff * GAS.c.z;
    let t = exp(-ext * chord);
    m.t = t;
    m.e = gas.rgb * GAS.b.w * (1.0 - t) + glow * GAS.b.z * chord * puff;
    return m;
}
