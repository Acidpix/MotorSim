// Progressive path tracer: one sample per pixel per dispatch, accumulated.
//
// Light transport: unidirectional path tracing with next-event estimation of the environment
// (importance-sampled, M. Pharr, W. Jakob, G. Humphreys, PBRT 3rd ed. §14.2.4) combined with BSDF
// sampling by multiple importance sampling, power heuristic (E. Veach, PhD thesis, 1997, §9.2).
// The area lights are sampled on their surface and combined with it in the same way.
// Emissive surfaces (black-body walls) are found by BSDF sampling only.
// BSDF: Lambert + GGX microfacets (B. Walter et al., EGSR 2007) with separable Smith shadowing,
// sampled by visible normals (E. Heitz, "Sampling the GGX distribution of visible normals", JCGT
// 7(4), 2018); smooth dielectric with the exact Fresnel equations.
// Random numbers: PCG hash (M. Jarzynski, M. Olano, "Hash functions for GPU rendering", JCGT 9(3),
// 2020). Orthonormal basis: T. Duff et al., JCGT 6(1), 2017.

const PI: f32 = 3.14159265358979;
const TAU: f32 = 6.28318530717959;
const INF: f32 = 1e30;
const NONE: u32 = 0xffffffffu;

const F_CUT: u32 = 1u;
const F_TWO_SIDED: u32 = 2u;
const F_GLASS: u32 = 4u;
const F_PASS: u32 = 8u;
const F_GAS: u32 = 16u;
const F_FILM: u32 = 32u;
const F_LIQUID: u32 = 64u;
const F_ARC: u32 = 128u;
// Bits 8 to 11: surface finish (`surface.wgsl`).

struct Node {
    bmin: vec3<f32>,
    a: u32,
    bmax: vec3<f32>,
    count: u32,
};

struct Inst {
    w0: vec4<f32>,
    w1: vec4<f32>,
    w2: vec4<f32>,
    base: vec4<f32>,
    emission: vec4<f32>,
    mat: vec4<f32>,
    clip_a: vec4<f32>,
    clip_b: vec4<f32>,
    clip_c: vec4<f32>,
    root: u32,
    flags: u32,
    cell_first: u32,
    cell_count: u32,
};

struct Params {
    cam_pos: vec4<f32>,
    cam_right: vec4<f32>,
    cam_up: vec4<f32>,
    cam_fwd: vec4<f32>,
    // aperture radius, focus distance, tan(vfov / 2), aspect
    lens: vec4<f32>,
    plane: vec4<f32>,
    // width, height, sample index, slice count
    info: vec4<u32>,
    // max bounces, plane active, env width, env height
    opts: vec4<u32>,
    // env intensity, env yaw, mean of the sampled function, area lights
    envp: vec4<f32>,
    // per motion slice: TLAS root
    slices: array<vec4<u32>, 16>,
    // bottom colour, mode (0: the environment); top colour, blur of the environment
    bg0: vec4<f32>,
    bg1: vec4<f32>,
    // place, gain and mip level of a decor or picture (backdrop.wgsl)
    bg2: vec4<f32>,
    lights: array<AreaLight, 16>,
};

@group(0) @binding(0) var<uniform> P: Params;
@group(0) @binding(1) var<storage, read> geo: array<vec4<f32>>;
@group(0) @binding(2) var<storage, read> tris: array<vec4<u32>>;
@group(0) @binding(5) var<storage, read> insts: array<Inst>;
@group(0) @binding(6) var<storage, read> cdf: array<f32>;
@group(0) @binding(7) var<storage, read_write> accum: array<vec4<f32>>;
@group(0) @binding(8) var env_tex: texture_2d<f32>;
@group(0) @binding(9) var out_tex: texture_storage_2d<rgba16float, write>;

struct Cell {
    base: vec4<f32>,
    emission: vec4<f32>,
    glow: vec4<f32>,
};
@group(0) @binding(10) var<storage, read> cells: array<Cell>;
@group(0) @binding(11) var<uniform> GAS: GasParams;

var<private> rng: u32;

fn pcg(v: u32) -> u32 {
    let s = v * 747796405u + 2891336453u;
    let w = ((s >> ((s >> 28u) + 4u)) ^ s) * 277803737u;
    return (w >> 22u) ^ w;
}

fn rand() -> f32 {
    rng = pcg(rng);
    return f32(rng >> 8u) * (1.0 / 16777216.0);
}

fn lum(c: vec3<f32>) -> f32 {
    return dot(c, vec3<f32>(0.2126, 0.7152, 0.0722));
}

struct Hit {
    t: f32,
    inst: u32,
    tri: u32,
    u: f32,
    v: f32,
    front: bool,
    cap: bool,
};

// --- environment -----------------------------------------------------------------------------

fn env_texel(d: vec3<f32>) -> vec2<u32> {
    let phi = atan2(d.y, d.x) - P.envp.y;
    let u = fract(phi / TAU);
    let v = acos(clamp(d.z, -1.0, 1.0)) / PI;
    return vec2<u32>(min(u32(u * f32(P.opts.z)), P.opts.z - 1u), min(u32(v * f32(P.opts.w)), P.opts.w - 1u));
}

fn env_radiance(d: vec3<f32>) -> vec3<f32> {
    return textureLoad(env_tex, env_texel(d), 0).rgb * P.envp.x;
}

// Solid-angle density of `env_sample` in direction `d`.
fn env_pdf(d: vec3<f32>) -> f32 {
    let ij = env_texel(d);
    let theta_j = PI * (f32(ij.y) + 0.5) / f32(P.opts.w);
    let f = (lum(textureLoad(env_tex, ij, 0).rgb) + 1e-6) * sin(theta_j);
    let s = max(sqrt(max(1.0 - d.z * d.z, 0.0)), 1e-6);
    return f / (P.envp.z * 2.0 * PI * PI * s);
}

// Largest index i in [lo, hi) with cdf[base + i] <= x.
fn search(base: u32, n: u32, x: f32) -> u32 {
    var lo = 0u;
    var hi = n;
    loop {
        if (hi - lo <= 1u) {
            break;
        }
        let mid = (lo + hi) / 2u;
        if (cdf[base + mid] <= x) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return lo;
}

fn env_sample(u1: f32, u2: f32) -> vec4<f32> {
    let w = P.opts.z;
    let h = P.opts.w;
    let j = search(0u, h, u1);
    let m0 = cdf[j];
    let m1 = cdf[j + 1u];
    let dv = select(0.5, (u1 - m0) / (m1 - m0), m1 > m0);
    let rowb = h + 1u + j * (w + 1u);
    let i = search(rowb, w, u2);
    let c0 = cdf[rowb + i];
    let c1 = cdf[rowb + i + 1u];
    let du = select(0.5, (u2 - c0) / (c1 - c0), c1 > c0);
    let theta = PI * (f32(j) + clamp(dv, 0.0, 1.0)) / f32(h);
    let phi = TAU * (f32(i) + clamp(du, 0.0, 1.0)) / f32(w) + P.envp.y;
    let st = sin(theta);
    let d = vec3<f32>(cos(phi) * st, sin(phi) * st, cos(theta));
    return vec4<f32>(d, env_pdf(d));
}

// --- area lights -----------------------------------------------------------------------------

// Weight of a light in the choice of the one to sample from `p`: about what it sends there. All of a
// flat face is on the same side of `p`.
fn light_weight(k: u32, p: vec3<f32>) -> f32 {
    let L = P.lights[k];
    let d = p - L.centre.xyz;
    if (dot(d, L.fwd.xyz) <= 0.0) {
        return 0.0;
    }
    let a = light_area(L);
    return (lum(L.radiance.rgb) + 1e-9) * a / (dot(d, d) + a);
}

fn light_weights(p: vec3<f32>) -> f32 {
    var sum = 0.0;
    for (var k = 0u; k < u32(P.envp.w); k += 1u) {
        sum += light_weight(k, p);
    }
    return sum;
}

// Solid-angle density of the sampling of light `k` from `p`, at the distance `t` along `rd`.
fn light_pdf(k: u32, p: vec3<f32>, rd: vec3<f32>, t: f32) -> f32 {
    let L = P.lights[k];
    return light_weight(k, p) / max(light_weights(p), 1e-30) * t * t / (light_area(L) * max(-dot(rd, L.fwd.xyz), 1e-6));
}

// --- BSDF ------------------------------------------------------------------------------------

fn onb(n: vec3<f32>) -> mat3x3<f32> {
    let s = select(-1.0, 1.0, n.z >= 0.0);
    let a = -1.0 / (s + n.z);
    let b = n.x * n.y * a;
    let t = vec3<f32>(1.0 + s * n.x * n.x * a, s * b, -s * n.x);
    let bt = vec3<f32>(b, s + n.y * n.y * a, -n.y);
    return mat3x3<f32>(t, bt, n);
}

fn ggx_d(nh: f32, a2: f32) -> f32 {
    let k = nh * nh * (a2 - 1.0) + 1.0;
    return a2 / (PI * k * k);
}

fn smith_g1(nx: f32, a2: f32) -> f32 {
    return 2.0 * nx / (nx + sqrt(a2 + (1.0 - a2) * nx * nx));
}

struct Surf {
    base: vec3<f32>,
    metallic: f32,
    rough: f32,
};

fn spec_prob(s: Surf, nv: f32) -> f32 {
    if (s.metallic > 0.99) {
        return 1.0;
    }
    let f0 = mix(vec3<f32>(0.04), s.base, s.metallic);
    let fv = lum(f0 + (1.0 - f0) * pow(1.0 - nv, 5.0));
    let dv = lum(s.base) * (1.0 - s.metallic);
    return clamp(fv / max(fv + dv, 1e-6), 0.1, 0.9);
}

// BSDF value (without the cosine) and sampling density for directions v (to the viewer) and l.
fn bsdf_eval(s: Surf, n: vec3<f32>, v: vec3<f32>, l: vec3<f32>) -> vec4<f32> {
    let nl = dot(n, l);
    let nv = dot(n, v);
    if (nl <= 0.0 || nv <= 0.0) {
        return vec4<f32>(0.0);
    }
    let h = normalize(v + l);
    let nh = max(dot(n, h), 0.0);
    let vh = max(dot(v, h), 0.0);
    let a = max(s.rough * s.rough, 0.002);
    let a2 = a * a;
    let f0 = mix(vec3<f32>(0.04), s.base, s.metallic);
    let f = f0 + (1.0 - f0) * pow(1.0 - vh, 5.0);
    let d = ggx_d(nh, a2);
    let g1v = smith_g1(nv, a2);
    let spec = f * d * g1v * smith_g1(nl, a2) / (4.0 * nl * nv);
    let diff = (1.0 - s.metallic) * s.base * (1.0 - f) / PI;
    let ps = spec_prob(s, nv);
    let pdf = ps * d * g1v / (4.0 * nv) + (1.0 - ps) * nl / PI;
    return vec4<f32>(spec + diff, pdf);
}

fn sample_vndf(ve: vec3<f32>, a: f32, u1: f32, u2: f32) -> vec3<f32> {
    let vh = normalize(vec3<f32>(a * ve.x, a * ve.y, ve.z));
    let lensq = vh.x * vh.x + vh.y * vh.y;
    var t1 = vec3<f32>(1.0, 0.0, 0.0);
    if (lensq > 0.0) {
        t1 = vec3<f32>(-vh.y, vh.x, 0.0) / sqrt(lensq);
    }
    let t2 = cross(vh, t1);
    let r = sqrt(u1);
    let ph = TAU * u2;
    let p1 = r * cos(ph);
    let s = 0.5 * (1.0 + vh.z);
    let p2 = (1.0 - s) * sqrt(max(1.0 - p1 * p1, 0.0)) + s * r * sin(ph);
    let nh = p1 * t1 + p2 * t2 + sqrt(max(0.0, 1.0 - p1 * p1 - p2 * p2)) * vh;
    return normalize(vec3<f32>(a * nh.x, a * nh.y, max(0.0, nh.z)));
}

fn bsdf_sample(s: Surf, n: vec3<f32>, v: vec3<f32>) -> vec3<f32> {
    let tbn = onb(n);
    let nv = max(dot(n, v), 1e-6);
    if (rand() < spec_prob(s, nv)) {
        let ve = transpose(tbn) * v;
        let a = max(s.rough * s.rough, 0.002);
        let h = tbn * sample_vndf(ve, a, rand(), rand());
        return reflect(-v, h);
    }
    let r = sqrt(rand());
    let ph = TAU * rand();
    return tbn * vec3<f32>(r * cos(ph), r * sin(ph), sqrt(max(0.0, 1.0 - r * r)));
}

fn fresnel_dielectric(cos_i: f32, eta: f32) -> f32 {
    let s2 = eta * eta * (1.0 - cos_i * cos_i);
    if (s2 >= 1.0) {
        return 1.0;
    }
    let ct = sqrt(1.0 - s2);
    let rs = (eta * cos_i - ct) / (eta * cos_i + ct);
    let rp = (cos_i - eta * ct) / (cos_i + eta * ct);
    return 0.5 * (rs * rs + rp * rp);
}

// --- main ------------------------------------------------------------------------------------

// First opaque surface of a camera path, for the real-time renderer.
struct Guide {
    found: bool,
    cap: bool,
    inst: u32,
    p: vec3<f32>,
    n: vec3<f32>,
    s: Surf,
};
var<private> guide_on: bool;
var<private> guide: Guide;

// Radiance along a camera ray; `ndc`: place on the screen, for a background fixed to it.
fn path(ro0: vec3<f32>, rd0: vec3<f32>, ndc: vec2<f32>, slice: u32) -> vec3<f32> {
    var ro = ro0;
    var rd = rd0;
    var radiance = vec3<f32>(0.0);
    var thr = vec3<f32>(1.0);
    var specular = true;
    // The ray still comes straight from the camera (through glass at most).
    var direct = true;
    var last_pdf = 1.0;
    // Last scattering vertex: the ray may go through films since.
    var from_p = ro0;
    var depth = 0u;
    var passes = 0u;
    loop {
        let h = trace(ro, rd, INF, slice, false);
        // Gas of the cylinders on the way.
        for (var k = 0u; k < u32(GAS.c.y); k += 1u) {
            let c = GAS.cyl[k];
            var span = cyl_span(c, cyl_local(c, ro, 1.0), cyl_local(c, rd, 0.0));
            span = vec2<f32>(max(span.x, 0.0), min(span.y, h.t));
            if (GAS.d.x > 0.5 && P.opts.y != 0u) {
                span = clip_plane(ro, rd, P.plane, span);
            }
            if (span.y > span.x) {
                let m = cyl_march(k, ro, rd, span, rand());
                radiance += thr * m.e;
                if (specular) {
                    // Elsewhere the arc is sampled as a light.
                    radiance += thr * spark_halo(k, ro, rd, span);
                }
                thr *= m.t;
            }
        }
        // Lights on the way.
        for (var k = 0u; k < u32(P.envp.w); k += 1u) {
            if (direct && P.lights[k].fwd.w < 0.5) {
                continue;
            }
            let e = light_hit(P.lights[k], ro, rd);
            if (e.w > 0.0 && e.w < h.t) {
                var w = 1.0;
                if (!specular) {
                    let pl = light_pdf(k, from_p, rd, dot(ro + rd * e.w - from_p, rd));
                    w = last_pdf * last_pdf / (last_pdf * last_pdf + pl * pl);
                }
                radiance += thr * e.rgb * w;
            }
        }
        if (h.inst == NONE) {
            if (direct && P.bg0.w > 0.5) {
                radiance += thr * backdrop(rd, ndc, P.bg0, P.bg1, P.bg2);
                break;
            }
            if (direct && P.bg1.w > 0.0) {
                // Blurred environment: directions spread over a cap of up to 35°.
                let ct = 1.0 - rand() * (1.0 - cos(0.61 * P.bg1.w));
                let ph = TAU * rand();
                rd = onb(rd) * vec3<f32>(sqrt(1.0 - ct * ct) * cos(ph), sqrt(1.0 - ct * ct) * sin(ph), ct);
            }
            let le = env_radiance(rd);
            if (specular) {
                radiance += thr * le;
            } else {
                let pe = env_pdf(rd);
                radiance += thr * le * (last_pdf * last_pdf / (last_pdf * last_pdf + pe * pe));
            }
            break;
        }
        let I = insts[h.inst];
        let p = ro + rd * h.t;
        if ((I.flags & F_PASS) != 0u) {
            // Glowing data surface (flame front): emits and lets the ray through.
            if (specular || (I.flags & F_ARC) == 0u) {
                radiance += thr * I.emission.rgb * I.base.a;
            }
            ro = p + rd * 1e-4;
            passes += 1u;
            if (passes > 6u) {
                break;
            }
            continue;
        }
        if ((I.flags & F_FILM) != 0u && !h.cap && rand() >= I.base.a) {
            // Coloured film: this share of the light goes through.
            ro = p + rd * 1e-5;
            passes += 1u;
            if (passes > 24u) {
                break;
            }
            continue;
        }
        // Normals.
        let tv = tris[h.tri];
        let w0 = 1.0 - h.u - h.v;
        let no = geo[2u * tv.x + 1u].xyz * w0 + geo[2u * tv.y + 1u].xyz * h.u + geo[2u * tv.z + 1u].xyz * h.v;
        let p0 = geo[2u * tv.x].xyz;
        let go = cross(geo[2u * tv.y].xyz - p0, geo[2u * tv.z].xyz - p0);
        var ns = normalize(I.w0.xyz * no.x + I.w1.xyz * no.y + I.w2.xyz * no.z);
        var ng = normalize(I.w0.xyz * go.x + I.w1.xyz * go.y + I.w2.xyz * go.z);
        var s: Surf;
        s.base = I.base.rgb;
        s.metallic = I.mat.x;
        s.rough = I.mat.y;
        var emission = I.emission.rgb;
        if (I.cell_count > 0u) {
            let c = geo[2u * tv.x].w * w0 + geo[2u * tv.y].w * h.u + geo[2u * tv.z].w * h.v;
            let x = clamp(c - 0.5, 0.0, f32(I.cell_count) - 1.0);
            let a = I.cell_first + u32(x);
            let b = min(a + 1u, I.cell_first + I.cell_count - 1u);
            s.base = mix(cells[a].base.rgb, cells[b].base.rgb, fract(x));
            emission = mix(cells[a].emission.rgb, cells[b].emission.rgb, fract(x));
            if ((I.flags & F_GAS) != 0u && h.front) {
                // Tube axis: gradient of the cell coordinate over the triangle.
                let e1 = geo[2u * tv.y].xyz - p0;
                let e2 = geo[2u * tv.z].xyz - p0;
                let c0 = geo[2u * tv.x].w;
                let gn = cross(e1, e2);
                let gr = cross(e2, gn) * (geo[2u * tv.y].w - c0) + cross(gn, e1) * (geo[2u * tv.z].w - c0);
                let ax = select(vec3<f32>(0.0), normalize(gr), dot(gr, gr) > 1e-30);
                let r = mix(I.clip_a.x, I.clip_a.y, clamp(c / f32(I.cell_count), 0.0, 1.0));
                var reach = h.t;
                if ((I.flags & F_CUT) != 0u && P.opts.y != 0u) {
                    let vn = -dot(P.plane.xyz, rd);
                    if (vn > 1e-5) {
                        reach = min(reach, -(dot(P.plane.xyz, p) + P.plane.w) / vn);
                    }
                }
                radiance += thr * duct_film(mix(cells[a].glow.rgb, cells[b].glow.rgb, fract(x)), ns, -rd, ax, r, reach, p);
            }
        }
        if (h.cap) {
            // Cut face: flat, hatched at 45° every 7 mm in the plane.
            ng = select(P.plane.xyz, -P.plane.xyz, dot(P.plane.xyz, rd) > 0.0);
            ns = ng;
            let tb = onb(P.plane.xyz);
            let k = fract((dot(p, tb[0]) + dot(p, tb[1])) / (0.007 * GAS.d.z));
            // A painted casting is bare metal inside (7: wrinkle paint).
            let metal = select(s.metallic, 1.0, ((I.flags >> 8u) & 15u) == 7u);
            if ((I.flags & F_LIQUID) == 0u) {
                // A port cast in a head is cut like its casting, whatever colours its surface.
                s.base = mix(vec3<f32>(0.78, 0.79, 0.81), select(s.base, vec3<f32>(0.913, 0.922, 0.924), (I.flags & F_GAS) != 0u), 0.4) * select(1.0, 1.0 - GAS.d.y, k < 0.14);
            }
            s.metallic = 0.0;
            s.rough = select(0.9, 0.35, (I.flags & F_LIQUID) != 0u);
            if (metal > 0.5 && (I.flags & F_LIQUID) == 0u && GAS.d.w > 0.0) {
                let px = length(p - P.cam_pos.xyz) * 2.0 * P.lens.z / f32(P.info.y);
                let d = cut_detail(p, ng, px, GAS.d.w);
                s.base = clamp(s.base * d.tint, vec3<f32>(0.0), vec3<f32>(1.0));
                s.metallic = 0.5;
                s.rough = clamp(0.40 + d.rough, 0.04, 1.0);
                ns = normalize(ns - d.grad);
            }
        } else if (!h.front) {
            ns = -ns;
            ng = -ng;
        }
        if (dot(ns, -rd) < 0.0) {
            ns = ng;
        }
        if (!h.cap) {
            radiance += thr * emission;
        }
        let finish = (I.flags >> 8u) & 15u;
        if (!h.cap && finish != 0u && GAS.d.w > 0.0) {
            // Place in the part's frame, in metres (the rows are those of the inverse transform).
            let size = 1.0 / max(vec3<f32>(length(I.w0.xyz), length(I.w1.xyz), length(I.w2.xyz)), vec3<f32>(1e-9));
            let q = (p0 * w0 + geo[2u * tv.y].xyz * h.u + geo[2u * tv.z].xyz * h.v) * size;
            let px = length(p - P.cam_pos.xyz) * 2.0 * P.lens.z / f32(P.info.y);
            let d = surface_detail(finish, q, px, GAS.d.w);
            s.base = clamp(s.base * d.tint, vec3<f32>(0.0), vec3<f32>(1.0));
            s.rough = clamp(s.rough + d.rough, 0.04, 1.0);
            var bump = I.w0.xyz * (size.x * d.grad.x) + I.w1.xyz * (size.y * d.grad.y) + I.w2.xyz * (size.z * d.grad.z);
            bump -= ns * dot(ns, bump);
            ns = normalize(ns - bump);
            if (dot(ns, -rd) < 0.0) {
                ns = ng;
            }
        }
        if (guide_on && direct && !guide.found && (I.flags & F_GLASS) == 0u) {
            guide.found = true;
            guide.cap = h.cap;
            guide.inst = h.inst;
            guide.p = p;
            guide.n = ns;
            guide.s = s;
        }
        if (depth >= P.opts.x) {
            break;
        }
        depth += 1u;
        let eps = 2e-5 + 1e-5 * length(p);
        let v = -rd;

        if ((I.flags & F_GLASS) != 0u) {
            // Smooth dielectric; `h.front` tells whether the ray enters.
            let ior = max(I.mat.w, 1.0001);
            let eta = select(ior, 1.0 / ior, h.front);
            let ci = clamp(dot(v, ng), 0.0, 1.0);
            let fr = fresnel_dielectric(ci, eta);
            if (rand() < fr) {
                rd = reflect(rd, ng);
                direct = false;
                ro = p + ng * eps;
            } else {
                rd = refract(rd, ng, eta);
                ro = p - ng * eps;
                thr *= I.base.rgb;
            }
            specular = true;
            continue;
        }

        let po = p + ng * eps;
        // Next-event estimation of the environment, unless it is black.
        let es = env_sample(rand(), rand());
        let l = es.xyz;
        if (P.envp.z * P.envp.x > 1e-4 && es.w > 0.0 && dot(ns, l) > 0.0 && dot(ng, l) > 0.0) {
            let fb = bsdf_eval(s, ns, v, l);
            if (fb.w > 0.0) {
                let sh = trace(po, l, INF, slice, true);
                if (sh.inst == NONE) {
                    let wgt = es.w * es.w / (es.w * es.w + fb.w * fb.w);
                    radiance += thr * fb.rgb * dot(ns, l) * env_radiance(l) * wgt / es.w;
                }
            }
        }
        // Next-event estimation of one of the lights.
        let sum = light_weights(po);
        if (sum > 0.0) {
            var x = rand() * sum;
            var pick = NONE;
            for (var k = 0u; k < u32(P.envp.w); k += 1u) {
                let w = light_weight(k, po);
                if (w > 0.0) {
                    pick = k;
                    x -= w;
                    if (x <= 0.0) {
                        break;
                    }
                }
            }
            let L = P.lights[pick];
            var q = 2.0 * vec2<f32>(rand(), rand()) - 1.0;
            if (L.centre.w > 0.5) {
                let r = sqrt(0.5 * (q.x + 1.0));
                q = r * vec2<f32>(cos(PI * q.y), sin(PI * q.y));
            }
            let to = L.centre.xyz + L.right.xyz * (q.x * L.right.w) + L.up.xyz * (q.y * L.up.w) - po;
            let dist = length(to);
            let ld = to / max(dist, 1e-9);
            if (dot(ns, ld) > 0.0 && dot(ng, ld) > 0.0) {
                let fl = bsdf_eval(s, ns, v, ld);
                let pl = light_pdf(pick, po, ld, dist);
                if (fl.w > 0.0 && trace(po, ld, dist, slice, true).inst == NONE) {
                    let e = L.radiance.rgb * light_profile(q, L.centre.w > 0.5, L.radiance.w);
                    radiance += thr * fl.rgb * dot(ns, ld) * e * (pl / (pl * pl + fl.w * fl.w));
                }
            }
        }
        // One of the arcs of the plugs, in proportion to what it sends here.
        if (GAS.a.z > 0.5) {
            var total = 0.0;
            var kept = 0.0;
            var at = vec3<f32>(0.0);
            var hue = vec3<f32>(0.0);
            for (var k = 0u; k < u32(GAS.c.y); k += 1u) {
                let c = GAS.cyl[k];
                if (c.spark.x <= 0.0 || c.plugs[3].w > 0.5) {
                    continue;
                }
                let q = cyl_local(c, po, 1.0);
                for (var j = 0u; j < min(u32(c.state.w), 4u); j += 1u) {
                    let to = c.plugs[j].xyz - q;
                    let w = c.spark.x / (dot(to, to) + SPARK_SIZE2);
                    total += w;
                    if (rand() * total <= w) {
                        kept = w;
                        // Rows of a rigid transform: the inverse is the transpose.
                        at = c.w0.xyz * to.x + c.w1.xyz * to.y + c.w2.xyz * to.z;
                        hue = spark_colour(c);
                    }
                }
            }
            if (kept > 0.0) {
                at += 0.0004 * (vec3<f32>(rand(), rand(), rand()) - 0.5);
                let dist = length(at);
                let ld = at / max(dist, 1e-9);
                if (dot(ns, ld) > 0.0 && dot(ng, ld) > 0.0) {
                    let fl = bsdf_eval(s, ns, v, ld);
                    if (fl.w > 0.0 && trace(po, ld, dist, slice, true).inst == NONE) {
                        radiance += thr * fl.rgb * dot(ns, ld) * hue * (total * GAS.b.w * SPARK_POWER * PI);
                    }
                }
            }
        }
        // BSDF sampling.
        let nl = bsdf_sample(s, ns, v);
        let fb = bsdf_eval(s, ns, v, nl);
        if (fb.w <= 0.0 || dot(ng, nl) <= 0.0) {
            break;
        }
        thr *= fb.rgb * dot(ns, nl) / fb.w;
        last_pdf = fb.w;
        specular = false;
        direct = false;
        from_p = po;
        ro = po;
        rd = nl;
        // Russian roulette after three bounces.
        if (depth > 3u) {
            let q = clamp(max(thr.x, max(thr.y, thr.z)), 0.05, 0.95);
            if (rand() > q) {
                break;
            }
            thr /= q;
        }
    }
    if (any(radiance != radiance) || any(abs(radiance) > vec3<f32>(1e12))) {
        radiance = vec3<f32>(0.0);
    }
    return radiance;
}

@compute @workgroup_size(8, 8, 1)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    let w = P.info.x;
    let hgt = P.info.y;
    if (gid.x >= w || gid.y >= hgt) {
        return;
    }
    let idx = gid.y * w + gid.x;
    rng = pcg(idx ^ pcg(P.info.z * 0x9E3779B9u + 0x632BE5ABu));
    let slice = min(u32(rand() * f32(P.info.w)), P.info.w - 1u);

    // Thin-lens camera.
    let jx = (f32(gid.x) + rand()) / f32(w) * 2.0 - 1.0;
    let jy = 1.0 - (f32(gid.y) + rand()) / f32(hgt) * 2.0;
    let th = P.lens.z;
    let dir0 = normalize(P.cam_fwd.xyz + P.cam_right.xyz * (jx * th * P.lens.w) + P.cam_up.xyz * (jy * th));
    var ro = P.cam_pos.xyz;
    var rd = dir0;
    if (P.lens.x > 0.0) {
        let focus = ro + dir0 * (P.lens.y / dot(dir0, P.cam_fwd.xyz));
        let r = P.lens.x * sqrt(rand());
        let ph = TAU * rand();
        ro = ro + P.cam_right.xyz * (r * cos(ph)) + P.cam_up.xyz * (r * sin(ph));
        rd = normalize(focus - ro);
    }

    let radiance = path(ro, rd, vec2<f32>(jx, jy), slice);
    var acc = vec4<f32>(radiance, 1.0);
    if (P.info.z > 0u) {
        acc += accum[idx];
    }
    accum[idx] = acc;
    textureStore(out_tex, vec2<u32>(gid.xy), vec4<f32>(acc.rgb / acc.w, 1.0));
}
