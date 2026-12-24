// Progressive path tracer: one sample per pixel per dispatch, accumulated.
//
// Light transport: unidirectional path tracing with next-event estimation of the environment
// (importance-sampled, M. Pharr, W. Jakob, G. Humphreys, PBRT 3rd ed. §14.2.4) combined with BSDF
// sampling by multiple importance sampling, power heuristic (E. Veach, PhD thesis, 1997, §9.2).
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
    // env intensity, env yaw, mean of the sampled function, unused
    envp: vec4<f32>,
    // per motion slice: TLAS root
    slices: array<vec4<u32>, 16>,
    // bottom colour, 1: replaces the environment; top colour, blur of the environment
    bg0: vec4<f32>,
    bg1: vec4<f32>,
};

@group(0) @binding(0) var<uniform> P: Params;
@group(0) @binding(1) var<storage, read> geo: array<vec4<f32>>;
@group(0) @binding(2) var<storage, read> tris: array<vec4<u32>>;
@group(0) @binding(3) var<storage, read> blas: array<Node>;
@group(0) @binding(4) var<storage, read> tlas: array<Node>;
@group(0) @binding(5) var<storage, read> insts: array<Inst>;
@group(0) @binding(6) var<storage, read> cdf: array<f32>;
@group(0) @binding(7) var<storage, read_write> accum: array<vec4<f32>>;
@group(0) @binding(8) var env_tex: texture_2d<f32>;
@group(0) @binding(9) var out_tex: texture_storage_2d<rgba16float, write>;

struct Cell {
    base: vec4<f32>,
    emission: vec4<f32>,
    gas: vec4<f32>,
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

fn safe_inv(d: vec3<f32>) -> vec3<f32> {
    let s = select(vec3<f32>(1.0), vec3<f32>(-1.0), d < vec3<f32>(0.0));
    let m = max(abs(d), vec3<f32>(1e-20));
    return s / m;
}

fn box_hit(ro: vec3<f32>, inv: vec3<f32>, bmin: vec3<f32>, bmax: vec3<f32>, tmax: f32) -> bool {
    let t0 = (bmin - ro) * inv;
    let t1 = (bmax - ro) * inv;
    let tn = max(max(min(t0.x, t1.x), min(t0.y, t1.y)), min(t0.z, t1.z));
    let tf = min(min(max(t0.x, t1.x), max(t0.y, t1.y)), max(t0.z, t1.z));
    return tf >= max(tn, 0.0) && tn < tmax;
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

// Tests the triangles of instance `ii`; updates `h` with the closest acceptable hit.
fn intersect_instance(ii: u32, ro: vec3<f32>, rd: vec3<f32>, h: ptr<function, Hit>, shadow: bool) {
    let I = insts[ii];
    if (shadow && (I.flags & F_PASS) != 0u) {
        return;
    }
    let oro = vec3<f32>(dot(I.w0.xyz, ro) + I.w0.w, dot(I.w1.xyz, ro) + I.w1.w, dot(I.w2.xyz, ro) + I.w2.w);
    let ord = vec3<f32>(dot(I.w0.xyz, rd), dot(I.w1.xyz, rd), dot(I.w2.xyz, rd));
    let inv = safe_inv(ord);
    let cut = (I.flags & F_CUT) != 0u && P.opts.y != 0u;
    let clip = I.clip_c.y > 0.5;
    var stack: array<u32, 40>;
    var sp = 1u;
    stack[0] = I.root;
    loop {
        if (sp == 0u) {
            break;
        }
        sp -= 1u;
        let n = blas[stack[sp]];
        if (!box_hit(oro, inv, n.bmin, n.bmax, (*h).t)) {
            continue;
        }
        if (n.count == 0u) {
            if (sp < 38u) {
                stack[sp] = n.a;
                stack[sp + 1u] = n.a + 1u;
                sp += 2u;
            }
            continue;
        }
        for (var k = 0u; k < n.count; k += 1u) {
            let ti = n.a + k;
            let tv = tris[ti];
            let p0 = geo[2u * tv.x].xyz;
            let e1 = geo[2u * tv.y].xyz - p0;
            let e2 = geo[2u * tv.z].xyz - p0;
            let pv = cross(ord, e2);
            let det = dot(e1, pv);
            if (abs(det) < 1e-14) {
                continue;
            }
            let id = 1.0 / det;
            let tv0 = oro - p0;
            let u = dot(tv0, pv) * id;
            if (u < 0.0 || u > 1.0) {
                continue;
            }
            let q = cross(tv0, e1);
            let v = dot(ord, q) * id;
            if (v < 0.0 || u + v > 1.0) {
                continue;
            }
            let t = dot(e2, q) * id;
            if (t <= 1e-6 || t >= (*h).t) {
                continue;
            }
            let p = ro + rd * t;
            if (clip) {
                let rel = p - I.clip_a.xyz;
                let z = dot(rel, I.clip_b.xyz);
                if (length(rel - I.clip_b.xyz * z) > I.clip_a.w || z < I.clip_b.w || z > I.clip_c.x) {
                    continue;
                }
            }
            let front = det > 0.0;
            if (cut && dot(P.plane.xyz, p) + P.plane.w > 0.0) {
                continue;
            }
            (*h).t = t;
            (*h).inst = ii;
            (*h).tri = ti;
            (*h).u = u;
            (*h).v = v;
            (*h).front = front;
            (*h).cap = false;
            if (shadow) {
                return;
            }
        }
    }
}

fn trace(ro: vec3<f32>, rd: vec3<f32>, tmax: f32, slice: u32, shadow: bool) -> Hit {
    var h: Hit;
    h.t = tmax;
    h.inst = NONE;
    // Nearest surface of the solids of the section, on the kept side.
    var hc = h;
    let inv = safe_inv(rd);
    var stack: array<u32, 32>;
    var sp = 1u;
    stack[0] = P.slices[slice].x;
    loop {
        if (sp == 0u) {
            break;
        }
        sp -= 1u;
        let n = tlas[stack[sp]];
        if (!box_hit(ro, inv, n.bmin, n.bmax, max(h.t, hc.t))) {
            continue;
        }
        if (n.count == 0u) {
            if (sp < 30u) {
                stack[sp] = n.a;
                stack[sp + 1u] = n.a + 1u;
                sp += 2u;
            }
            continue;
        }
        for (var k = 0u; k < n.count; k += 1u) {
            if (P.opts.y != 0u && (insts[n.a + k].flags & F_CUT) != 0u) {
                intersect_instance(n.a + k, ro, rd, &hc, shadow);
            } else {
                intersect_instance(n.a + k, ro, rd, &h, shadow);
            }
            if (shadow && h.inst != NONE) {
                return h;
            }
            if (shadow && hc.inst != NONE) {
                return hc;
            }
        }
    }
    if (hc.inst != NONE && !hc.front) {
        // The first surface met on the kept side is left from inside: the ray entered the solid
        // through the section, and what it sees is the cut face.
        let dn = dot(P.plane.xyz, rd);
        if (dn < -1e-9) {
            let tp = -(dot(P.plane.xyz, ro) + P.plane.w) / dn;
            if (tp > 1e-6 && tp < hc.t) {
                hc.t = tp;
                hc.cap = true;
            }
        }
    }
    if (hc.inst != NONE && hc.t < h.t) {
        return hc;
    }
    return h;
}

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

    var radiance = vec3<f32>(0.0);
    var thr = vec3<f32>(1.0);
    var specular = true;
    // The ray still comes straight from the camera (through glass at most).
    var direct = true;
    var last_pdf = 1.0;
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
                thr *= m.t;
            }
        }
        if (h.inst == NONE) {
            if (direct && P.bg0.w > 0.5) {
                radiance += thr * mix(P.bg0.rgb, P.bg1.rgb, 0.5 * (jy + 1.0));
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
            radiance += thr * I.emission.rgb * I.base.a;
            ro = p + rd * 1e-4;
            passes += 1u;
            if (passes > 6u) {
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
                let m = duct_film(mix(cells[a].gas, cells[b].gas, fract(x)), mix(cells[a].glow.rgb, cells[b].glow.rgb, fract(x)), ns, -rd, ax, r, reach, p);
                radiance += thr * m.e;
                thr *= m.t;
            }
        }
        if (h.cap) {
            // Cut face: flat, hatched at 45° every 7 mm in the plane.
            ng = select(P.plane.xyz, -P.plane.xyz, dot(P.plane.xyz, rd) > 0.0);
            ns = ng;
            let tb = onb(P.plane.xyz);
            let k = fract((dot(p, tb[0]) + dot(p, tb[1])) / 0.007);
            s.base = mix(vec3<f32>(0.62, 0.63, 0.65), s.base, 0.25) * select(1.0, 0.45, k < 0.14 && GAS.d.y > 0.5);
            s.metallic = 0.0;
            s.rough = 0.9;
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
        // Next-event estimation of the environment.
        let es = env_sample(rand(), rand());
        let l = es.xyz;
        if (es.w > 0.0 && dot(ns, l) > 0.0 && dot(ng, l) > 0.0) {
            let fb = bsdf_eval(s, ns, v, l);
            if (fb.w > 0.0) {
                let sh = trace(po, l, INF, slice, true);
                if (sh.inst == NONE) {
                    let wgt = es.w * es.w / (es.w * es.w + fb.w * fb.w);
                    radiance += thr * fb.rgb * dot(ns, l) * env_radiance(l) * wgt / es.w;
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
    var acc = vec4<f32>(radiance, 1.0);
    if (P.info.z > 0u) {
        acc += accum[idx];
    }
    accum[idx] = acc;
    textureStore(out_tex, vec2<u32>(gid.xy), vec4<f32>(acc.rgb / acc.w, 1.0));
}
