// Real-time view: metallic-roughness shading lit by the environment map (prefiltered by mip
// level), section plane with hatched cut faces, clipping cylinders, ghost housings.

const PI: f32 = 3.14159265;
const TAU: f32 = 6.2831853;

struct Globals {
    view_proj: mat4x4<f32>,
    inv_view_proj: mat4x4<f32>,
    camera: vec4<f32>,
    plane: vec4<f32>,
    // x: section active, y: environment intensity, z: environment yaw, w: last mip level
    params: vec4<f32>,
    // x, y: viewport size in pixels, z: rim of the clear parts, w: area lights
    viewport: vec4<f32>,
    // bottom colour, mode (0: the environment); top colour, blur of the environment
    bg0: vec4<f32>,
    bg1: vec4<f32>,
    // place, gain and mip level of a decor or picture (backdrop.wgsl)
    bg2: vec4<f32>,
    lights: array<AreaLight, 16>,
};

@group(0) @binding(0) var<uniform> g: Globals;
@group(0) @binding(1) var env_tex: texture_2d<f32>;
@group(0) @binding(2) var env_samp: sampler;

struct Cell {
    base: vec4<f32>,
    emission: vec4<f32>,
    glow: vec4<f32>,
};
@group(0) @binding(3) var<storage, read> cells: array<Cell>;
@group(0) @binding(4) var<uniform> GAS: GasParams;

struct VIn {
    @location(0) pos: vec3<f32>,
    @location(1) nrm: vec3<f32>,
    @location(2) m0: vec4<f32>,
    @location(3) m1: vec4<f32>,
    @location(4) m2: vec4<f32>,
    @location(5) m3: vec4<f32>,
    @location(6) n0: vec4<f32>,
    @location(7) n1: vec4<f32>,
    @location(8) n2: vec4<f32>,
    @location(9) base: vec4<f32>,
    @location(10) emission: vec4<f32>,
    @location(11) mat: vec4<f32>,
    @location(12) clip_a: vec4<f32>,
    @location(13) clip_b: vec4<f32>,
    // z range end, clip active, first pipe cell, cell count
    @location(14) clip_c: vec4<f32>,
    @location(15) coord: f32,
};

struct VOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) @interpolate(flat) base: vec4<f32>,
    @location(3) @interpolate(flat) emission: vec4<f32>,
    @location(4) @interpolate(flat) mat: vec4<f32>,
    @location(5) @interpolate(flat) clip_a: vec4<f32>,
    @location(6) @interpolate(flat) clip_b: vec4<f32>,
    @location(7) @interpolate(flat) clip_c: vec4<f32>,
    @location(8) coord: f32,
    // place in the part's frame, m, and the axes of that frame in the world
    @location(9) local: vec3<f32>,
    @location(10) @interpolate(flat) ax: vec3<f32>,
    @location(11) @interpolate(flat) ay: vec3<f32>,
    @location(12) @interpolate(flat) az: vec3<f32>,
};

@vertex
fn vs_main(v: VIn) -> VOut {
    let model = mat4x4<f32>(v.m0, v.m1, v.m2, v.m3);
    let nmat = mat3x3<f32>(v.n0.xyz, v.n1.xyz, v.n2.xyz);
    let world = model * vec4<f32>(v.pos, 1.0);
    var o: VOut;
    o.clip = g.view_proj * world;
    o.world = world.xyz;
    o.normal = nmat * v.nrm;
    o.base = v.base;
    o.emission = v.emission;
    o.mat = v.mat;
    o.clip_a = v.clip_a;
    o.clip_b = v.clip_b;
    o.clip_c = v.clip_c;
    o.coord = v.coord;
    let size = max(vec3<f32>(length(v.m0.xyz), length(v.m1.xyz), length(v.m2.xyz)), vec3<f32>(1e-9));
    o.local = v.pos * size;
    o.ax = v.m0.xyz / size.x;
    o.ay = v.m1.xyz / size.y;
    o.az = v.m2.xyz / size.z;
    return o;
}

fn env_uv(d: vec3<f32>) -> vec2<f32> {
    let phi = atan2(d.y, d.x) - g.params.z;
    return vec2<f32>(fract(phi / TAU), acos(clamp(d.z, -1.0, 1.0)) / PI);
}

fn env(d: vec3<f32>, lod: f32) -> vec3<f32> {
    return textureSampleLevel(env_tex, env_samp, env_uv(d), lod).rgb * g.params.y;
}

// Environment seen in a surface of perceptual roughness `rough`, along the mirror direction `r`.
// The GGX lobe (α = rough²) spreads the reflection over about α radians on each side: seven taps
// of the mip level of that size cover it, which also hides the blocks of the box-filtered mips.
fn env_glossy(r: vec3<f32>, rough: f32) -> vec3<f32> {
    let top = g.params.w;
    let alpha = rough * rough;
    // Level 0 has 2^(top - 1) rows over half a turn.
    let lod = clamp(log2(alpha * exp2(top - 1.0) / PI), 0.0, max(top - 3.0, 0.0));
    if (lod <= 0.0) {
        return env(r, 0.0);
    }
    let up = select(vec3<f32>(0.0, 0.0, 1.0), vec3<f32>(1.0, 0.0, 0.0), abs(r.z) > 0.9);
    let t = normalize(cross(up, r));
    let b = cross(r, t);
    var sum = 0.25 * env(r, lod);
    for (var k = 0; k < 6; k++) {
        let a = f32(k) * TAU / 6.0;
        sum += 0.125 * env(normalize(r + alpha * (cos(a) * t + sin(a) * b)), lod);
    }
    return sum;
}

// Split-sum environment BRDF, analytic fit of B. Karis, "Physically based shading on mobile"
// (Unreal Engine blog, 2014).
fn env_brdf(rough: f32, nv: f32) -> vec2<f32> {
    let c0 = vec4<f32>(-1.0, -0.0275, -0.572, 0.022);
    let c1 = vec4<f32>(1.0, 0.0425, 1.04, -0.04);
    let r = rough * c0 + c1;
    let a004 = min(r.x * r.x, exp2(-9.28 * nv)) * r.x + r.y;
    return vec2<f32>(-1.04, 1.04) * a004 + r.zw;
}

// Light of a face received by a matt surface, over π: vector irradiance of the polygon of its outline
// (J. H. Lambert, 1760; D. R. Baum et al., SIGGRAPH 1989), the horizon treated as that of a sphere of the
// same form factor (S. Hill, E. Heitz, "Real-time area lighting: a journey from research to
// production", SIGGRAPH 2016 course).
fn light_diffuse(L: AreaLight, p: vec3<f32>, n: vec3<f32>) -> f32 {
    let round = L.centre.w > 0.5;
    let sides = select(4u, 10u, round);
    // The faded edge narrows the outline by its half.
    let s = 1.0 - 0.5 * L.radiance.w;
    var f = vec3<f32>(0.0);
    var a = vec3<f32>(0.0);
    for (var k = 0u; k <= sides; k += 1u) {
        let w = TAU * (f32(k) + 0.5) / f32(sides);
        // Corners of the square; a polygon of the area of the disc (1.034: 10 sides).
        let q = select(1.41421356, 1.034, round) * vec2<f32>(cos(w), sin(w)) * s;
        let b = normalize(L.centre.xyz + L.right.xyz * (q.x * L.right.w) + L.up.xyz * (q.y * L.up.w) - p);
        if (k > 0u) {
            let c = cross(a, b);
            let l = length(c);
            // Angle over its sine, 1 for small sides.
            f += c * select(1.0, atan2(l, dot(a, b)) / l, l > 1e-5);
        }
        a = b;
    }
    f /= TAU;
    // The outline turns either way around: towards the light.
    f *= sign(dot(f, L.centre.xyz - p));
    let l = length(f);
    return max((l * l + dot(f, n)) / (l + 1.0), 0.0);
}

// Share of a Gaussian of deviation `sd` centred on `x` within ±h (logistic fit of the normal law).
fn gauss_span(x: f32, h: f32, sd: f32) -> f32 {
    let k = 1.702 / sd;
    return 1.0 / (1.0 + exp(clamp(-k * (h - x), -60.0, 60.0))) - 1.0 / (1.0 + exp(clamp(k * (h + x), -60.0, 60.0)));
}

// Share of the lobe around the mirror direction `r` that meets the face: the lobe is a Gaussian spot
// on the plane of the light, which keeps the shape of the highlight.
fn light_glossy(L: AreaLight, p: vec3<f32>, r: vec3<f32>, rough: f32) -> f32 {
    let c = max(-dot(r, L.fwd.xyz), 0.0);
    let t = dot(p - L.centre.xyz, L.fwd.xyz) / max(c, 1e-3);
    if (c <= 0.0 || t <= 0.0) {
        return 0.0;
    }
    let q = p + r * t - L.centre.xyz;
    let half = vec2<f32>(L.right.w, L.up.w);
    let x = vec2<f32>(dot(q, L.right.xyz), dot(q, L.up.xyz)) / half;
    let soft = L.radiance.w;
    let edge = 1.0 - 0.5 * soft;
    let spread = max(rough * rough, 0.002) * t / sqrt(max(c, 0.05)) / half;
    let sd = sqrt(spread * spread + 0.05 * soft * soft + 1e-6);
    if (L.centre.w < 0.5) {
        return gauss_span(x.x, edge, sd.x) * gauss_span(x.y, edge, sd.y);
    }
    let s = sqrt(sd.x * sd.y);
    let d = length(x);
    // Wide faces: a blurred edge; small ones: the spot itself.
    let wide = gauss_span(d, edge, s);
    let small = exp(-0.5 * d * d / (s * s)) * (1.0 - exp(-0.5 * edge * edge / (s * s)));
    return mix(small, wide, smoothstep(0.8, 2.0, edge / s));
}

@fragment
fn fs_main(i: VOut, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {
    let flags = u32(i.mat.z + 0.5);
    // Size of the pixel on the surface (before any discard).
    // One sample per pixel here: finer details would sparkle.
    let px = length(fwidth(i.world));
    if (i.clip_c.y > 0.5) {
        let rel = i.world - i.clip_a.xyz;
        let z = dot(rel, i.clip_b.xyz);
        let radial = length(rel - i.clip_b.xyz * z);
        if (radial > i.clip_a.w || z < i.clip_b.w || z > i.clip_c.x) {
            discard;
        }
    }
    let cut = (flags & 1u) != 0u && g.params.x > 0.5;
    if (cut && dot(g.plane.xyz, i.world) + g.plane.w > 0.0) {
        discard;
    }
    var n = normalize(i.normal);
    let v = normalize(g.camera.xyz - i.world);
    var base = i.base.rgb;
    var emission = i.emission.rgb;
    var glow = vec3<f32>(0.0);
    if (i.clip_c.w > 0.5) {
        let x = clamp(i.coord - 0.5, 0.0, i.clip_c.w - 1.0);
        let a = u32(i.clip_c.z + 0.5) + u32(x);
        let b = min(a + 1u, u32(i.clip_c.z + i.clip_c.w - 0.5));
        base = mix(cells[a].base.rgb, cells[b].base.rgb, fract(x));
        emission = mix(cells[a].emission.rgb, cells[b].emission.rgb, fract(x));
        glow = mix(cells[a].glow.rgb, cells[b].glow.rgb, fract(x));
    }
    var metallic = i.mat.x;
    var rough = i.mat.y;
    if (!front) {
        if (cut) {
            // Cut face of a solid: flat, facing the removed half, hatched at 45° on screen.
            n = normalize(g.plane.xyz);
            if ((flags & 16u) == 0u) {
                let h = fract((i.clip.x + i.clip.y) / (10.0 * GAS.d.z));
                // A port cast in a head is cut like its casting, whatever colours its surface.
                base = mix(vec3<f32>(0.78, 0.79, 0.81), select(base, vec3<f32>(0.913, 0.922, 0.924), (flags & 8u) != 0u), 0.4);
                if (h < 0.14) {
                    base = base * (1.0 - GAS.d.y);
                }
            }
            // A painted casting is bare metal inside (7: wrinkle paint).
            let metal = (metallic > 0.5 || ((flags >> 8u) & 15u) == 7u) && (flags & 16u) == 0u && GAS.d.w > 0.0;
            metallic = 0.0;
            rough = select(0.9, 0.35, (flags & 16u) != 0u);
            if (metal) {
                let d = cut_detail(i.world, n, px, GAS.d.w);
                base = clamp(base * d.tint, vec3<f32>(0.0), vec3<f32>(1.0));
                metallic = 0.5;
                rough = clamp(0.40 + d.rough, 0.04, 1.0);
                n = normalize(n - d.grad);
            }
            emission = vec3<f32>(0.0);
        } else {
            n = -n;
        }
    }
    let finish = (flags >> 8u) & 15u;
    // Neither clear parts nor cut faces.
    if (finish != 0u && GAS.d.w > 0.0 && (flags & 4u) == 0u && (front || !cut)) {
        let d = surface_detail(finish, i.local, px, GAS.d.w);
        base = clamp(base * d.tint, vec3<f32>(0.0), vec3<f32>(1.0));
        rough = clamp(rough + d.rough, 0.04, 1.0);
        var bump = i.ax * d.grad.x + i.ay * d.grad.y + i.az * d.grad.z;
        bump -= n * dot(n, bump);
        n = normalize(n - bump);
    }
    let nv = max(dot(n, v), 1e-4);
    let f0 = mix(vec3<f32>(0.04), base, metallic);
    let r = reflect(-v, n);
    let top = g.params.w;
    let ab = env_brdf(rough, nv);
    let spec = env_glossy(r, rough) * (f0 * ab.x + ab.y);
    // Diffuse light: the environment blurred to about 64 × 32 texels keeps the direction of the
    // main lights (an approximation of the cosine-weighted irradiance).
    let diff = base * (1.0 - metallic) * env(n, max(top - 4.0, 0.0));
    var color = diff + spec + emission;
    // The lights, without shadows.
    for (var k = 0u; k < u32(g.viewport.w + 0.5); k += 1u) {
        let L = g.lights[k];
        if (dot(i.world - L.centre.xyz, L.fwd.xyz) > 0.0) {
            color += L.radiance.rgb * (base * (1.0 - metallic) * light_diffuse(L, i.world, n) + (f0 * ab.x + ab.y) * light_glossy(L, i.world, r, rough));
        }
    }
    // Arcs of the plugs, on what stands in their chamber: no shadows here, so no farther.
    if (GAS.a.z > 0.5) {
        for (var k = 0u; k < u32(GAS.c.y); k += 1u) {
            let c = GAS.cyl[k];
            if (c.spark.x <= 0.0 || c.plugs[3].w > 0.5) {
                continue;
            }
            let p = cyl_local(c, i.world, 1.0);
            if (length(p.xy) > c.dims.x + 0.0015 || p.z < crown_z(c, length(p.xy)) - 0.0015 || p.z > roof_z(c, p.xy) + 0.004) {
                continue;
            }
            let nl = cyl_local(c, n, 0.0);
            let vl = cyl_local(c, v, 0.0);
            for (var j = 0u; j < min(u32(c.state.w), 4u); j += 1u) {
                let to = c.plugs[j].xyz - p;
                let d2 = dot(to, to);
                let l = to / sqrt(max(d2, 1e-12));
                let cosl = max(dot(nl, l), 0.0);
                let h = normalize(l + vl);
                let nh = max(dot(nl, h), 0.0);
                // GGX lobe, no narrower than a small source looks from here.
                let a = max(rough * rough, 0.06);
                let q = nh * nh * (a * a - 1.0) + 1.0;
                let lobe = a * a / (PI * q * q) / (4.0 * max(mix(1.0, nv, 0.5), 0.2));
                let light = spark_colour(c) * (c.spark.x * GAS.b.w * SPARK_POWER * PI / (d2 + SPARK_SIZE2));
                color += light * cosl * (base * (1.0 - metallic) / PI + f0 * min(lobe, 4.0));
            }
        }
    }
    if ((flags & 8u) != 0u && front) {
        // Inside of a duct, through its gas. Axis of the tube: the direction along the surface in
        // which the cell coordinate grows.
        let dx = dpdx(i.world);
        let dy = dpdy(i.world);
        let gn = cross(dx, dy);
        let grad = cross(dy, gn) * dpdx(i.coord) + cross(gn, dx) * dpdy(i.coord);
        let ax = select(vec3<f32>(0.0), normalize(grad), dot(grad, grad) > 1e-20);
        let r = mix(i.clip_a.x, i.clip_a.y, clamp(i.coord / max(i.clip_a.z, 1.0), 0.0, 1.0));
        var reach = length(g.camera.xyz - i.world);
        if (cut) {
            // Up to the section plane.
            let vn = dot(g.plane.xyz, v);
            if (vn > 1e-5) {
                reach = min(reach, -(dot(g.plane.xyz, i.world) + g.plane.w) / vn);
            }
        }
        color += duct_film(glow, n, v, ax, r, reach, i.world);
    }
    var alpha = i.base.a;
    if ((flags & 4u) != 0u) {
        // Ghost housing: rim-lit, nearly clear face-on.
        alpha = clamp(i.base.a + g.viewport.z * pow(1.0 - nv, 3.0), 0.0, 0.95);
    }
    return vec4<f32>(color, alpha);
}

// Depth of the section plane along the view ray, for the pixels of a cut face.
@fragment
fn fs_cap(i: BgOut) -> @builtin(frag_depth) f32 {
    let p = g.inv_view_proj * vec4<f32>(i.ndc, 1.0, 1.0);
    let d = normalize(p.xyz / p.w - g.camera.xyz);
    let dn = dot(g.plane.xyz, d);
    let t = -(dot(g.plane.xyz, g.camera.xyz) + g.plane.w) / select(dn, 1e-6, abs(dn) < 1e-6);
    let c = g.view_proj * vec4<f32>(g.camera.xyz + d * max(t, 0.0), 1.0);
    return clamp(c.z / c.w, 0.0, 1.0);
}

// Background: the environment seen through the camera.
struct BgOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) ndc: vec2<f32>,
};

@vertex
fn vs_background(@builtin(vertex_index) k: u32) -> BgOut {
    let uv = vec2<f32>(f32((k << 1u) & 2u), f32(k & 2u));
    var o: BgOut;
    o.ndc = uv * 2.0 - 1.0;
    o.pos = vec4<f32>(o.ndc, 0.0, 1.0);
    return o;
}

@fragment
fn fs_background(i: BgOut) -> @location(0) vec4<f32> {
    let p = g.inv_view_proj * vec4<f32>(i.ndc, 1.0, 1.0);
    let d = normalize(p.xyz / p.w - g.camera.xyz);
    var lights = vec3<f32>(0.0);
    for (var k = 0u; k < u32(g.viewport.w + 0.5); k += 1u) {
        if (g.lights[k].fwd.w > 0.5) {
            lights += light_hit(g.lights[k], g.camera.xyz, d).rgb;
        }
    }
    if (g.bg0.w > 0.5) {
        return vec4<f32>(backdrop(d, i.ndc, g.bg0, g.bg1, g.bg2) + lights, 1.0);
    }
    return vec4<f32>(env(d, g.bg1.w * max(g.params.w - 3.0, 0.0)) + lights, 1.0);
}

// Gas of a cylinder: the box around the bore, from the crown to the roof.
struct GasOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) @interpolate(flat) k: u32,
};

@vertex
fn vs_gas(@builtin(vertex_index) v: u32, @builtin(instance_index) k: u32) -> GasOut {
    // Two triangles per face, counter-clockwise from outside.
    let face = v / 6u;
    let c = array<vec2<f32>, 6>(vec2<f32>(0.0, 0.0), vec2<f32>(1.0, 0.0), vec2<f32>(1.0, 1.0), vec2<f32>(0.0, 0.0), vec2<f32>(1.0, 1.0), vec2<f32>(0.0, 1.0))[v % 6u];
    let ax = face % 3u;
    let far = f32(face / 3u);
    var q = vec3<f32>(c.x, c.y, far);
    if (far < 0.5) {
        q = vec3<f32>(c.y, c.x, far);
    }
    if (ax == 1u) {
        q = q.zxy;
    } else if (ax == 2u) {
        q = q.yzx;
    }
    let cy = GAS.cyl[k];
    let r = cy.dims.x;
    let local = vec3<f32>(mix(-r, r, q.x), mix(-r, r, q.y), mix(cy.dims.y, cy.dims.z + 1e-3, q.z));
    // Rows of a rigid transform (possibly mirrored): the inverse is the transpose.
    let d = local - vec3<f32>(cy.w0.w, cy.w1.w, cy.w2.w);
    let world = cy.w0.xyz * d.x + cy.w1.xyz * d.y + cy.w2.xyz * d.z;
    var o: GasOut;
    o.pos = g.view_proj * vec4<f32>(world, 1.0);
    o.world = world;
    o.k = k;
    return o;
}

struct GasPixel {
    @location(0) color: vec4<f32>,
    @builtin(frag_depth) depth: f32,
};

@fragment
fn fs_gas(i: GasOut) -> GasPixel {
    var o: GasPixel;
    let rd = normalize(i.world - g.camera.xyz);
    let c = GAS.cyl[i.k];
    var span = cyl_span(c, cyl_local(c, g.camera.xyz, 1.0), cyl_local(c, rd, 0.0));
    span.x = max(span.x, 0.0);
    if (GAS.d.x > 0.5 && g.params.x > 0.5) {
        span = clip_plane(g.camera.xyz, rd, g.plane, span);
    }
    if (span.y <= span.x) {
        discard;
    }
    // Interleaved gradient noise (J. Jimenez, SIGGRAPH 2014) hides the steps.
    let j = fract(52.9829189 * fract(dot(i.pos.xy, vec2<f32>(0.06711056, 0.00583715))));
    let m = cyl_march(i.k, g.camera.xyz, rd, span, j);
    o.color = vec4<f32>(m.e + spark_halo(i.k, g.camera.xyz, rd, span), 1.0 - m.t);
    let p = g.view_proj * vec4<f32>(g.camera.xyz + rd * (span.x + 2e-4), 1.0);
    o.depth = clamp(p.z / p.w, 0.0, 1.0);
    return o;
}
