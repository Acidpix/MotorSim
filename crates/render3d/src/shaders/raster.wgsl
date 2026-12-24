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
    // x, y: viewport size in pixels
    viewport: vec4<f32>,
    // bottom colour, 1: replaces the environment; top colour, blur of the environment
    bg0: vec4<f32>,
    bg1: vec4<f32>,
};

@group(0) @binding(0) var<uniform> g: Globals;
@group(0) @binding(1) var env_tex: texture_2d<f32>;
@group(0) @binding(2) var env_samp: sampler;

struct Cell {
    base: vec4<f32>,
    emission: vec4<f32>,
};
@group(0) @binding(3) var<storage, read> cells: array<Cell>;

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
    return o;
}

fn env_uv(d: vec3<f32>) -> vec2<f32> {
    let phi = atan2(d.y, d.x) - g.params.z;
    return vec2<f32>(fract(phi / TAU), acos(clamp(d.z, -1.0, 1.0)) / PI);
}

fn env(d: vec3<f32>, lod: f32) -> vec3<f32> {
    return textureSampleLevel(env_tex, env_samp, env_uv(d), lod).rgb * g.params.y;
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

@fragment
fn fs_main(i: VOut, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {
    let flags = u32(i.mat.z + 0.5);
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
    if (i.clip_c.w > 0.5) {
        let x = clamp(i.coord - 0.5, 0.0, i.clip_c.w - 1.0);
        let a = u32(i.clip_c.z + 0.5) + u32(x);
        let b = min(a + 1u, u32(i.clip_c.z + i.clip_c.w - 0.5));
        base = mix(cells[a].base.rgb, cells[b].base.rgb, fract(x));
        emission = mix(cells[a].emission.rgb, cells[b].emission.rgb, fract(x));
    }
    var metallic = i.mat.x;
    var rough = i.mat.y;
    if (!front) {
        if (cut) {
            // Cut face of a solid: flat, facing the removed half, hatched at 45° on screen.
            n = normalize(g.plane.xyz);
            let h = fract((i.clip.x + i.clip.y) / 10.0);
            base = mix(vec3<f32>(0.62, 0.63, 0.65), base, 0.25);
            if (h < 0.14) {
                base = base * 0.45;
            }
            metallic = 0.0;
            rough = 0.9;
            emission = vec3<f32>(0.0);
        } else {
            n = -n;
        }
    }
    let nv = max(dot(n, v), 1e-4);
    let f0 = mix(vec3<f32>(0.04), base, metallic);
    let r = reflect(-v, n);
    let top = g.params.w;
    let ab = env_brdf(rough, nv);
    let spec = env(r, rough * max(top - 2.0, 0.0)) * (f0 * ab.x + ab.y);
    // Diffuse light: the environment blurred to about 64 × 32 texels keeps the direction of the
    // main lights (an approximation of the cosine-weighted irradiance).
    let diff = base * (1.0 - metallic) * env(n, max(top - 4.0, 0.0));
    let color = diff + spec + emission;
    var alpha = i.base.a;
    if ((flags & 4u) != 0u) {
        // Ghost housing: rim-lit, nearly clear face-on.
        alpha = clamp(i.base.a + 0.6 * pow(1.0 - nv, 3.0), 0.0, 0.85);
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
    if (g.bg0.w > 0.5) {
        return vec4<f32>(mix(g.bg0.rgb, g.bg1.rgb, 0.5 * (i.ndc.y + 1.0)), 1.0);
    }
    let p = g.inv_view_proj * vec4<f32>(i.ndc, 1.0, 1.0);
    let d = normalize(p.xyz / p.w - g.camera.xyz);
    return vec4<f32>(env(d, g.bg1.w * max(g.params.w - 3.0, 0.0)), 1.0);
}
