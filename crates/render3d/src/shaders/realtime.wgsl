// Real-time entry of the path tracer: a few samples through the same jittered point of every
// pixel, with the guides a temporal reconstruction needs (first opaque surface seen).

struct Rt {
    // previous camera
    pos: vec4<f32>,
    right: vec4<f32>,
    up: vec4<f32>,
    fwd: vec4<f32>,
    // jitter in pixels, samples per pixel, exposure scale
    a: vec4<f32>,
    // previous tan(vfov / 2), previous aspect, largest sample in exposed units, unused
    b: vec4<f32>,
};

struct Motion {
    // world now → world before, rows
    r0: vec4<f32>,
    r1: vec4<f32>,
    r2: vec4<f32>,
};

@group(1) @binding(0) var<uniform> R: Rt;
@group(1) @binding(1) var<storage, read> motion: array<Motion>;
@group(1) @binding(2) var g_diffuse: texture_storage_2d<rgba16float, write>;
@group(1) @binding(3) var g_specular: texture_storage_2d<rgba16float, write>;
@group(1) @binding(4) var g_normal: texture_storage_2d<rgba16float, write>;
@group(1) @binding(5) var g_depth: texture_storage_2d<r32float, write>;
@group(1) @binding(6) var g_motion: texture_storage_2d<rg32float, write>;
@group(1) @binding(7) var g_hit: texture_storage_2d<r32float, write>;

// Pixel coordinates (from the top left) of the world direction or offset `d` seen by a camera.
fn to_pixel(d: vec3<f32>, right: vec3<f32>, up: vec3<f32>, fwd: vec3<f32>, th: f32, aspect: f32) -> vec2<f32> {
    let z = max(dot(d, fwd), 1e-6);
    let n = vec2<f32>(dot(d, right) / (z * th * aspect), dot(d, up) / (z * th));
    return vec2<f32>((0.5 + 0.5 * n.x) * f32(P.info.x), (0.5 - 0.5 * n.y) * f32(P.info.y));
}

@compute @workgroup_size(8, 8, 1)
fn realtime(@builtin(global_invocation_id) gid: vec3<u32>) {
    if (gid.x >= P.info.x || gid.y >= P.info.y) {
        return;
    }
    let px = vec2<i32>(gid.xy);
    rng = pcg((gid.y * P.info.x + gid.x) ^ pcg(P.info.z * 0x9E3779B9u + 0x632BE5ABu));
    let jx = (f32(gid.x) + 0.5 + R.a.x) / f32(P.info.x) * 2.0 - 1.0;
    let jy = 1.0 - (f32(gid.y) + 0.5 + R.a.y) / f32(P.info.y) * 2.0;
    let rd = normalize(P.cam_fwd.xyz + P.cam_right.xyz * (jx * P.lens.z * P.lens.w) + P.cam_up.xyz * (jy * P.lens.z));
    let ro = P.cam_pos.xyz;
    guide_on = true;
    guide.found = false;
    var sum = vec3<f32>(0.0);
    let n = max(u32(R.a.z), 1u);
    for (var k = 0u; k < n; k += 1u) {
        var c = path(ro, rd, vec2<f32>(jx, jy), 0u) * R.a.w;
        // A few very bright paths would flicker for many images: bounded, at the price of a
        // little energy (the accumulating renderer has no such bound).
        let l = lum(c);
        c *= min(1.0, R.b.z / max(l, 1e-6));
        sum += c;
        guide_on = false;
    }
    textureStore(out_tex, px, vec4<f32>(sum / f32(n), 1.0));
    let th = P.lens.z;
    if (!guide.found) {
        // A light seen by the camera moves with the world, whatever the background does.
        var seen = -1.0;
        for (var k = 0u; k < u32(P.envp.w); k += 1u) {
            if (P.lights[k].fwd.w > 0.5) {
                seen = max(seen, light_hit(P.lights[k], ro, rd).w);
            }
        }
        textureStore(g_diffuse, px, vec4<f32>(0.5, 0.5, 0.5, 1.0));
        textureStore(g_specular, px, vec4<f32>(0.0));
        textureStore(g_normal, px, vec4<f32>(0.0));
        textureStore(g_depth, px, vec4<f32>(1000.0, 0.0, 0.0, 0.0));
        textureStore(g_hit, px, vec4<f32>(65504.0, 0.0, 0.0, 0.0));
        let now = to_pixel(rd, P.cam_right.xyz, P.cam_up.xyz, P.cam_fwd.xyz, th, P.lens.w);
        let was = to_pixel(select(rd, ro + rd * seen - R.pos.xyz, seen > 0.0), R.right.xyz, R.up.xyz, R.fwd.xyz, R.b.x, R.b.y);
        // A background tied to the screen does not move.
        let still = P.bg0.w > 0.5 && !(P.bg0.w > 1.5 && P.bg0.w < 2.5);
        textureStore(g_motion, px, vec4<f32>(select(was - now, vec2<f32>(0.0), still && seen <= 0.0), 0.0, 0.0));
        return;
    }
    let s = guide.s;
    let nv = max(dot(guide.n, -rd), 1e-3);
    // Mean specular reflectance: split-sum fit of B. Karis (2014), as in the raster view.
    let c0 = vec4<f32>(-1.0, -0.0275, -0.572, 0.022);
    let c1 = vec4<f32>(1.0, 0.0425, 1.04, -0.04);
    let q = s.rough * c0 + c1;
    let a004 = min(q.x * q.x, exp2(-9.28 * nv)) * q.x + q.y;
    let ab = vec2<f32>(-1.04, 1.04) * a004 + q.zw;
    let f0 = mix(vec3<f32>(0.04), s.base, s.metallic);
    textureStore(g_diffuse, px, vec4<f32>(s.base * (1.0 - s.metallic), 1.0));
    textureStore(g_specular, px, vec4<f32>(clamp(f0 * ab.x + ab.y, vec3<f32>(0.0), vec3<f32>(1.0)), 1.0));
    textureStore(g_normal, px, vec4<f32>(guide.n, s.rough));
    textureStore(g_depth, px, vec4<f32>(dot(guide.p - ro, P.cam_fwd.xyz), 0.0, 0.0, 0.0));
    // Distance seen in the mirror direction, without noise.
    let m = trace(guide.p + guide.n * 1e-4, reflect(rd, guide.n), INF, 0u, false);
    var seen = select(65504.0, m.t, m.inst != NONE);
    for (var k = 0u; k < u32(P.envp.w); k += 1u) {
        let t = light_hit(P.lights[k], guide.p + guide.n * 1e-4, reflect(rd, guide.n)).w;
        if (t > 0.0) {
            seen = min(seen, t);
        }
    }
    textureStore(g_hit, px, vec4<f32>(seen, 0.0, 0.0, 0.0));
    let M = motion[guide.inst];
    var old = vec3<f32>(dot(M.r0.xyz, guide.p) + M.r0.w, dot(M.r1.xyz, guide.p) + M.r1.w, dot(M.r2.xyz, guide.p) + M.r2.w);
    if (guide.cap) {
        // A cut face is where the plane is, whatever turns behind it.
        old = guide.p;
    }
    let now = to_pixel(guide.p - ro, P.cam_right.xyz, P.cam_up.xyz, P.cam_fwd.xyz, th, P.lens.w);
    let was = to_pixel(old - R.pos.xyz, R.right.xyz, R.up.xyz, R.fwd.xyz, R.b.x, R.b.y);
    textureStore(g_motion, px, vec4<f32>(was - now, 0.0, 0.0));
}
