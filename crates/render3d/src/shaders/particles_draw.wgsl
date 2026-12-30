struct View {
    view_proj: mat4x4<f32>,
    // position; section plane; plane (0 none, 1 it removes the particles, 2 they stay), exposure scale, height of the
    // image in pixels, unused;
    // view axis
    camera: vec4<f32>,
    plane: vec4<f32>,
    opts: vec4<f32>,
    fwd: vec4<f32>,
};

@group(0) @binding(0) var<uniform> F: Flow;
@group(0) @binding(1) var<storage, read> parts: array<Particle>;
@group(0) @binding(2) var<uniform> V: View;

struct Out {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) @interpolate(flat) color: vec4<f32>,
    @location(2) world: vec3<f32>,
};

@vertex
fn vs(@builtin(vertex_index) v: u32, @builtin(instance_index) i: u32) -> Out {
    let p = parts[i];
    let c = array<vec2<f32>, 6>(vec2<f32>(-1.0, -1.0), vec2<f32>(1.0, -1.0), vec2<f32>(1.0, 1.0), vec2<f32>(-1.0, -1.0), vec2<f32>(1.0, 1.0), vec2<f32>(-1.0, 1.0))[v];
    var o: Out;
    o.uv = c;
    // Fades in and out over its life.
    let age = clamp(p.vel.w / max(F.b.z, 1e-9) * 8.0, 0.0, 1.0);
    var trail = p.vel.xyz * F.d.x;
    let l = length(trail);
    trail *= min(1.0, F.d.y / max(l, 1e-9));
    let view = normalize(V.camera.xyz - p.pos.xyz);
    var along = trail;
    if (dot(trail, trail) < 1e-12) {
        along = cross(view, vec3<f32>(0.0, 0.0, 1.0)) * 1e-6;
    }
    let side = normalize(cross(along, view) + vec3<f32>(1e-9, 0.0, 0.0));
    let dir = normalize(along);
    let size = F.b.w;
    let half = 0.5 * length(trail) + size;
    let w = p.pos.xyz + dir * c.x * half + side * c.y * size;
    o.world = w;
    o.pos = V.view_proj * vec4<f32>(w, 1.0);
    // The same matter spread over a longer trail is fainter.
    let k = sqrt(size / half) * age;
    o.color = vec4<f32>(p.color.rgb * k, p.color.a * k);
    if (p.color.a <= 0.0 || V.opts.x > 0.5 && V.opts.x < 1.5 && dot(V.plane.xyz, p.pos.xyz) + V.plane.w > 0.0) {
        o.pos = vec4<f32>(0.0, 0.0, 2.0, 1.0);
    }
    return o;
}

fn shade(i: Out) -> vec4<f32> {
    let r2 = dot(i.uv, i.uv);
    let f = clamp(1.0 - r2, 0.0, 1.0);
    return vec4<f32>(i.color.rgb * i.color.a * f, i.color.a * f);
}

// ---- Lit beads ----

struct BeadOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) @interpolate(flat) color: vec3<f32>,
    @location(2) world: vec3<f32>,
    @location(3) @interpolate(flat) dir: vec3<f32>,
    @location(4) @interpolate(flat) side: vec3<f32>,
    // Radius over half length.
    @location(5) @interpolate(flat) round: f32,
    // Share of the pixels that it covers, for one smaller than a pixel; its own random number.
    @location(6) @interpolate(flat) cover: vec2<f32>,
};

@vertex
fn vs_bead(@builtin(vertex_index) v: u32, @builtin(instance_index) i: u32) -> BeadOut {
    let p = parts[i];
    let c = array<vec2<f32>, 6>(vec2<f32>(-1.0, -1.0), vec2<f32>(1.0, -1.0), vec2<f32>(1.0, 1.0), vec2<f32>(-1.0, -1.0), vec2<f32>(1.0, 1.0), vec2<f32>(-1.0, 1.0))[v];
    var o: BeadOut;
    let life = clamp(p.vel.w / max(F.b.z, 1e-9), 0.0, 1.0);
    let own = f32(pcg(i * 747796405u + 11u) >> 8u) * (1.0 / 16777216.0);
    // It grows and shrinks instead of blinking; a droplet wastes away as it evaporates.
    let drop = f32(i) >= F.a.z;
    var size = F.b.w * clamp(p.color.a, 0.0, 1.0) * select((0.65 + 0.7 * own) * min(8.0 * life, 1.0), 0.95 * sqrt(life), drop);
    let ahead = dot(V.plane.xyz, p.pos.xyz) + V.plane.w;
    if (V.opts.x > 0.5 && V.opts.x < 1.5) {
        size *= 1.0 - smoothstep(-0.0005, 0.0025, ahead);
    }
    let view = normalize(V.camera.xyz - p.pos.xyz);
    // Drawn out along its way, as by a shutter.
    var along = p.vel.xyz * F.d.x;
    along -= view * dot(view, along);
    let l = length(along);
    // Never thinner than a pixel and a half, or it would come and go between the samples: it covers less of it instead.
    let up = vec3<f32>(V.view_proj[0].y, V.view_proj[1].y, V.view_proj[2].y);
    let pixel = 2.0 * (V.view_proj * vec4<f32>(p.pos.xyz, 1.0)).w / (V.opts.z * length(up));
    let gone = size < 0.03 * F.b.w;
    let thin = min(size / max(0.75 * pixel, 1e-9), 1.0);
    size = max(size, 0.75 * pixel);
    o.cover = vec2<f32>(thin * thin, own);
    // The most: twice as long as wide.
    let long = min(l, 2.0 * size);
    let other = normalize(cross(view, select(vec3<f32>(0.0, 0.0, 1.0), vec3<f32>(1.0, 0.0, 0.0), abs(view.z) > 0.9)));
    let dir = select(other, along / max(l, 1e-12), l > 1e-7);
    let side = cross(view, dir);
    let half = size + 0.5 * long;
    o.uv = c;
    o.dir = dir;
    o.side = side;
    o.round = size / max(half, 1e-9);
    o.world = p.pos.xyz + dir * c.x * half + side * c.y * size;
    o.pos = V.view_proj * vec4<f32>(o.world, 1.0);
    // The flow dims away from the section, for its depth to be read.
    o.color = p.color.rgb * select(1.0, 0.45 + 0.55 * exp(min(ahead, 0.0) / 0.03), V.opts.x > 0.5);
    if (gone) {
        o.pos = vec4<f32>(0.0, 0.0, 2.0, 1.0);
    }
    return o;
}

// A key light over the shoulder of the camera, a rim, a highlight, and a light of its own [S].
fn lit(i: BeadOut) -> vec3<f32> {
    let view = normalize(V.camera.xyz - i.world);
    let up = i.side * i.uv.y + i.dir * i.uv.x * i.round;
    let n = normalize(up + view * sqrt(max(1.0 - dot(i.uv, i.uv), 0.0)));
    let right = normalize(cross(vec3<f32>(0.0, 0.0, 1.0), view) + vec3<f32>(1e-6, 0.0, 0.0));
    let key = normalize(view + 0.7 * cross(view, right) - 0.6 * right);
    let rim = pow(1.0 - max(dot(n, view), 0.0), 3.0);
    let spec = pow(max(dot(n, normalize(key + view)), 0.0), 48.0);
    return i.color * (0.30 + 0.95 * max(dot(n, key), 0.0) + 0.35 * rim) + vec3<f32>(0.45 * spec * F.d.z);
}

@fragment
fn fs_bead(i: BeadOut) -> @location(0) vec4<f32> {
    let r = length(i.uv);
    let a = clamp((1.0 - r) / max(fwidth(r), 1e-4) + 0.5, 0.0, 1.0) * i.cover.x;
    if (a <= 0.0) {
        discard;
    }
    return vec4<f32>(lit(i), a);
}

@fragment
fn fs(i: Out) -> @location(0) vec4<f32> {
    return shade(i);
}
