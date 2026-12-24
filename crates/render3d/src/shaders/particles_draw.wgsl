struct View {
    view_proj: mat4x4<f32>,
    // position; section plane; plane active, exposure scale, height of the image in pixels, unused;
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
    if (p.color.a <= 0.0 || V.opts.x > 0.5 && dot(V.plane.xyz, p.pos.xyz) + V.plane.w > 0.0) {
        o.pos = vec4<f32>(0.0, 0.0, 2.0, 1.0);
    }
    return o;
}

fn shade(i: Out) -> vec4<f32> {
    let r2 = dot(i.uv, i.uv);
    let f = clamp(1.0 - r2, 0.0, 1.0);
    return vec4<f32>(i.color.rgb * i.color.a * f, i.color.a * f);
}

@fragment
fn fs(i: Out) -> @location(0) vec4<f32> {
    return shade(i);
}
