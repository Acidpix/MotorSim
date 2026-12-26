// X-ray blueprint: nearest surface of the solid parts and of the clear housings, then ink from both.

struct View {
    // World to clip space (orthographic).
    clip: mat4x4<f32>,
    // Rows of the rotation world to view (x right, y up, z towards the viewer).
    right: vec4<f32>,
    up: vec4<f32>,
    // w: depth of a jump that draws a line, in clip space.
    back: vec4<f32>,
    // Samples per pixel side.
    samples: vec4<u32>,
}

@group(0) @binding(0) var<uniform> view: View;

struct Varying {
    @builtin(position) position: vec4<f32>,
    @location(0) normal: vec3<f32>,
    @location(1) @interpolate(flat) id: u32,
}

@vertex
fn vs_part(@location(0) p: vec3<f32>, @location(1) n: vec4<f32>, @location(2) c0: vec4<f32>, @location(3) c1: vec4<f32>, @location(4) c2: vec4<f32>, @location(5) c3: vec4<f32>, @builtin(instance_index) i: u32) -> Varying {
    let m = mat4x4<f32>(c0, c1, c2, c3);
    // Inverse transpose up to a factor: cofactors of the columns.
    let w = cross(c1.xyz, c2.xyz) * n.x + cross(c2.xyz, c0.xyz) * n.y + cross(c0.xyz, c1.xyz) * n.z;
    let v = normalize(vec3<f32>(dot(view.right.xyz, w), dot(view.up.xyz, w), dot(view.back.xyz, w)) + vec3<f32>(0.0, 0.0, 1e-20));
    var out: Varying;
    out.position = view.clip * m * vec4<f32>(p, 1.0);
    // Facing the viewer, whichever side is seen.
    out.normal = select(v, -v, v.z < 0.0);
    out.id = i + 1u;
    return out;
}

@fragment
fn fs_part(v: Varying) -> @location(0) vec4<f32> {
    return vec4<f32>(v.normal, f32(v.id));
}

@group(0) @binding(1) var solid: texture_2d<f32>;
@group(0) @binding(2) var solid_depth: texture_depth_2d;
@group(0) @binding(3) var clear: texture_2d<f32>;
@group(0) @binding(4) var clear_depth: texture_depth_2d;

@vertex
fn vs_screen(@builtin(vertex_index) i: u32) -> @builtin(position) vec4<f32> {
    return vec4<f32>(f32(i & 1u) * 4.0 - 1.0, f32(i >> 1u) * 4.0 - 1.0, 0.0, 1.0);
}

fn line(a: vec4<f32>, b: vec4<f32>, za: f32, zb: f32) -> bool {
    return a.w != b.w || (a.w != 0.0 && (abs(za - zb) > view.back.w || dot(a.xyz, b.xyz) < 0.72));
}

const AROUND = array<vec2<i32>, 4>(vec2<i32>(1, 0), vec2<i32>(-1, 0), vec2<i32>(0, 1), vec2<i32>(0, -1));

fn ink(p: vec2<i32>, size: vec2<i32>) -> f32 {
    let light = normalize(vec3<f32>(-0.45, 0.75, 0.5));
    let s = textureLoad(solid, p, 0);
    let c = textureLoad(clear, p, 0);
    let zs = textureLoad(solid_depth, p, 0);
    let zc = textureLoad(clear_depth, p, 0);
    var around = AROUND;
    var solid_line = false;
    var clear_line = false;
    for (var k = 0; k < 4; k++) {
        let q = clamp(p + around[k], vec2<i32>(0), size - 1);
        solid_line = solid_line || line(s, textureLoad(solid, q, 0), zs, textureLoad(solid_depth, q, 0));
        clear_line = clear_line || line(c, textureLoad(clear, q, 0), zc, textureLoad(clear_depth, q, 0));
    }
    var a = 0.0;
    if s.w != 0.0 {
        a = 0.16 + 0.42 * max(dot(normalize(s.xyz), light), 0.0);
    }
    if solid_line {
        a = max(a, 0.8);
    }
    if c.w != 0.0 {
        a += (1.0 - a) * (0.07 + 0.10 * max(dot(normalize(c.xyz), light), 0.0));
    }
    return select(a, 1.0, clear_line);
}

@fragment
fn fs_ink(@builtin(position) position: vec4<f32>) -> @location(0) vec4<f32> {
    let size = vec2<i32>(textureDimensions(solid));
    let n = i32(view.samples.x);
    let corner = vec2<i32>(position.xy) * n;
    var sum = 0.0;
    for (var y = 0; y < n; y++) {
        for (var x = 0; x < n; x++) {
            sum += ink(corner + vec2<i32>(x, y), size);
        }
    }
    return vec4<f32>(sum / f32(n * n));
}
