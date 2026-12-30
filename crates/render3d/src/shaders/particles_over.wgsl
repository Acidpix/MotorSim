
// Variant over an image whose depth is in a texture: distance along the view axis, metres.
@group(0) @binding(3) var scene_depth: texture_2d<f32>;

@fragment
fn fs_over(i: Out) -> @location(0) vec4<f32> {
    let z = dot(i.world - V.camera.xyz, V.fwd.xyz);
    if (z > textureLoad(scene_depth, vec2<i32>(i.pos.xy), 0).x) {
        discard;
    }
    let c = shade(i);
    return vec4<f32>(c.rgb * V.opts.y, c.a);
}

struct Covered {
    @location(0) color: vec4<f32>,
    @builtin(sample_mask) mask: u32,
};

// The layer is premultiplied: a sample is covered or not, and the share of them makes the opacity.
@fragment
fn fs_bead_over(i: BeadOut) -> Covered {
    let r = length(i.uv);
    let a = clamp((1.0 - r) / max(fwidth(r), 1e-4) + 0.5, 0.0, 1.0) * i.cover.x;
    let n = u32(a * 4.0 + min(i.cover.y, 0.999));
    let z = dot(i.world - V.camera.xyz, V.fwd.xyz);
    if (n == 0u || z > textureLoad(scene_depth, vec2<i32>(i.pos.xy), 0).x) {
        discard;
    }
    // Not always the same samples first.
    let first = u32(i.cover.y * 4096.0) % 4u;
    let bits = ((1u << min(n, 4u)) - 1u) << first;
    var o: Covered;
    o.color = vec4<f32>(lit(i) * V.opts.y, 1.0);
    o.mask = (bits | (bits >> 4u)) & 15u;
    return o;
}
