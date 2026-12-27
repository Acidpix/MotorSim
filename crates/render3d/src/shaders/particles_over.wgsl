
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

@fragment
fn fs_bead_over(i: BeadOut) -> @location(0) vec4<f32> {
    let z = dot(i.world - V.camera.xyz, V.fwd.xyz);
    if (dot(i.uv, i.uv) > 1.0 || z > textureLoad(scene_depth, vec2<i32>(i.pos.xy), 0).x) {
        discard;
    }
    return vec4<f32>(lit(i) * V.opts.y, 1.0);
}
