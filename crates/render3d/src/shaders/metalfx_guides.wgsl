// Guides as MetalFX takes them: roughness on its own, and the depth of the projection with 1 at the
// near plane and 0 at the far one, instead of a distance along the view axis.

@group(0) @binding(0) var normal: texture_2d<f32>;
@group(0) @binding(1) var distance: texture_2d<f32>;
@group(0) @binding(2) var out_rough: texture_storage_2d<r32float, write>;
@group(0) @binding(3) var out_depth: texture_storage_2d<r32float, write>;
// depth = (x + y · distance) / distance
@group(0) @binding(4) var<uniform> projection: vec4<f32>;

@compute @workgroup_size(8, 8, 1)
fn guides(@builtin(global_invocation_id) gid: vec3<u32>) {
    let size = textureDimensions(distance);
    if (gid.x >= size.x || gid.y >= size.y) {
        return;
    }
    let px = vec2<i32>(gid.xy);
    let d = max(textureLoad(distance, px, 0).x, 1e-6);
    textureStore(out_rough, px, vec4<f32>(textureLoad(normal, px, 0).w, 0.0, 0.0, 0.0));
    textureStore(out_depth, px, vec4<f32>(clamp((projection.x + projection.y * d) / d, 0.0, 1.0), 0.0, 0.0, 0.0));
}
