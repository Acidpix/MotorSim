// Hardware ray traversal (ray queries). Instances carry a mask: 1 whole, 2 solids of the section,
// 4 luminous data surfaces that let rays through. No candidate loop: everything is opaque and the
// section is a restriction of the ray to the kept side, so the RT cores do all the traversal.

@group(0) @binding(12) var scene_as: acceleration_structure;

const RAY_OPAQUE: u32 = 1u;
const RAY_FIRST_HIT: u32 = 4u;

fn shoot(ro: vec3<f32>, rd: vec3<f32>, t0: f32, t1: f32, mask: u32, shadow: bool) -> Hit {
    var h: Hit;
    h.t = t1;
    h.inst = NONE;
    if (t1 <= t0) {
        return h;
    }
    var q: ray_query;
    rayQueryInitialize(&q, scene_as, RayDesc(select(RAY_OPAQUE, RAY_OPAQUE | RAY_FIRST_HIT, shadow), mask, t0, t1, ro, rd));
    while (rayQueryProceed(&q)) {}
    let r = rayQueryGetCommittedIntersection(&q);
    if (r.kind == RAY_QUERY_INTERSECTION_NONE) {
        return h;
    }
    h.t = r.t;
    h.inst = r.instance_custom_data;
    let I = insts[h.inst];
    h.tri = I.root + r.primitive_index;
    h.u = r.barycentrics.x;
    h.v = r.barycentrics.y;
    if (!shadow) {
        // Side of the triangle in object space, as in the software tracer (mirrored instances
        // keep their own winding).
        let tv = tris[h.tri];
        let p0 = geo[2u * tv.x].xyz;
        let n = cross(geo[2u * tv.y].xyz - p0, geo[2u * tv.z].xyz - p0);
        let ord = vec3<f32>(dot(I.w0.xyz, rd), dot(I.w1.xyz, rd), dot(I.w2.xyz, rd));
        h.front = dot(n, ord) < 0.0;
    }
    return h;
}

fn trace(ro: vec3<f32>, rd: vec3<f32>, tmax: f32, slice: u32, shadow: bool) -> Hit {
    let far = min(tmax, 1e6);
    var h: Hit;
    if (P.opts.y == 0u) {
        h = shoot(ro, rd, 1e-6, far, 3u, shadow);
    } else {
        h = shoot(ro, rd, 1e-6, far, 1u, shadow);
        if (shadow && h.inst != NONE) {
            return h;
        }
        // Solids of the section: only the kept half-space.
        let dn = dot(P.plane.xyz, rd);
        let side = dot(P.plane.xyz, ro) + P.plane.w;
        let tp = -side / select(dn, 1e-12, abs(dn) < 1e-12);
        var t0 = 1e-6;
        var t1 = select(far, h.t, h.inst != NONE);
        if (side > 0.0) {
            t0 = select(1e30, max(tp, 1e-6), dn < 0.0);
        } else if (dn > 0.0) {
            t1 = min(t1, tp);
        }
        var c = shoot(ro, rd, t0, t1, 2u, shadow);
        if (c.inst != NONE) {
            if (!c.front && side > 0.0 && tp > 1e-6) {
                // The first surface met is left from inside: the ray entered through the section.
                c.t = tp;
                c.cap = true;
            }
            h = c;
        } else if (h.inst != NONE && side > 0.0 && dn < 0.0 && tp < h.t && !shadow) {
            // A whole part inside the solid of the section hides behind the cut face: look for the
            // back of the solid beyond it.
            let b = shoot(ro, rd, h.t, far, 2u, false);
            if (b.inst != NONE && !b.front) {
                h = b;
                h.t = tp;
                h.cap = true;
            }
        }
    }
    if (shadow) {
        return h;
    }
    // Luminous surfaces, clipped to their cylinder.
    var from_t = 1e-6;
    for (var k = 0u; k < 6u; k += 1u) {
        let f = shoot(ro, rd, from_t, select(far, h.t, h.inst != NONE), 4u, false);
        if (f.inst == NONE) {
            break;
        }
        let I = insts[f.inst];
        let rel = ro + rd * f.t - I.clip_a.xyz;
        let z = dot(rel, I.clip_b.xyz);
        if (I.clip_c.y < 0.5 || (length(rel - I.clip_b.xyz * z) <= I.clip_a.w && z >= I.clip_b.w && z <= I.clip_c.x)) {
            return f;
        }
        from_t = f.t + 1e-5;
    }
    if (h.inst == NONE) {
        h.t = tmax;
    }
    return h;
}
