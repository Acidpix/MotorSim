// Software ray traversal: two-level bounding-volume hierarchy (devices without ray queries).

@group(0) @binding(3) var<storage, read> blas: array<Node>;
@group(0) @binding(4) var<storage, read> tlas: array<Node>;

fn safe_inv(d: vec3<f32>) -> vec3<f32> {
    let s = select(vec3<f32>(1.0), vec3<f32>(-1.0), d < vec3<f32>(0.0));
    let m = max(abs(d), vec3<f32>(1e-20));
    return s / m;
}

fn box_hit(ro: vec3<f32>, inv: vec3<f32>, bmin: vec3<f32>, bmax: vec3<f32>, tmax: f32) -> bool {
    let t0 = (bmin - ro) * inv;
    let t1 = (bmax - ro) * inv;
    let tn = max(max(min(t0.x, t1.x), min(t0.y, t1.y)), min(t0.z, t1.z));
    let tf = min(min(max(t0.x, t1.x), max(t0.y, t1.y)), max(t0.z, t1.z));
    // The root of an empty scene has an inverted box: taken as a box, it would be its own child for ever.
    return tf >= max(tn, 0.0) && tn < tmax && bmin.x <= bmax.x;
}

// Tests the triangles of instance `ii`; updates `h` with the closest acceptable hit.
fn intersect_instance(ii: u32, ro: vec3<f32>, rd: vec3<f32>, h: ptr<function, Hit>, shadow: bool) {
    let I = insts[ii];
    if (shadow && (I.flags & F_PASS) != 0u) {
        return;
    }
    let oro = vec3<f32>(dot(I.w0.xyz, ro) + I.w0.w, dot(I.w1.xyz, ro) + I.w1.w, dot(I.w2.xyz, ro) + I.w2.w);
    let ord = vec3<f32>(dot(I.w0.xyz, rd), dot(I.w1.xyz, rd), dot(I.w2.xyz, rd));
    let inv = safe_inv(ord);
    let cut = (I.flags & F_CUT) != 0u && P.opts.y != 0u;
    let clip = I.clip_c.y > 0.5;
    var stack: array<u32, 40>;
    var sp = 1u;
    stack[0] = I.root;
    loop {
        if (sp == 0u) {
            break;
        }
        sp -= 1u;
        let n = blas[stack[sp]];
        if (!box_hit(oro, inv, n.bmin, n.bmax, (*h).t)) {
            continue;
        }
        if (n.count == 0u) {
            if (sp < 38u) {
                stack[sp] = n.a;
                stack[sp + 1u] = n.a + 1u;
                sp += 2u;
            }
            continue;
        }
        for (var k = 0u; k < n.count; k += 1u) {
            let ti = n.a + k;
            let tv = tris[ti];
            let p0 = geo[2u * tv.x].xyz;
            let e1 = geo[2u * tv.y].xyz - p0;
            let e2 = geo[2u * tv.z].xyz - p0;
            let pv = cross(ord, e2);
            let det = dot(e1, pv);
            if (abs(det) < 1e-14) {
                continue;
            }
            let id = 1.0 / det;
            let tv0 = oro - p0;
            let u = dot(tv0, pv) * id;
            if (u < 0.0 || u > 1.0) {
                continue;
            }
            let q = cross(tv0, e1);
            let v = dot(ord, q) * id;
            if (v < 0.0 || u + v > 1.0) {
                continue;
            }
            let t = dot(e2, q) * id;
            if (t <= 1e-6 || t >= (*h).t) {
                continue;
            }
            let p = ro + rd * t;
            if (clip) {
                let rel = p - I.clip_a.xyz;
                let z = dot(rel, I.clip_b.xyz);
                if (length(rel - I.clip_b.xyz * z) > I.clip_a.w || z < I.clip_b.w || z > I.clip_c.x) {
                    continue;
                }
            }
            let front = det > 0.0;
            if (cut && dot(P.plane.xyz, p) + P.plane.w > 0.0) {
                continue;
            }
            (*h).t = t;
            (*h).inst = ii;
            (*h).tri = ti;
            (*h).u = u;
            (*h).v = v;
            (*h).front = front;
            (*h).cap = false;
            if (shadow) {
                return;
            }
        }
    }
}

fn trace(ro: vec3<f32>, rd: vec3<f32>, tmax: f32, slice: u32, shadow: bool) -> Hit {
    var h: Hit;
    h.t = tmax;
    h.inst = NONE;
    // Nearest surface of the solids of the section, on the kept side.
    var hc = h;
    let inv = safe_inv(rd);
    var stack: array<u32, 32>;
    var sp = 1u;
    stack[0] = P.slices[slice].x;
    loop {
        if (sp == 0u) {
            break;
        }
        sp -= 1u;
        let n = tlas[stack[sp]];
        if (!box_hit(ro, inv, n.bmin, n.bmax, max(h.t, hc.t))) {
            continue;
        }
        if (n.count == 0u) {
            if (sp < 30u) {
                stack[sp] = n.a;
                stack[sp + 1u] = n.a + 1u;
                sp += 2u;
            }
            continue;
        }
        for (var k = 0u; k < n.count; k += 1u) {
            if (P.opts.y != 0u && (insts[n.a + k].flags & F_CUT) != 0u) {
                intersect_instance(n.a + k, ro, rd, &hc, shadow);
            } else {
                intersect_instance(n.a + k, ro, rd, &h, shadow);
            }
            if (shadow && h.inst != NONE) {
                return h;
            }
            if (shadow && hc.inst != NONE) {
                return hc;
            }
        }
    }
    if (hc.inst != NONE && !hc.front) {
        // The first surface met on the kept side is left from inside: the ray entered the solid
        // through the section, and what it sees is the cut face.
        let dn = dot(P.plane.xyz, rd);
        if (dn < -1e-9) {
            let tp = -(dot(P.plane.xyz, ro) + P.plane.w) / dn;
            if (tp > 1e-6 && tp < hc.t) {
                hc.t = tp;
                hc.cap = true;
            }
        }
    }
    if (hc.inst != NONE && hc.t < h.t) {
        return hc;
    }
    return h;
}

