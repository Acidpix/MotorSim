// Two-stroke: a particle of a cylinder goes from the intake duct into the crankcase, up a transfer duct into the
// chamber, and out through the exhaust port, or back when the simulated flow turns: the tuned pipe sends some in again.
//
// Which gas leaves each volume, and how much, are the simulated ones: a particle leaves with the probability of the
// share of the mass that leaves. Its path is drawn [S]. Appended to particles_step.wgsl.
//
// Its aux: w 0 in the chamber (speed of its jet), 2 in the crankcase (its q: place in the section, share of the volume
// below it), -1 out of the engine, 10 + way on its way through a port: fraction done, place in the section. There its q
// is where it left the volume it comes from (local, m), from -1 to 0 or from 2 to 1 on the straight line to the mouth.
// Its eddy.w: 1 burned gas, 2 fresh charge.

const CASE: f32 = 2.0;
const WAYS: f32 = 10.0;
// Of the disc between the webs, the part under 0.9 of its radius.
const LOW: f32 = 0.9813;

// Share of the area of the unit disc under the height x.
fn under(x: f32) -> f32 {
    let y = clamp(x, -1.0, 1.0);
    return 0.5 + (y * sqrt(1.0 - y * y) + asin(y)) / 3.1415927;
}

// Height of the free space from 0.9 of the web radius to the piston, and share of the volume below it.
fn case_shape(c: Cyl) -> vec2<f32> {
    let rc = F.shape.x;
    let high = max(c.dims.y - F.shape.w - F.shape.z - 0.9 * rc, 1e-3);
    let slab = 3.1415927 * rc * rc * 1.5708 * F.shape.y * LOW;
    return vec2<f32>(high, slab / (slab + 2.5446900 * c.dims.x * c.dims.x * high));
}

// Half widths of that space at the height z above the crankshaft: between the webs, then in the bore.
fn case_half(c: Cyl, z: f32) -> vec2<f32> {
    let rc = F.shape.x;
    let rb = 0.9 * c.dims.x;
    return vec2<f32>(max(sqrt(max(rc * rc - z * z, 0.0)) * 0.97, rb * smoothstep(0.5 * rc, 0.85 * rc, z)), mix(F.shape.y, rb, smoothstep(0.78 * rc, 1.02 * rc, z)));
}

fn case_local(c: Cyl, q: vec3<f32>) -> vec3<f32> {
    let s = case_shape(c);
    var z = 0.9 * F.shape.x + (q.z - s.y) / (1.0 - s.y) * s.x;
    if (q.z < s.y) {
        let want = q.z / s.y * LOW;
        var lo = -1.0;
        var hi = 0.9;
        for (var j = 0u; j < 12u; j += 1u) {
            let mid = 0.5 * (lo + hi);
            if (under(mid) < want) { lo = mid; } else { hi = mid; }
        }
        z = 0.5 * (lo + hi) * F.shape.x;
    }
    let h = case_half(c, z);
    return vec3<f32>(q.x * h.x, q.y * h.y, F.shape.z + z);
}

fn case_rel(c: Cyl, l: vec3<f32>) -> vec3<f32> {
    let s = case_shape(c);
    let z = l.z - F.shape.z;
    let h = case_half(c, z);
    var o = l.xy / max(h, vec2<f32>(1e-5));
    o *= min(1.0, 0.98 / max(length(o), 1e-6));
    let w = select(s.y * under(z / F.shape.x) / LOW, s.y + (1.0 - s.y) * (z - 0.9 * F.shape.x) / s.x, z > 0.9 * F.shape.x);
    return vec3<f32>(o, clamp(w, 0.0, 1.0));
}

// Place in the way `pi` (local, m), at the fraction `s`: its sections are ellipses.
fn in_way(pi: u32, s: f32, o: vec2<f32>) -> Place {
    var r = centre(pi, s, vec2<f32>(0.0));
    let x = clamp(s, 0.0, 1.0) * f32(NODES - 1u);
    let a = u32(pipes[pi].info.x) + min(u32(x), NODES - 2u);
    let f = x - floor(min(x, f32(NODES - 2u)));
    let n = mix(nodes[a].n, nodes[a + 1u].n, f);
    r.p += n.xyz * (o.x * n.w) + cross(r.ax, n.xyz) * (o.y * mix(nodes[a].p.w, nodes[a + 1u].p.w, f));
    return r;
}

// Temperature, fuel and burned fractions of a particle of the chamber: the fresh charge and what it drives out are told
// apart, their mean is the simulated state.
fn sorted(k: u32, c: Cyl, l: vec3<f32>, fresh: bool) -> vec3<f32> {
    let g = F.ported[k].inside;
    if (c.state.x > 0.5) {
        return charge(k, c, l);
    }
    return select(vec3<f32>(g.z, 0.0, 1.0), vec3<f32>(g.x, g.y, 0.0), fresh);
}

fn ported(p0: Particle, own: f32, k: u32, reset: bool) -> Particle {
    var p = p0;
    var before = p.color;
    let c = GAS.cyl[k];
    let t = F.ported[k];
    let dt = F.a.x;
    let nt = u32(F.f.w);
    let rb = c.dims.x;
    var time = dt;
    if (reset) {
        // Shared between the volumes by the mass of their gas; some in the transfer ducts.
        let all = t.mass.x + t.mass.y + t.mass.z;
        let x = rand() * all;
        p.q = vec4<f32>(disc() * 0.96, rand(), -1.0 - f32(k));
        p.aux = vec4<f32>(0.0);
        p.eddy = vec4<f32>(normals(), 2.0);
        if (x < t.mass.x) {
            p.aux.w = CASE;
            if (nt > 0u && rand() < t.flow.w) {
                p.aux = vec4<f32>(rand(), disc() * 0.9, WAYS + 1.0 + floor(rand() * f32(nt) * 0.9999));
            }
        } else if (x < t.mass.x + t.mass.y) {
            p.eddy.w = select(1.0, 2.0, rand() < t.mass.w);
        } else {
            p.aux.w = -1.0;
        }
        p.vel.w = rand();
        before.a = 0.0;
    }
    var fresh = p.eddy.w > 1.5;
    p.vel.w -= dt * F.b.z;
    if (p.vel.w <= 0.0) {
        p.vel.w = 0.3 + 0.7 * rand();
        if (p.aux.w == 0.0 || p.aux.w == CASE) {
            p.q = vec4<f32>(disc() * 0.96, rand(), p.q.w);
            before.a = 0.0;
        }
    }
    // Out of the engine: back with the gas that comes in.
    if (p.aux.w < 0.0) {
        let x = rand() * t.mass.z;
        let intake = max(t.flow.x, 0.0) * dt;
        let pipe = max(-t.flow.z, 0.0) * dt;
        if (before.a > 0.0 || dt <= 0.0 || x >= intake + pipe) {
            return leave(p, before);
        }
        p.aux = vec4<f32>(select(1.0, 0.0, x < intake), disc() * 0.9, WAYS + select(f32(nt) + 1.0, 0.0, x < intake));
        fresh = rand() >= select(t.inside.w, t.gas.z, x < intake);
        p.vel.w = 0.3 + 0.7 * rand();
        time = dt * rand();
    }
    var l = vec3<f32>(0.0);
    var vl = vec3<f32>(0.0);
    if (p.aux.w == 0.0) {
        l = to_local(c, p.q.xyz);
        if (c.state.x > 0.5 && charge(k, c, l).z > 0.5) {
            fresh = false;
        }
        // What the exhaust takes: fresh and burned gas in the simulated shares, the nearest first.
        let port = in_way(u32(F.f.z) + nt + 1u, 0.0, vec2<f32>(0.0)).p;
        let near = clamp(1.9 - 0.75 * distance(l, port) / rb, 0.2, 1.9) / max(t.beyond.y, 0.2);
        let out = max(t.flow.z, 0.0) * dt / max(t.mass.y, 1e-9) * near * select((1.0 - t.gas.w) / max(1.0 - t.mass.w, 0.02), t.gas.w / max(t.mass.w, 0.02), fresh);
        let down = max(-t.flow.y, 0.0) * dt / max(t.mass.y, 1e-9);
        let x = rand();
        if (x < out) {
            p.q = vec4<f32>(l, p.q.w);
            p.aux = vec4<f32>(-1.0, disc() * 0.9, WAYS + 1.0 + f32(nt));
        } else if (x < out + down && nt > 0u) {
            p.q = vec4<f32>(l, p.q.w);
            p.aux = vec4<f32>(2.0, disc() * 0.9, WAYS + 1.0 + floor(rand() * f32(nt) * 0.9999));
        }
    } else if (p.aux.w == CASE) {
        l = case_local(c, p.q.xyz);
        let up = max(t.flow.y, 0.0) * dt / max(t.mass.x * (1.0 - t.flow.w), 1e-9);
        let back = max(-t.flow.x, 0.0) * dt / max(t.mass.x, 1e-9);
        let x = rand();
        if (x < up && nt > 0u) {
            p.q = vec4<f32>(l, p.q.w);
            p.aux = vec4<f32>(-1.0, disc() * 0.9, WAYS + 1.0 + floor(rand() * f32(nt) * 0.9999));
        } else if (x < up + back) {
            p.q = vec4<f32>(l, p.q.w);
            p.aux = vec4<f32>(2.0, disc() * 0.9, WAYS);
        }
    }
    var g = vec3<f32>(t.gas.x, t.gas.y, f32(!fresh));
    if (p.aux.w >= WAYS) {
        let j = u32(p.aux.w - WAYS);
        let kind = select(select(1u, 2u, j == nt + 1u), 0u, j == 0u);
        let pi = u32(F.f.z) + j;
        let u = t.speed[kind];
        let s = p.aux.x;
        // Volumes at the two ends: 0 the chamber, 2 the crankcase, -1 outside.
        let origin = select(select(CASE, 0.0, kind == 2u), -1.0, kind == 0u);
        let to = select(select(0.0, -1.0, kind == 2u), CASE, kind == 0u);
        var into = 5.0;
        var here = in_way(pi, s, p.aux.yz);
        if (s < 0.0 || s > 1.0) {
            // To the mouth, unless the flow has stopped.
            let way = select(-u, u, s < 0.0);
            let far = max(distance(p.q.xyz, here.p), 1e-3);
            let left = max(select(s - 1.0, -s, s < 0.0) - max(way, 0.0) * time / far, 0.0);
            here.p = mix(here.p, p.q.xyz, left);
            p.aux.x = select(1.0 + left, -left, s < 0.0);
            if (left <= 0.0) {
                // At any instant of the step: they do not go in by rows.
                let on = min(rand() * max(way, 0.0) * time / pipes[pi].size.x, 0.9);
                p.aux.x = select(1.0 - on, on, s < 0.0);
                here = in_way(pi, p.aux.x, p.aux.yz);
            }
            if (way <= 0.0 && dt > 0.0) {
                into = select(to, origin, s < 0.0);
            }
        } else {
            p.aux.x = s + u * time / pipes[pi].size.x;
            here = in_way(pi, p.aux.x, p.aux.yz);
            if (p.aux.x > 1.0) {
                into = to;
            } else if (p.aux.x < 0.0) {
                into = origin;
            }
        }
        l = here.p;
        vl = here.ax * u;
        if (kind == 2u) {
            // Little by little the gas of the exhaust duct, and that gas alone while the port is shut.
            g = sorted(k, c, l, fresh);
            let gone = select(clamp(p.aux.x, 0.0, 1.0), 1.0, u == 0.0 && p.aux.x >= 0.0 || c.state.x > 0.5);
            g = vec3<f32>(mix(g.x, t.beyond.x, gone), select(0.0, max(g.y, t.inside.y), fresh), f32(!fresh));
        }
        if (into < 0.0) {
            p.aux.w = -1.0;
            p.eddy.w = select(1.0, 2.0, fresh);
            return leave(p, before);
        }
        if (into == CASE) {
            p.q = vec4<f32>(case_rel(c, l), p.q.w);
            p.aux = vec4<f32>(0.0, 0.0, 0.0, CASE);
            time = 0.0;
        } else if (into == 0.0) {
            l = contain(c, l, vec3<f32>(0.0)).l;
            p.q = vec4<f32>(to_rel(c, l), p.q.w);
            // The jets of the transfers lean away from the exhaust and up: they meet on the far wall and climb it.
            var way_in = -here.ax;
            if (kind == 1u) {
                way_in = normalize(here.ax + vec3<f32>(-0.75, 0.0, 0.35));
            }
            let moving = select(0.0, 1.0, s >= 0.0 && s <= 1.0);
            p.aux = vec4<f32>(way_in * (moving * min(select(abs(u), t.speed.w, kind == 1u), 300.0)), 0.0);
            time *= rand();
        }
    }
    if (p.aux.w == CASE) {
        var eddy = p.eddy;
        l = case_local(c, p.q.xyz);
        if (time > 0.0) {
            // Dragged round by the webs between them, stirred by the piston [S].
            let z = l.z - F.shape.z;
            let hand = sign(dot(cross(c.w0.xyz, c.w1.xyz), c.w2.xyz));
            let a = hand * 0.5 * F.cyl[k].z * time * (1.0 - smoothstep(0.5 * F.shape.x, 0.9 * F.shape.x, z));
            l = vec3<f32>(l.x * cos(a) + z * sin(a), l.y, F.shape.z + z * cos(a) - l.x * sin(a));
            let way = F.b.y * 0.2 * abs(F.cyl[k].w) * swept(&eddy, 0.003, time);
            l += way * min(1.0, 0.3 * rb / max(length(way), 1e-9));
            p.q = vec4<f32>(case_rel(c, l), p.q.w);
            l = case_local(c, p.q.xyz);
        }
        p.eddy = eddy;
        vl = vec3<f32>(0.0, 0.0, F.cyl[k].w * p.q.z);
        g = vec3<f32>(t.gas.x, t.gas.y, f32(!fresh));
    } else if (p.aux.w == 0.0) {
        var v = p.aux.xyz;
        if (time > 0.0) {
            var eddy = p.eddy;
            var h = contain(c, stir(k, c, p.q.xyz, &eddy, time), v);
            p.eddy = eddy;
            let speed = length(h.v);
            if (speed > 0.5) {
                let reach = 1.8 * rb;
                let steps = clamp(ceil(jet(speed, reach, time).x / (0.12 * rb)), 1.0, 16.0);
                for (var j = 0.0; j < steps; j += 1.0) {
                    let was = length(h.v);
                    if (was < 0.5) {
                        break;
                    }
                    let done = jet(was, reach, time / steps);
                    // Up the wall that it meets.
                    let turned_up = h.v + vec3<f32>(0.0, 0.0, 0.25 * was * smoothstep(0.75, 0.97, length(h.l.xy) / rb));
                    h = contain(c, h.l + h.v / was * done.x, turned_up * (done.y / max(length(turned_up), 1e-6)));
                }
            }
            // Towards the exhaust port while it takes gas: a sink on a wall.
            if (t.flow.z > 0.0) {
                let port = in_way(u32(F.f.z) + nt + 1u, 0.0, vec2<f32>(0.0)).p;
                let d = port - h.l;
                let r = max(length(d), 0.25 * rb);
                let pull = min(t.flow.z / max(1.18 * c.comp.x, 0.05) / (6.2831853 * r * r) * time, 0.4 * r);
                h.l = contain(c, h.l + d / r * pull, vec3<f32>(0.0)).l;
            }
            v = h.v;
            l = h.l;
            p.q = vec4<f32>(to_rel(c, l), p.q.w);
            p.aux = vec4<f32>(v, 0.0);
        } else {
            l = to_local(c, p.q.xyz);
        }
        vl = v + stream(k, c, p.q.xyz, l);
        g = sorted(k, c, l, fresh);
    }
    p.eddy.w = select(1.0, 2.0, fresh);
    p.pos = vec4<f32>(to_world(c, l), g.x);
    p.vel = vec4<f32>(dir_world(c, vl), p.vel.w);
    let below = p.aux.w == CASE || p.aux.w >= WAYS && p.aux.w < WAYS + 0.5 + f32(nt);
    var tone = F.ported[k].tone[select(select(2u, 1u, fresh), 0u, below)].rgb;
    if (!below && c.state.x > 0.5) {
        tone = F.tone[2u * k + u32(g.z > 0.5)].rgb;
    }
    p.color = settle(before, tint(g.x, g.y, g.z, own, tone));
    return p;
}
