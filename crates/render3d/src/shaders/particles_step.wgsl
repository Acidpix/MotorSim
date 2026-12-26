@group(0) @binding(0) var<uniform> F: Flow;
@group(0) @binding(1) var<storage, read_write> parts: array<Particle>;
@group(0) @binding(2) var<storage, read> nodes: array<Node>;
@group(0) @binding(3) var<storage, read> pipes: array<Pipe>;
@group(0) @binding(4) var<storage, read> flow: array<vec4<f32>>;
@group(0) @binding(5) var<uniform> GAS: GasParams;

var<private> rng: u32;

fn rand() -> f32 {
    rng = pcg(rng);
    return f32(rng >> 8u) * (1.0 / 16777216.0);
}

fn disc() -> vec2<f32> {
    let r = sqrt(rand());
    let a = 6.2831853 * rand();
    return vec2<f32>(cos(a), sin(a)) * r;
}

fn cell_at(pi: u32, s: f32) -> vec4<f32> {
    let i = pipes[pi].info;
    let x = clamp(s * i.z - 0.5, 0.0, i.z - 1.0);
    let a = u32(i.y) + u32(x);
    let b = min(a + 1u, u32(i.y + i.z) - 1u);
    return mix(flow[a], flow[b], fract(x));
}

fn spawn_duct(i: u32) -> Particle {
    var p: Particle;
    let x = rand();
    var pi = 0u;
    let n = u32(F.a.w);
    loop {
        if (pi + 1u >= n || pipes[pi].info.w >= x) {
            break;
        }
        pi += 1u;
    }
    p.q = vec4<f32>(rand(), disc() * 0.93, f32(pi));
    p.vel.w = F.b.z * (0.3 + 0.7 * rand());
    return p;
}

fn spawn_cyl(k: u32) -> Particle {
    var p: Particle;
    p.q = vec4<f32>(disc() * 0.96, rand(), -1.0 - f32(k));
    p.vel.w = F.b.z * (0.3 + 0.7 * rand());
    // New charge comes in around the intake valves.
    let inflow = F.cyl[k].x;
    if (inflow > 2.0 && rand() < 0.6) {
        let rb = GAS.cyl[k].dims.x;
        let a = 6.2831853 * rand();
        p.q = vec4<f32>(F.valves.xy / rb + vec2<f32>(cos(a), sin(a)) * 0.30, 0.90 + 0.06 * rand(), p.q.w);
    }
    return p;
}

// Data colour of the duct gas at `s`: the colours follow the flow of the cells.
fn colour_at(pi: u32, s: f32) -> vec3<f32> {
    let i = pipes[pi].info;
    let x = clamp(s * i.z - 0.5, 0.0, i.z - 1.0);
    let a = u32(pipes[pi].size.y) + u32(i.y) + u32(x);
    let b = min(a + 1u, u32(pipes[pi].size.y + i.y + i.z) - 1u);
    return mix(flow[a].rgb, flow[b].rgb, fract(x));
}

// Colour of a particle in gas of temperature `t`, fuel and burned fractions `yf`, `yb`, of data
// colour `data`; `u` its own random number.
fn tint(t: f32, yf: f32, yb: f32, u: f32, data: vec3<f32>) -> vec4<f32> {
    let amb = F.d.z;
    if (F.d.w < 0.5) {
        return vec4<f32>(data * amb, 0.7);
    }
    var c = vec3<f32>(0.0);
    var a = 0.0;
    if (u < yb) {
        // Burned gas is invisible; soot and scale: a few particles in ten glow.
        if (u < 0.4 * yb && F.c.y > 0.5) {
            c = body_glow(t) * F.c.w;
            a = 0.35;
        }
    } else if (fract(u * 57.31) < clamp(yf * 6.0, 0.0, 0.8)) {
        // Fuel droplets, white in the ambient light. The air itself is invisible.
        c = amb * vec3<f32>(1.1);
        a = 0.45;
    }
    return vec4<f32>(c, a);
}

@compute @workgroup_size(64)
fn step(@builtin(global_invocation_id) id: vec3<u32>) {
    let i = id.x;
    if (i >= u32(F.a.z)) {
        return;
    }
    rng = pcg(i ^ pcg(u32(F.a.y) * 0x9E3779B9u + 17u));
    var p = parts[i];
    let dt = F.a.x;
    let ncyl = u32(GAS.c.y);
    let share = f32(i) / max(F.a.z, 1.0);
    let in_cyl = ncyl > 0u && (share < F.b.x || F.a.w < 0.5);
    let own = f32(pcg(i * 2654435u + 7u) >> 8u) * (1.0 / 16777216.0);
    // Reset, end of life, or a domain that is gone.
    let k0 = i % max(ncyl, 1u);
    let wrong = (in_cyl != (p.q.w < -0.5)) || (!in_cyl && p.q.w >= F.a.w);
    if (F.a.y < 0.5 || wrong) {
        p = spawn_duct(i);
        if (in_cyl) {
            p = spawn_cyl(k0);
        }
        p.vel.w *= rand();
    } else if (p.vel.w <= 0.0) {
        if (in_cyl) { p = spawn_cyl(k0); } else { p = spawn_duct(i); }
    }
    p.vel.w -= dt;
    let old = p.pos.xyz;
    if (!in_cyl) {
        let pi = u32(p.q.w);
        let info = pipes[pi].info;
        let len = pipes[pi].size.x;
        let g = cell_at(pi, p.q.x);
        // 1/7th-power profile: slower at the wall, mean kept.
        let rr = min(length(p.q.yz), 0.97);
        let u = g.x * 1.22 * pow(1.0 - rr, 1.0 / 7.0);
        let ds = u * dt / len;
        if (abs(ds) > 0.5) {
            // More than half a pipe per image: only the statistics of the flow can be shown.
            p.q.x = rand();
        } else {
            p.q.x += ds;
        }
        // Cross-stream mixing at a tenth of the velocity.
        let x0 = info.x;
        let mixing = sqrt(min(0.1 * abs(g.x) * dt * F.b.y / max(nodes[u32(x0)].p.w, 1e-3), 0.5)) * 0.35;
        var o = p.q.yz + (vec2<f32>(rand(), rand()) - 0.5) * 2.0 * mixing;
        if (length(o) > 0.95) {
            o = o * (0.95 / length(o)) * (0.9 + 0.1 * rand());
        }
        p.q.y = o.x;
        p.q.z = o.y;
        if (p.q.x < 0.0 || p.q.x > 1.0) {
            p = spawn_duct(i);
        }
        let pj = u32(p.q.w);
        let x = clamp(p.q.x, 0.0, 1.0) * f32(NODES - 1u);
        let a = u32(pipes[pj].info.x) + min(u32(x), NODES - 2u);
        let f = x - f32(min(u32(x), NODES - 2u));
        let c = mix(nodes[a].p, nodes[a + 1u].p, f);
        let ax = normalize(nodes[a + 1u].p.xyz - nodes[a].p.xyz + vec3<f32>(0.0, 0.0, 1e-9));
        let n0 = mix(nodes[a].n.xyz, nodes[a + 1u].n.xyz, f);
        let n = normalize(n0 - ax * dot(n0, ax));
        let b = cross(ax, n);
        let h = cell_at(pj, p.q.x);
        p.pos = vec4<f32>(c.xyz + (n * p.q.y + b * p.q.z) * c.w, h.y);
        p.vel = vec4<f32>(ax * h.x, p.vel.w);
        p.color = tint(h.y, h.z, h.w, own, colour_at(pj, p.q.x));
    } else {
        let k = k0;
        let c = GAS.cyl[k];
        let fl = F.cyl[k];
        let rb = c.dims.x;
        let h0 = max(c.dims.z - c.dims.y, 1e-4);
        var q = p.q.xyz;
        // Tumble about y at about the crank speed, stronger while the intake jet drives it.
        let w = F.b.y * (0.6 * fl.z + 12.0 * max(fl.x, 0.0));
        let ang = clamp(w * dt, -1.2, 1.2);
        var xz = vec2<f32>(q.x, 2.0 * q.z - 1.0);
        xz = vec2<f32>(xz.x * cos(ang) + xz.y * sin(ang), -xz.x * sin(ang) + xz.y * cos(ang));
        q.x = xz.x;
        q.z = clamp(0.5 * (xz.y + 1.0), 0.01, 0.985);
        let mixing = min(sqrt(abs(fl.z) * dt * F.b.y) * 0.16, 0.4);
        q += (vec3<f32>(rand(), rand(), rand()) - 0.5) * mixing;
        // Drawn to the exhaust valves when they let gas out.
        if (fl.y > 2.0) {
            let e = vec3<f32>(F.valves.zw / rb, 0.96) - q;
            let r = max(length(e), 0.08);
            q += e / r * min(fl.y * dt / rb * 0.10 / (r * r), 0.6);
            if (length(vec3<f32>(F.valves.zw / rb, 0.96) - q) < 0.14) {
                q = spawn_cyl(k).q.xyz;
            }
        }
        if (length(q.xy) > 0.96) {
            q = vec3<f32>(q.xy * (0.96 / length(q.xy)), q.z);
        }
        q.z = clamp(q.z, 0.01, 0.985);
        p.q = vec4<f32>(q, -1.0 - f32(k));
        let xy = q.xy * rb;
        let l = vec3<f32>(xy, mix(c.dims.y + 0.0006, roof_z(c, xy) - 0.0006, q.z));
        let d = l - vec3<f32>(c.w0.w, c.w1.w, c.w2.w);
        let world = c.w0.xyz * d.x + c.w1.xyz * d.y + c.w2.xyz * d.z;
        // Burned behind the flame front.
        var yb = c.comp.z;
        var t = c.state.x;
        if (c.state.x > 0.5) {
            yb = c.state.y;
            if (c.state.z < 0.5) {
                var sd = 1e3;
                for (var j = 0u; j < min(u32(c.state.w), 4u); j += 1u) {
                    sd = min(sd, length(l - c.plugs[j].xyz) - c.comp.w);
                }
                yb = select(c.comp.z, 1.0, sd < 0.0);
            }
        }
        let hot = select(c.glow_u.w, c.glow_b.w, yb > 0.5);
        p.pos = vec4<f32>(world, hot);
        let v = select((world - old) / max(dt, 1e-9), vec3<f32>(0.0), dt <= 0.0 || length(world - old) > 0.5 * rb);
        p.vel = vec4<f32>(select(v, p.vel.xyz, dt <= 0.0), p.vel.w);
        p.color = tint(hot, c.comp.y, yb, own, F.tone[2u * k + u32(yb > 0.5)].rgb);
    }
    parts[i] = p;
}
