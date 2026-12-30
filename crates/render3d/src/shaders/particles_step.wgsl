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

// Three normal numbers, within 2.5.
fn normals() -> vec3<f32> {
    let r = sqrt(-2.0 * log(max(vec2<f32>(rand(), rand()), vec2<f32>(1e-6))));
    let a = 6.2831853 * vec2<f32>(rand(), rand());
    return clamp(vec3<f32>(r.x * cos(a.x), r.x * sin(a.x), r.y * cos(a.y)), vec3<f32>(-2.5), vec3<f32>(2.5));
}

// An eddy of life `life` carries the particle for `time` (Langevin equation, solved exactly by G. E. Uhlenbeck,
// L. S. Ornstein, Phys. Rev. 36, 1930): the way done, for an intensity of 1 m/s. Smooth over short times, the diffusion
// life·intensity² over long ones, whatever the time between two images.
fn swept(e: ptr<function, vec4<f32>>, life: f32, time: f32) -> vec3<f32> {
    if ((*e).w < 0.5) {
        *e = vec4<f32>(normals(), 1.0);
    }
    if (time <= 0.0 || life <= 0.0) {
        return vec3<f32>(0.0);
    }
    let x = time / life;
    let left = exp(-x);
    let lost = 1.0 - left;
    let vv = max(1.0 - left * left, 1e-12);
    let xv = lost * lost;
    let xx = select(2.0 * x - 3.0 + 4.0 * left - left * left, x * x * x * (2.0 / 3.0 - 0.5 * x), x < 0.05);
    let a = normals();
    let way = life * ((*e).xyz * lost + a * xv / sqrt(vv) + normals() * sqrt(max(xx - xv * xv / vv, 0.0)));
    *e = vec4<f32>((*e).xyz * left + a * sqrt(vv), 1.0);
    return way;
}

fn cell_at(pi: u32, s: f32) -> vec4<f32> {
    let i = pipes[pi].info;
    let y = clamp(s, 0.0, 1.0) * i.z - 0.5;
    let x = clamp(y, 0.0, i.z - 1.0);
    let a = u32(i.y) + u32(x);
    let b = min(a + 1u, u32(i.y + i.z) - 1u);
    var c = mix(flow[a], flow[b], fract(x));
    // From the middle of the last cell to the end: the gas stops on a shut valve.
    let e = end_of(pi);
    c.x = mix(c.x, select(e.x, e.y, y > 0.0), 2.0 * abs(y - x));
    return c;
}

// Speeds at the left and right ends of a pipe, and whether they are shut.
fn end_of(pi: u32) -> vec4<f32> {
    return flow[2u * u32(pipes[pi].size.y) + pi];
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
    p.vel.w = 0.3 + 0.7 * rand();
    return p;
}

fn spawn_cyl(k: u32) -> Particle {
    var p: Particle;
    p.q = vec4<f32>(disc() * 0.96, rand(), -1.0 - f32(k));
    p.vel.w = 0.3 + 0.7 * rand();
    // Without valves (two-stroke) the charge comes in at the top [S].
    if (F.c.x < 0.5 && F.cyl[k].x > 2.0 && rand() < 0.6) {
        let a = 6.2831853 * rand();
        p.q = vec4<f32>(vec2<f32>(cos(a), sin(a)) * 0.30, 0.90 + 0.06 * rand(), p.q.w);
    }
    return p;
}

// Speed into the pipes through the end `side` of pipe `pi` when nothing is joined to it, times its section, m³/s.
fn inflow(pi: u32, side: u32) -> f32 {
    if (pipes[pi].next[2u * side] >= 0.0) {
        return 0.0;
    }
    let u = cell_at(pi, f32(side)).x * select(1.0, -1.0, side == 1u);
    let r = nodes[u32(pipes[pi].info.x) + side * (NODES - 1u)].p.w;
    return max(u, 0.0) * 3.14159265 * r * r;
}

// A particle out of the pipes comes back with the gas that enters them, at the place it enters. About a quarter of them
// wait outside.
fn enter_duct(p0: Particle, own: f32, dt: f32) -> Particle {
    var p = p0;
    let n = u32(F.a.w);
    var total = 0.0;
    for (var e = 0u; e < 2u * n; e += 1u) {
        total += inflow(e / 2u, e % 2u);
    }
    if (total <= 0.0 || rand() >= total * dt / max(0.3 * F.nozzle[1].w, 1e-9)) {
        return p;
    }
    var x = rand() * total;
    for (var e = 0u; e < 2u * n; e += 1u) {
        let q = inflow(e / 2u, e % 2u);
        if (q > 0.0) {
            p.q = vec4<f32>(f32(e % 2u), disc() * 0.93, f32(e / 2u));
            if (x < q) {
                break;
            }
            x -= q;
        }
    }
    p.aux.w = 0.0;
    p.vel.w = 0.3 + 0.7 * rand();
    // By a valve: from the way round it.
    let pi = u32(p.q.w);
    let size = pipes[pi].size;
    if (size.z != 0.0 && (p.q.x > 0.5) == (size.z > 0.0) && F.c.x > 0.5) {
        let found = valve_of(pi, own);
        if (found > 0u && lift_of(u32(size.w) / 2u, found - 1u) > 1e-4) {
            p.q.x = select(0.0, 1.0, size.z > 0.0);
            p.aux = vec4<f32>(SHARED, 6.2831853 * rand(), rand(), f32(found));
        }
    }
    return p;
}

// A particle of the port `pi` on its way round the valve of its `aux`.
fn round_valve(p0: Particle, pi: u32, own: f32, before: vec4<f32>) -> Particle {
    var p = p0;
    let k = u32(pipes[pi].size.w) / 2u;
    let v = u32(p.aux.w) - 1u;
    let c = GAS.cyl[k];
    let l = way_point(k, v, p.aux.xyz);
    let vl = (way_point(k, v, p.aux.xyz + vec3<f32>(0.01, 0.0, 0.0)) - l) * (F.cyl[k][side_of(v)] / (0.01 * WAY * F.valve[2u * v].w));
    let g = between(k, side_of(v), p.aux.x, charge(k, c, l));
    p.pos = vec4<f32>(to_world(c, l), g.x);
    p.vel = vec4<f32>(dir_world(c, vl), p.vel.w);
    var now = tint(g.x, g.y, g.z, own, F.tone[2u * k + u32(g.z > 0.5)].rgb);
    now.a *= 1.0 - relay(own, p.aux.x);
    p.color = settle(before, now);
    return p;
}

// Past the end of its pipe: on into the next one, at the same place of the section, or out.
fn pass_on(p0: Particle) -> Particle {
    var p = p0;
    for (var k = 0u; k < 8u; k += 1u) {
        let right = p.q.x > 1.0;
        if (!right && p.q.x >= 0.0) {
            return p;
        }
        let pi = u32(p.q.w);
        let to = select(pipes[pi].next.xy, pipes[pi].next.zw, right);
        let e = end_of(pi);
        if (select(e.z, e.w, right) > 0.5) {
            // It slides on along the wall.
            p.q.x = clamp(p.q.x, 0.0, 1.0);
            return p;
        }
        if (to.x < 0.0) {
            break;
        }
        let end = select(0.0, 1.0, right);
        let beyond = select(-p.q.x, p.q.x - 1.0, right) * pipes[pi].size.x;
        let r0 = nodes[u32(pipes[pi].info.x) + u32(end) * (NODES - 1u)].p.w;
        let off = (centre(pi, end, p.q.yz).p - centre(pi, end, vec2<f32>(0.0)).p) / max(r0, 1e-6);
        let pj = u32(to.x);
        let c = centre(pj, to.y, vec2<f32>(0.0)).p;
        let e1 = normalize(centre(pj, to.y, vec2<f32>(1.0, 0.0)).p - c);
        let e2 = normalize(centre(pj, to.y, vec2<f32>(0.0, 1.0)).p - c);
        var o = vec2<f32>(dot(off, e1), dot(off, e2));
        // Around a sharp corner the section keeps its share of the radius.
        o *= length(p.q.yz) / max(length(o), 1e-6);
        let x = beyond / pipes[pj].size.x;
        p.q = vec4<f32>(select(x, 1.0 - x, to.y > 0.5), o, to.x);
    }
    if (p.q.x < 0.0 || p.q.x > 1.0) {
        p.aux.w = -1.0;
    }
    return p;
}

// ---- Places in a cylinder ----

fn to_world(c: Cyl, l: vec3<f32>) -> vec3<f32> {
    return c.w0.xyz * (l.x - c.w0.w) + c.w1.xyz * (l.y - c.w1.w) + c.w2.xyz * (l.z - c.w2.w);
}

fn dir_world(c: Cyl, l: vec3<f32>) -> vec3<f32> {
    return c.w0.xyz * l.x + c.w1.xyz * l.y + c.w2.xyz * l.z;
}

// Volumes of the bowl with the gas above it and of the ring around, over π, at the mean gap.
fn volumes(c: Cyl) -> vec3<f32> {
    let gap = max(c.dims.z - c.dims.y, 1e-4);
    let rb2 = c.dims.x * c.dims.x;
    let w2 = c.plugs[1].w * c.plugs[1].w;
    return vec3<f32>(w2 * (gap + c.plugs[2].w), (rb2 - w2) * gap, gap);
}

// Relative place (unit disc by volume, fraction of the height) to local metres, and back.
fn to_local(c: Cyl, q: vec3<f32>) -> vec3<f32> {
    let s = length(q.xy);
    var r = s * c.dims.x;
    if (c.plugs[1].w > 0.0 && s > 1e-6) {
        let v = volumes(c);
        let x = s * s * (v.x + v.y);
        r = select(sqrt(c.plugs[1].w * c.plugs[1].w + (x - v.x) / v.z), sqrt(x / (v.z + c.plugs[2].w)), x < v.x);
    }
    let xy = q.xy * (r / max(s, 1e-6));
    return vec3<f32>(xy, mix(crown_z(c, r) + 0.0006, roof_z(c, xy) - 0.0006, q.z));
}

fn to_rel(c: Cyl, l: vec3<f32>) -> vec3<f32> {
    let r = length(l.xy);
    var s = r / c.dims.x;
    if (c.plugs[1].w > 0.0) {
        let v = volumes(c);
        let w2 = c.plugs[1].w * c.plugs[1].w;
        s = sqrt(select(v.x + (r * r - w2) * v.z, r * r * (v.z + c.plugs[2].w), r < c.plugs[1].w) / (v.x + v.y));
    }
    let lo = crown_z(c, r) + 0.0006;
    let hi = roof_z(c, l.xy) - 0.0006;
    return vec3<f32>(l.xy * (s / max(r, 1e-9)), clamp((l.z - lo) / max(hi - lo, 1e-6), 0.0, 1.0));
}

// ---- Valves ----

struct Hit {
    l: vec3<f32>,
    v: vec3<f32>,
};

fn lift_of(k: u32, v: u32) -> f32 {
    return F.lift[3u * k + v / 4u][v % 4u];
}

fn side_of(v: u32) -> u32 {
    return select(0u, 1u, F.valve[2u * v + 1u].w < 0.0);
}

// Flow into the cylinder through valve `v`, m³/s: the area of its curtain with the usual coefficient 0.7.
fn valve_flow(k: u32, v: u32) -> f32 {
    let l = lift_of(k, v);
    return select(0.0, 0.7 * 3.1415927 * F.valve[2u * v].w * l * F.cyl[k][side_of(v)], l > 1e-4);
}

// Radius of the valve head and stem at the height `h` above its face.
fn tulip(dh: f32, ds: f32, h: f32) -> f32 {
    let x = h / dh;
    let f = clamp((x - 0.11) / 0.44, 0.0, 1.0);
    let g = 1.0 - f;
    return select(0.5 * ds + (0.44 * dh - 0.5 * ds) * g * g * g, dh * (0.5 - clamp(x - 0.05, 0.0, 0.06)), x < 0.11);
}

// Point at the length `y` of the broken line a b c d, whose pieces have the lengths `l`.
fn bent(a: vec2<f32>, b: vec2<f32>, c: vec2<f32>, d: vec2<f32>, l: vec3<f32>, y: f32) -> vec2<f32> {
    if (y < l.x) {
        return mix(a, b, y / l.x);
    }
    if (y < l.x + l.y) {
        return mix(b, c, (y - l.x) / l.y);
    }
    return mix(c, d, clamp((y - l.x - l.y) / max(l.z, 1e-9), 0.0, 1.0));
}

// Radius and height in the frame of a valve at the fraction `s` of the way in: down the throat between
// the tulip and the wall, through the gap between the two 45° faces, out under the seat.
fn way(dh: f32, ds: f32, lift: f32, s: f32, lane: f32) -> vec2<f32> {
    let ha = 0.45 * dh;
    let hb = 0.16 * dh;
    let wall = 0.41 * dh;
    let edge = mix(0.12, 0.88, lane);
    let a = vec2<f32>(mix(tulip(dh, ds, ha + lift), wall, edge), ha);
    let b = vec2<f32>(mix(min(tulip(dh, ds, hb + lift), wall), wall, edge), hb);
    let c = mix(vec2<f32>(0.47 * dh, 0.08 * dh - lift), vec2<f32>(0.465 * dh, 0.085 * dh), edge);
    let d = mix(vec2<f32>(0.54 * dh, 0.01 * dh - lift), vec2<f32>(0.54 * dh, min(0.0, 0.01 * dh)), edge);
    // At an even speed, the corners rounded.
    let l = vec3<f32>(distance(a, b), distance(b, c), distance(c, d));
    let whole = l.x + l.y + l.z;
    let x = clamp(s, 0.0, 1.0) * whole;
    let near = min(0.05 * dh, min(x, whole - x));
    return 0.5 * bent(a, b, c, d, l, x) + 0.25 * (bent(a, b, c, d, l, x - near) + bent(a, b, c, d, l, x + near));
}

fn across(ax: vec3<f32>) -> mat2x3<f32> {
    let e = normalize(cross(vec3<f32>(0.0, 1.0, 0.0), ax));
    return mat2x3<f32>(e, cross(ax, e));
}

fn way_point(k: u32, v: u32, way_at: vec3<f32>) -> vec3<f32> {
    let g = F.valve[2u * v];
    let ax = F.valve[2u * v + 1u];
    let p = way(g.w, abs(ax.w), lift_of(k, v), way_at.x, way_at.z);
    return g.xyz + ax.xyz * p.y + across(ax.xyz) * (vec2<f32>(cos(way_at.y), sin(way_at.y)) * p.x);
}

// Length of the way over the head diameter.
const WAY: f32 = 0.62;

// ---- Charge ----

// Velocity in the tumble cell ψ = A sin(πX) sin(πZ), in cells per second over its rate Aπ/(BH).
fn cell(x: vec2<f32>) -> vec2<f32> {
    let a = 3.1415927 * x;
    return vec2<f32>(-sin(a.x) * cos(a.y), cos(a.x) * sin(a.y));
}

// Keeps a point in the chamber; what drives it into the liner or the roof is lost, it slides on.
fn contain(c: Cyl, l0: vec3<f32>, v0: vec3<f32>) -> Hit {
    var h: Hit;
    h.l = l0;
    h.v = v0;
    let r = length(l0.xy);
    let most = 0.985 * c.dims.x;
    if (r > most) {
        let n = l0.xy / r;
        h.l = vec3<f32>(n * most, l0.z);
        h.v = vec3<f32>(v0.xy - n * max(dot(v0.xy, n), 0.0), v0.z);
    }
    let lo = crown_z(c, min(r, most)) + 0.0006;
    let hi = max(roof_z(c, h.l.xy) - 0.0006, lo);
    if (h.l.z < lo) {
        // The jet turns back up from the piston [S].
        h.v.z = 0.7 * abs(h.v.z);
    } else if (h.l.z > hi) {
        h.v.z = min(h.v.z, 0.0);
    }
    h.l.z = clamp(h.l.z, lo, hi);
    return h;
}

// Carries the relative place `q` in the simulated motion of the charge for `time`; local metres.
fn stir(k: u32, c: Cyl, q0: vec3<f32>, eddy: ptr<function, vec4<f32>>, time: f32) -> vec3<f32> {
    let m = F.motion[k];
    var q = q0;
    // Tumble: circles of the simulated cell, over the chord at this place.
    let n = clamp(ceil(abs(m.y) * time * 8.0), 1.0, 16.0);
    let step = clamp(m.y * time / n, -0.35, 0.35);
    let half = sqrt(max(1.0 - q.y * q.y, 1e-4));
    var x = vec2<f32>(clamp(0.5 + 0.5 * q.x / half, 0.0, 1.0), q.z);
    for (var j = 0.0; j < n; j += 1.0) {
        let mid = x + 0.5 * step * cell(x);
        x = clamp(x + step * cell(mid), vec2<f32>(0.0), vec2<f32>(1.0));
    }
    q.x = (2.0 * x.x - 1.0) * half;
    q.z = x.y;
    // Swirl: the charge turns as a whole about the cylinder axis.
    let a = m.x * time;
    q = vec3<f32>(q.x * cos(a) - q.y * sin(a), q.x * sin(a) + q.y * cos(a), q.z);
    // Eddies of speed u′ that live ν_t/u′²: the diffusion ν_t.
    let way = F.b.y * m.z * swept(eddy, m.w / max(m.z * m.z, 1e-6), time);
    return to_local(c, q) + way * min(1.0, 0.35 * c.dims.x / max(length(way), 1e-9));
}

// Velocity of the charge at the relative place `r`, local place `l`: cell, swirl and piston.
fn stream(k: u32, c: Cyl, r: vec3<f32>, l: vec3<f32>) -> vec3<f32> {
    let m = F.motion[k];
    let half = sqrt(max(1.0 - r.y * r.y, 1e-4));
    let w = cell(vec2<f32>(clamp(0.5 + 0.5 * r.x / half, 0.0, 1.0), r.z)) * m.y;
    let height = roof_z(c, l.xy) - crown_z(c, length(l.xy));
    return vec3<f32>(w.x * 2.0 * half * c.dims.x - m.x * l.y, m.x * l.x, w.y * height + (1.0 - r.z) * F.cyl[k].w);
}

// Way done in `dt` by a jet of speed `v`, and what is left of its speed: it mixes over the length `reach`, dv/ds = -v/reach [S].
fn jet(v: f32, reach: f32, dt: f32) -> vec2<f32> {
    let x = 1.0 + v * dt / reach;
    return vec2<f32>(reach * log(x), v / x);
}

// Data colour of the duct gas at `s`: the colours follow the flow of the cells.
fn colour_at(pi: u32, s: f32) -> vec3<f32> {
    let i = pipes[pi].info;
    let x = clamp(s * i.z - 0.5, 0.0, i.z - 1.0);
    let a = u32(pipes[pi].size.y) + u32(i.y) + u32(x);
    let b = min(a + 1u, u32(pipes[pi].size.y + i.y + i.z) - 1u);
    return mix(flow[a].rgb, flow[b].rgb, fract(x));
}

fn beads() -> bool {
    return F.d.w > 1.5;
}

// Colour of a lit bead in gas at `t`: that of fresh gas, of warm, of hot, then of the flame [S].
fn heat(t: f32) -> vec3<f32> {
    let x = clamp((t - 330.0) / 520.0, 0.0, 1.0);
    let mid = F.colours[1].rgb;
    let hot = mix(F.colours[2].rgb, F.colours[3].rgb, smoothstep(1300.0, 2500.0, t));
    return select(mix(mid, hot, 2.0 * x - 1.0), mix(F.colours[0].rgb, mid, 2.0 * x), x < 0.5);
}

fn fuel_colour() -> vec4<f32> {
    if (beads()) {
        return vec4<f32>(F.d.z * F.colours[4].rgb, 1.0);
    }
    return select(vec4<f32>(F.d.z * vec3<f32>(1.0, 0.50, 0.06), 0.95), vec4<f32>(F.d.z * vec3<f32>(1.3), 0.8), F.d.w > 0.5);
}

// The new colour of a particle that had the colour `old`: nothing blinks, it comes and changes over a few images.
fn settle(old: vec4<f32>, now: vec4<f32>) -> vec4<f32> {
    // Slower when only a part of the time is shown: the state of the cylinder is another one at every image.
    // At once in a pause: only the settings change it then.
    let pace = select(clamp(F.a.x / max(F.f.x, 1e-12), 0.2, 1.0), 2.5, F.f.x <= 0.0);
    let a = clamp(now.a, old.a - 0.25, old.a + 0.25);
    return vec4<f32>(select(now.rgb, mix(old.rgb, now.rgb, 0.4 * pace), old.a > 0.0 && beads()), select(now.a, a, F.a.y > 0.5));
}

// A particle that leaves goes out where it was, in a few images.
fn leave(p0: Particle, old: vec4<f32>) -> Particle {
    var p = p0;
    p.color = vec4<f32>(old.rgb, select(0.0, max(old.a - 0.25, 0.0), beads()));
    p.vel = vec4<f32>(0.0, 0.0, 0.0, p.vel.w);
    return p;
}

// Colour of a particle in gas of temperature `t`, fuel and burned fractions `yf`, `yb`, of data
// colour `data`; `u` its own random number.
fn tint(t: f32, yf: f32, yb: f32, u: f32, data: vec3<f32>) -> vec4<f32> {
    let amb = F.d.z;
    if (F.d.w < 0.5) {
        return vec4<f32>(data * amb, 0.7);
    }
    if (beads()) {
        // As many beads of fuel as its share, 6 for 1 to be seen; the last ones turn little by little.
        let fuel = smoothstep(-0.01, 0.01, clamp(yf * 6.0, 0.0, 0.5) - 0.01 - fract(u * 57.31)) * f32(yf > 1e-3);
        return vec4<f32>(amb * mix(heat(t), F.colours[4].rgb, fuel * (1.0 - yb)), 1.0);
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

struct Place {
    p: vec3<f32>,
    ax: vec3<f32>,
};

fn centre(pi: u32, s: f32, o: vec2<f32>) -> Place {
    let x = clamp(s, 0.0, 1.0) * f32(NODES - 1u);
    let i = min(u32(x), NODES - 2u);
    let a = u32(pipes[pi].info.x) + i;
    let f = x - f32(i);
    // Smooth curve through the nodes (Catmull-Rom): no corner from one to the next.
    let n1 = nodes[a].p;
    let n2 = nodes[a + 1u].p;
    let t1 = select(0.5 * (n2 - nodes[max(a, 1u) - 1u].p), n2 - n1, i == 0u);
    let t2 = select(0.5 * (nodes[min(a + 2u, u32(pipes[pi].info.x) + NODES - 1u)].p - n1), n2 - n1, i == NODES - 2u);
    let f2 = f * f;
    let f3 = f2 * f;
    let c = (2.0 * f3 - 3.0 * f2 + 1.0) * n1 + (f3 - 2.0 * f2 + f) * t1 + (3.0 * f2 - 2.0 * f3) * n2 + (f3 - f2) * t2;
    let d = (6.0 * f2 - 6.0 * f) * (n1 - n2) + (3.0 * f2 - 4.0 * f + 1.0) * t1 + (3.0 * f2 - 2.0 * f) * t2;
    var r: Place;
    r.ax = normalize(d.xyz + vec3<f32>(0.0, 0.0, 1e-9));
    let n0 = mix(nodes[a].n.xyz, nodes[a + 1u].n.xyz, f);
    let n = normalize(n0 - r.ax * dot(n0, r.ax));
    r.p = c.xyz + (n * o.x + cross(r.ax, n) * o.y) * c.w;
    return r;
}

// Valve, counted from 1, that the particle of number `own` goes to at the end of the port `pi`; 0: none.
fn valve_of(pi: u32, own: f32) -> u32 {
    let size = pipes[pi].size;
    if (size.z == 0.0 || u32(size.w) / 2u >= u32(GAS.c.y)) {
        return 0u;
    }
    let side = u32(size.w) % 2u;
    var n = 0u;
    for (var v = 0u; v < u32(F.c.x); v += 1u) {
        n += u32(side_of(v) == side);
    }
    var pick = u32(own * f32(n));
    for (var v = 0u; v < u32(F.c.x); v += 1u) {
        if (side_of(v) == side) {
            if (pick == 0u) {
                return v + 1u;
            }
            pick -= 1u;
        }
    }
    return 0u;
}

// Those of the port go out along the way round the valve while those of the cylinder come up, and the other way round:
// at each place, there are as many of them.
const SHARED: f32 = 0.6;

// How much a particle of the cylinder is there at the fraction `s` of the way in; one of the port: the rest of 1.
fn relay(own: f32, s: f32) -> f32 {
    let at = 0.1 + (SHARED - 0.2) * fract(own * 313.7);
    return smoothstep(at - 0.1, at + 0.1, s);
}

// Temperature, fuel and burned fractions of the gas at the fraction `s` of the way into cylinder `k` on side `side`,
// from those of the port to those of the cylinder.
fn between(k: u32, side: u32, s: f32, inside: vec3<f32>) -> vec3<f32> {
    for (var pi = 0u; pi < u32(F.a.w); pi += 1u) {
        if (pipes[pi].size.z != 0.0 && u32(pipes[pi].size.w) == 2u * k + side) {
            return mix(cell_at(pi, select(0.0, 1.0, pipes[pi].size.z > 0.0)).yzw, inside, smoothstep(0.0, 1.0, s));
        }
    }
    return inside;
}

// Temperature, fuel and burned fractions at the local place `l` of cylinder `k`: burned behind the flame front.
fn charge(k: u32, c: Cyl, l: vec3<f32>) -> vec3<f32> {
    var yb = c.comp.z;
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
    return vec3<f32>(select(c.glow_u.w, c.glow_b.w, yb > 0.5), c.comp.y, yb);
}

fn local_of(c: Cyl, w: vec3<f32>) -> vec3<f32> {
    return vec3<f32>(dot(c.w0.xyz, w) + c.w0.w, dot(c.w1.xyz, w) + c.w1.w, dot(c.w2.xyz, w) + c.w2.w);
}

// Out of the port by its open valve: from the place where it is to the same one on the way round the valve.
fn go_round(p0: Particle, pi: u32, own: f32) -> Particle {
    var p = p0;
    let found = valve_of(pi, own);
    let k = u32(pipes[pi].size.w) / 2u;
    if (found == 0u || lift_of(k, found - 1u) <= 1e-4) {
        return p;
    }
    let g = F.valve[2u * found - 2u];
    let ax = F.valve[2u * found - 1u];
    let d = local_of(GAS.cyl[k], duct_place(pi, p.q.x, p.q.yz, own).p) - g.xyz;
    let e = across(ax.xyz);
    let flat = vec2<f32>(dot(d, e[0]), dot(d, e[1]));
    let inner = way(g.w, abs(ax.w), lift_of(k, found - 1u), 0.0, 0.0).x;
    let outer = way(g.w, abs(ax.w), lift_of(k, found - 1u), 0.0, 1.0).x;
    p.aux = vec4<f32>(0.0, atan2(flat.y, flat.x), clamp((length(flat) - inner) / max(outer - inner, 1e-6), 0.0, 1.0), f32(found));
    return p;
}

// Place in a duct. Near the valves the gas parts between the branches and goes round the stems, to
// where the way round the valve starts.
fn duct_place(pi: u32, s: f32, o: vec2<f32>, own: f32) -> Place {
    var r = centre(pi, s, o);
    let size = pipes[pi].size;
    if (size.z == 0.0 || F.c.x < 0.5) {
        return r;
    }
    let k = u32(size.w) / 2u;
    let found = valve_of(pi, own);
    if (found == 0u) {
        return r;
    }
    let at = found - 1u;
    let g = F.valve[2u * at];
    let ax = F.valve[2u * at + 1u];
    let left = select(s, 1.0 - s, size.z > 0.0) * size.x;
    let reach = min(2.4 * g.w, 0.6 * size.x);
    if (left >= reach) {
        return r;
    }
    let c = GAS.cyl[k];
    let rr = length(o);
    // Out from the centre line, in the frame of the valve.
    let e = across(ax.xyz);
    let out_w = r.p - centre(pi, s, vec2<f32>(0.0)).p;
    let out_l = vec3<f32>(dot(c.w0.xyz, out_w), dot(c.w1.xyz, out_w), dot(c.w2.xyz, out_w));
    let u2 = vec2<f32>(dot(out_l, e[0]), dot(out_l, e[1]));
    let dir = u2 / max(length(u2), 1e-7);
    let ring = mix(0.5 * abs(ax.w) + 0.02 * g.w, 0.40 * g.w, min(rr, 1.0));
    let l = g.xyz + ax.xyz * (0.45 * g.w + 0.7 * left) + e * (dir * ring);
    r.p = mix(to_world(c, l), r.p, smoothstep(0.0, reach, left));
    return r;
}

// ---- Fuel droplets ----

// Way of the tip of the spray at the age `t`, and its speed: linear until the jet breaks up, then as √t
// (form of Hiroyasu and Arai 1990; coefficients on the side of the processor).
fn penetration(o: vec4<f32>, t: f32) -> vec2<f32> {
    let broken = o.w * o.w / max(o.z * o.z, 1e-9);
    if (t < broken) {
        return vec2<f32>(o.z * t, o.z);
    }
    return vec2<f32>(o.w * sqrt(t), 0.5 * o.w / sqrt(max(t, 1e-9)));
}

fn turned(v: vec3<f32>, a: f32) -> vec3<f32> {
    return vec3<f32>(v.x * cos(a) - v.y * sin(a), v.x * sin(a) + v.y * cos(a), v.z);
}

fn hidden(p0: Particle) -> Particle {
    var p = p0;
    p.vel = vec4<f32>(0.0);
    p.color = vec4<f32>(0.0);
    return p;
}

// Fuel torn from the needle jet of a carburettor: dragged along by the air in half a millisecond, spread over the
// section within a diameter or so, gone after 5 to 13 cm, or a few milliseconds where the air stands still [S].
// Its aux: place it goes to in the section, own speed (m/s), way done (m); its life is what is left to evaporate.
fn torn(i: u32, p0: Particle, dt: f32) -> Particle {
    var p = p0;
    let own = f32(pcg(i * 2654435u + 7u) >> 8u) * (1.0 / 16777216.0);
    let reach = 0.05 + 0.08 * own;
    var time = dt;
    if (p.vel.w <= 0.0) {
        // The droplets are shared between the carburettors.
        let k = i % max(u32(F.e.y), 1u);
        if (rand() >= 0.5 * dt * F.spray[4u * k + 1u].x) {
            return hidden(p);
        }
        time = dt * rand();
        p.q = vec4<f32>(F.port[k].y, F.port[k].zw, F.port[k].x);
        p.aux = vec4<f32>(disc() * 0.8, 0.0, 0.0);
    }
    let pi = min(u32(p.q.w), max(u32(F.a.w), 1u) - 1u);
    let g = cell_at(pi, p.q.x);
    // Each its own way: some are slower, some spread sooner.
    let own_too = fract(own * 91.7);
    p.aux.z += (g.x * (0.65 + 0.4 * own_too) - p.aux.z) * (1.0 - exp(-time / 5e-4));
    let step = p.aux.z * time;
    let o = mix(p.q.yz, p.aux.xy + (disc() - p.aux.xy) * 0.2, 1.0 - exp(-abs(step) / mix(0.015, 0.09, fract(own * 517.3))));
    p.q = vec4<f32>(p.q.x + step / pipes[pi].size.x, o, p.q.w);
    let way_done = p.aux.w + abs(step) + 20.0 * time;
    p.aux.w = 0.0;
    p = pass_on(p);
    if (p.aux.w < 0.0 || way_done >= reach) {
        return hidden(p);
    }
    p.aux.w = way_done;
    let pj = u32(p.q.w);
    if (pj != pi) {
        p.aux.z = abs(p.aux.z) * select(-1.0, 1.0, p.q.x < 0.5);
    }
    let here = duct_place(pj, p.q.x, p.q.yz, own);
    p.vel = vec4<f32>(here.ax * p.aux.z, 1.0 - way_done / reach);
    p.pos = vec4<f32>(here.p, 0.0);
    p.color = fuel_colour();
    return p;
}

fn droplet(i: u32, p0: Particle, dt: f32) -> Particle {
    if (F.nozzle[0].w > 2.5 && F.a.y > 0.5) {
        return torn(i, p0, dt);
    }
    var p = p0;
    let ncyl = u32(GAS.c.y);
    let kind = u32(F.nozzle[0].w);
    let k = i % max(ncyl, 1u);
    if (ncyl == 0u || kind == 0u || F.a.y < 0.5) {
        return hidden(p);
    }
    let c = GAS.cyl[k];
    let own = f32(pcg(i * 2654435u + 7u) >> 8u) * (1.0 / 16777216.0);
    // The fast part of the spray is the last opening.
    let law = F.spray[4u * k + 2u];
    var time = dt;
    if (p.vel.w <= 0.0) {
        // Born at any instant of the step when the nozzle was open, as many as the fuel that came out.
        var born = false;
        for (var j = 0u; j < 2u; j += 1u) {
            let o = F.spray[4u * k + 2u * j];
            let last = max(o.y, 0.0);
            let first = min(o.x, F.f.x);
            if (!born && first > last && rand() < 1.5 * (first - last) * F.spray[4u * k + 2u * j + 1u].x) {
                born = true;
                time = min(mix(last, first, rand()), dt);
            }
        }
        if (!born) {
            return hidden(p);
        }
        p.vel.w = 1.0;
        let hole = floor(rand() * F.e.y);
        if (kind == 1u) {
            // Holes on a cone about the direction of the nozzle, each jet a narrow cone.
            let d = F.nozzle[1].xyz;
            let e = normalize(cross(vec3<f32>(0.0, 1.0, 0.0), d) + vec3<f32>(1e-6, 0.0, 0.0));
            let a = 6.2831853 * (hole + 0.5) / F.e.y;
            let ring = e * cos(a) + cross(d, e) * sin(a);
            let s = (disc() * 0.13);
            let dir = d * cos(F.e.z) + ring * sin(F.e.z);
            let side = normalize(cross(dir, d) + vec3<f32>(1e-6, 0.0, 0.0));
            p.aux = vec4<f32>(normalize(dir + side * s.x + cross(dir, side) * s.y), 0.0);
            p.q = vec4<f32>(F.nozzle[0].xyz, -1.0 - f32(k));
        } else {
            let at = F.port[k];
            p.aux = vec4<f32>(disc() * 0.55, 0.0, 0.0);
            p.q = vec4<f32>(at.y, at.zw, at.x);
        }
    }
    let size = 0.5 + own;
    let speed = penetration(law, max(p.aux.w, 0.0)).y;
    // Share of the motion of the gas in that of the droplet.
    let carried = clamp(1.0 - speed / max(law.z, 1.0), 0.0, 1.0);
    var world = vec3<f32>(0.0);
    var v = vec3<f32>(0.0);
    var rate = F.spray[4u * k + 3u].y / (size * size);
    if (p.q.w > -0.5) {
        // In the port, towards the valves.
        let pi = min(u32(p.q.w), max(u32(F.a.w), 1u) - 1u);
        let len = pipes[pi].size.x;
        let way_in = select(-1.0, 1.0, pipes[pi].size.z >= 0.0);
        let g = cell_at(pi, p.q.x);
        rate = 0.0;
        if (time > 0.0) {
            let done = penetration(law, p.aux.w + time).x - penetration(law, p.aux.w).x;
            p.q.x += (way_in * done + g.x * carried * time) / len;
            p.aux.w += time;
        }
        let end = select(0.0, 1.0, way_in > 0.0);
        let from_end = abs(end - p.q.x);
        if (way_in * (p.q.x - end) >= 0.0) {
            // At the valves: through one that takes gas in, or waiting on their backs.
            p.q.x = end;
            var into = 0u;
            var most = 0.0;
            for (var j = 0u; j < u32(F.c.x); j += 1u) {
                let f = valve_flow(k, j) * (0.5 + rand());
                if (side_of(j) == 0u && f > most) {
                    most = f;
                    into = j + 1u;
                }
            }
            if (into > 0u && time > 0.0) {
                // Down the valve it waited behind, if that one flows, on the side it was.
                let l = vec3<f32>(dot(c.w0.xyz, p.pos.xyz) + c.w0.w, dot(c.w1.xyz, p.pos.xyz) + c.w1.w, dot(c.w2.xyz, p.pos.xyz) + c.w2.w);
                var near = 1e9;
                for (var j = 0u; j < u32(F.c.x); j += 1u) {
                    let d = distance(l, F.valve[2u * j].xyz);
                    if (side_of(j) == 0u && valve_flow(k, j) > 0.0 && d < near) {
                        near = d;
                        into = j + 1u;
                    }
                }
                let e = across(F.valve[2u * into - 1u].xyz);
                let d = l - F.valve[2u * into - 2u].xyz;
                p.q.w = -1.0 - f32(k);
                p.aux = vec4<f32>(0.0, atan2(dot(d, e[1]), dot(d, e[0])), rand(), -f32(into));
                time *= rand();
            }
        }
        if (p.q.w > -0.5) {
            // The spray goes from the wall under the nozzle to the valves, opening as it goes.
            let at = F.port[k];
            let f = clamp(1.0 - from_end / max(abs(end - at.y), 1e-4), 0.0, 1.0);
            let o = at.zw * (1.0 - f) + p.aux.xy * min(1.5 * f, 1.0);
            let here = duct_place(pi, p.q.x, o * min(1.0, 0.95 / max(length(o), 1e-6)), own);
            world = here.p;
            v = here.ax * (way_in * speed + g.x * carried) * select(1.0, 0.0, p.q.x == end);
        }
    }
    if (p.q.w < -0.5) {
        var l = p.q.xyz;
        var vl = vec3<f32>(0.0);
        if (p.aux.w < 0.0) {
            let j = u32(-p.aux.w) - 1u;
            let g = F.valve[2u * j];
            let ax = F.valve[2u * j + 1u].xyz;
            let u = max(F.cyl[k][side_of(j)], 0.0);
            let s = p.aux.x + u * time / (WAY * g.w);
            if (s > 1.0) {
                l = contain(c, way_point(k, j, vec3<f32>(1.0, p.aux.yz)), vec3<f32>(0.0)).l;
                time = max(time - (1.0 - p.aux.x) * WAY * g.w / max(u, 1.0), 0.0);
                // From here on it goes with the gas.
                p.aux = vec4<f32>((across(ax) * vec2<f32>(cos(p.aux.y), sin(p.aux.y)) - ax) * 0.70710678, 0.02);
            } else if (time > 0.0 && lift_of(k, j) <= 1e-4) {
                return hidden(p);
            } else {
                p.aux.x = s;
                l = way_point(k, j, p.aux.xyz);
                vl = (way_point(k, j, p.aux.xyz + vec3<f32>(0.01, 0.0, 0.0)) - l) * (u / (0.01 * WAY * g.w));
            }
        }
        if (p.aux.w >= 0.0) {
            if (time > 0.0) {
                let done = penetration(law, p.aux.w + time).x - penetration(law, p.aux.w).x;
                let steps = clamp(ceil(done / 0.004), 1.0, 16.0);
                for (var j = 0.0; j < steps; j += 1.0) {
                    let to = l + p.aux.xyz * (done / steps);
                    l = contain(c, to, vec3<f32>(0.0)).l;
                    if (distance(l, to) > 1e-5) {
                        // On a wall: a film, that the gas drags along.
                        p.aux = vec4<f32>(p.aux.xyz * 0.1, p.aux.w);
                        break;
                    }
                }
                var eddy = p.eddy;
                l = contain(c, stir(k, c, to_rel(c, l), &eddy, time * carried), vec3<f32>(0.0)).l;
                p.eddy = eddy;
                p.aux = vec4<f32>(turned(p.aux.xyz, F.motion[k].x * time * carried), p.aux.w + time);
            }
            l = contain(c, l, vec3<f32>(0.0)).l;
            vl = p.aux.xyz * speed + stream(k, c, to_rel(c, l), l) * carried;
        }
        p.q = vec4<f32>(l, p.q.w);
        world = to_world(c, l);
        v = dir_world(c, vl);
    }
    if (p.q.w < -0.5) {
        // The flame and the burned gas take the last of them.
        let c = GAS.cyl[u32(-p.q.w - 0.5)];
        if ((c.state.x > 0.5 || c.comp.z > 0.5) && c.glow_b.w > 1000.0) {
            rate += 700.0;
        }
    }
    // Four revolutions at most on a cold wall.
    p.vel = vec4<f32>(v, p.vel.w - dt * max(rate, 1.5 / F.e.w));
    p.pos = vec4<f32>(world, 0.0);
    p.color = fuel_colour();
    return p;
}

@compute @workgroup_size(64)
fn step(@builtin(global_invocation_id) id: vec3<u32>) {
    let i = id.x;
    if (i >= u32(F.e.x)) {
        return;
    }
    rng = pcg(i ^ pcg(u32(F.a.y) * 0x9E3779B9u + 17u));
    var p = parts[i];
    var before = p.color;
    let dt = F.a.x;
    if (i >= u32(F.a.z)) {
        parts[i] = droplet(i - u32(F.a.z), p, dt);
        return;
    }
    let ncyl = u32(GAS.c.y);
    // By its own number, for it to stay where it is when there are more or fewer of them.
    let share = f32(pcg(i * 1597334677u + 3u) >> 8u) * (1.0 / 16777216.0);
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
    } else if (p.vel.w <= 0.0 && p.aux.w == 0.0) {
        if (in_cyl) { p = spawn_cyl(k0); } else { p = spawn_duct(i); }
        before.a = 0.0;
    }
    // It ages with the turns of the engine: not at all when that stands still.
    p.vel.w -= dt * F.b.z;
    var time_left = dt;
    if (!in_cyl && p.aux.w < 0.0 && before.a <= 0.0 && dt > 0.0) {
        p = enter_duct(p, own, dt);
        // At any instant of the step.
        time_left = dt * rand();
    }
    if (!in_cyl && p.aux.w < 0.0) {
        parts[i] = leave(p, before);
        return;
    }
    if (!in_cyl && p.aux.w > 0.0) {
        // Round the valve at the end of its port.
        let pi = u32(p.q.w);
        let size = pipes[pi].size;
        let k = u32(size.w) / 2u;
        let v = u32(p.aux.w) - 1u;
        if (size.z == 0.0 || v >= u32(F.c.x) || k >= ncyl) {
            p.aux.w = -1.0;
            parts[i] = leave(p, before);
            return;
        }
        let c = GAS.cyl[k];
        let len = WAY * F.valve[2u * v].w;
        let u = F.cyl[k][side_of(v)];
        p.aux.x += u * time_left / len;
        if (dt > 0.0 && (p.aux.x > SHARED || lift_of(k, v) <= 1e-4)) {
            p.aux.w = -1.0;
            parts[i] = leave(p, before);
            return;
        }
        if (p.aux.x >= 0.0) {
            parts[i] = round_valve(p, pi, own, before);
            return;
        }
        time_left = min(-p.aux.x * len / max(abs(u), 1e-3), time_left);
        // Up into the port, on the side of the stem where it is.
        let e = across(F.valve[2u * v + 1u].xyz) * vec2<f32>(cos(p.aux.y), sin(p.aux.y));
        let end = select(0.0, 1.0, size.z > 0.0);
        let mid = centre(pi, end, vec2<f32>(0.0)).p;
        let out = dir_world(c, e);
        let o = vec2<f32>(dot(out, centre(pi, end, vec2<f32>(1.0, 0.0)).p - mid), dot(out, centre(pi, end, vec2<f32>(0.0, 1.0)).p - mid));
        p.q = vec4<f32>(end, o / max(length(o), 1e-9) * mix(0.1, 0.93, p.aux.z), p.q.w);
        p.aux = vec4<f32>(0.0);
    }
    if (!in_cyl) {
        let pi = u32(p.q.w);
        let info = pipes[pi].info;
        let len = pipes[pi].size.x;
        let g = cell_at(pi, p.q.x);
        // 1/7th-power profile: slower at the wall, mean kept.
        let rr = min(length(p.q.yz), 0.97);
        let faster = 1.22 * pow(1.0 - rr, 1.0 / 7.0);
        // Cell by cell: the speed is not the same all along.
        let steps = clamp(ceil(abs(g.x) * faster * time_left * info.z / len), 1.0, 8.0);
        for (var j = 0.0; j < steps && p.q.x >= 0.0 && p.q.x <= 1.0; j += 1.0) {
            let half_way = p.q.x + 0.5 * cell_at(pi, p.q.x).x * faster * time_left / (steps * len);
            p.q.x += cell_at(pi, half_way).x * faster * time_left / (steps * len);
        }
        // Cross-stream mixing: eddies of a twentieth of the velocity, as long as the radius [S]. Still gas is not mixed.
        let turn = abs(g.x) / max(nodes[u32(info.x)].p.w, 1e-3);
        var eddy = p.eddy;
        var o = p.q.yz + clamp(0.05 * F.b.y * turn * swept(&eddy, 0.8 / max(turn, 1e-3), time_left).xy, vec2<f32>(-0.4), vec2<f32>(0.4));
        if (length(o) > 0.95) {
            o = o * (0.95 / length(o));
            eddy = vec4<f32>(-eddy.xyz, 1.0);
        }
        p.eddy = eddy;
        p.q.y = o.x;
        p.q.z = o.y;
        p = pass_on(p);
        if (p.aux.w < 0.0) {
            let pe = u32(p.q.w);
            if (pipes[pe].size.z != 0.0 && (p.q.x > 0.5) == (pipes[pe].size.z > 0.0) && F.c.x > 0.5) {
                // What is left of the step goes on round the valve.
                let over = max(p.q.x - 1.0, -p.q.x) * pipes[pe].size.x / max(abs(end_of(pe)[u32(p.q.x > 0.5)]) * faster, 1e-3);
                p.q.x = clamp(p.q.x, 0.0, 1.0);
                p = go_round(p, pe, own);
                if (p.aux.w > 0.0) {
                    let v = u32(p.aux.w) - 1u;
                    p.aux.x = max(F.cyl[u32(pipes[pe].size.w) / 2u][side_of(v)], 0.0) * min(over, time_left) / (WAY * F.valve[2u * v].w);
                    if (p.aux.x <= SHARED) {
                        parts[i] = round_valve(p, pe, own, before);
                        return;
                    }
                    p.aux.w = -1.0;
                }
            }
            if (p.aux.w < 0.0) {
                parts[i] = leave(p, before);
                return;
            }
        }
        let pj = u32(p.q.w);
        let at = duct_place(pj, p.q.x, p.q.yz, own);
        // Direction of the way, which bends towards the valves.
        let on = p.q.x + select(0.002, -0.002, p.q.x > 0.5);
        let ax = normalize((duct_place(pj, on, p.q.yz, own).p - at.p) * select(1.0, -1.0, p.q.x > 0.5) + at.ax * 1e-7);
        let h = cell_at(pj, p.q.x);
        p.pos = vec4<f32>(at.p, h.y);
        p.vel = vec4<f32>(ax * h.x, p.vel.w);
        p.color = settle(before, tint(h.y, h.z, h.w, own, colour_at(pj, p.q.x)));
    } else {
        let k = k0;
        let c = GAS.cyl[k];
        let fl = F.cyl[k];
        let rb = c.dims.x;
        let nv = u32(F.c.x);
        var time = dt;
        // Out of the engine: comes back with the gas that enters, as many as its volume.
        if (p.aux.w < 0.0 && before.a <= 0.0 && dt > 0.0) {
            var total = 0.0;
            for (var v = 0u; v < nv; v += 1u) {
                total += max(valve_flow(k, v), 0.0);
            }
            if (rand() < 3.0 * total * dt / F.c.z) {
                var x = rand() * total;
                for (var v = 0u; v < nv; v += 1u) {
                    let f = max(valve_flow(k, v), 0.0);
                    if (f > 0.0) {
                        p.aux.w = f32(v) + 1.0;
                        if (x < f) {
                            break;
                        }
                        x -= f;
                    }
                }
                p.aux = vec4<f32>(0.0, 6.2831853 * rand(), rand(), p.aux.w);
                p.vel.w = 0.3 + 0.7 * rand();
                time = dt * rand();
            }
        }
        if (p.aux.w < 0.0) {
            parts[i] = leave(p, before);
            return;
        }
        var l = vec3<f32>(0.0);
        var vl = vec3<f32>(0.0);
        if (p.aux.w > 0.0) {
            let v = u32(p.aux.w) - 1u;
            let g = F.valve[2u * v];
            let ax = F.valve[2u * v + 1u].xyz;
            let u = F.cyl[k][side_of(v)];
            let len = WAY * g.w;
            let s = p.aux.x + u * time / len;
            if (dt > 0.0 && (lift_of(k, v) <= 1e-4 && p.aux.x < 0.8 || s < 0.0)) {
                p.aux.w = -1.0;
                parts[i] = leave(p, before);
                return;
            }
            if (dt > 0.0 && (lift_of(k, v) <= 1e-4 || s > 1.0)) {
                // In the charge, along the 45° faces.
                l = way_point(k, v, vec3<f32>(1.0, p.aux.yz));
                time = max(time - max(1.0 - p.aux.x, 0.0) * len / max(u, 1.0), 0.0);
                let e = across(ax) * vec2<f32>(cos(p.aux.y), sin(p.aux.y));
                p.aux = vec4<f32>((e - ax) * 0.70710678 * max(u, 0.0), 0.0);
                p.q = vec4<f32>(to_rel(c, contain(c, l, vec3<f32>(0.0)).l), p.q.w);
            } else {
                p.aux.x = clamp(s, 0.0, 1.0);
                l = way_point(k, v, p.aux.xyz);
                vl = (way_point(k, v, p.aux.xyz + vec3<f32>(0.01, 0.0, 0.0)) - way_point(k, v, p.aux.xyz - vec3<f32>(0.01, 0.0, 0.0))) * (u / (0.02 * len));
            }
        }
        if (p.aux.w == 0.0) {
            var q = p.q.xyz;
            if (time > 0.0) {
                var eddy = p.eddy;
                l = stir(k, c, q, &eddy, time);
                var h = contain(c, l, p.aux.xyz);
                if (distance(h.l, l) > 1e-5) {
                    // Thrown back by the wall.
                    eddy = vec4<f32>(-eddy.xyz, 1.0);
                }
                p.eddy = eddy;
                // Jet of the valve it came through, in short steps along the walls.
                let speed = length(h.v);
                if (speed > 0.5) {
                    let steps = clamp(ceil(jet(speed, 0.7 * rb, time).x / (0.12 * rb)), 1.0, 12.0);
                    for (var j = 0.0; j < steps; j += 1.0) {
                        let v = length(h.v);
                        if (v < 0.5) {
                            break;
                        }
                        let done = jet(v, 0.7 * rb, time / steps);
                        h = contain(c, h.l + h.v / v * done.x, h.v * (done.y / v));
                    }
                }
                // Drawn to the open valves that let gas out: a sink, r² dr = -Q dt/2π.
                var best = 0.0;
                var to = 0u;
                for (var v = 0u; v < nv; v += 1u) {
                    let g = F.valve[2u * v];
                    let d = g.xyz - 0.5 * lift_of(k, v) * F.valve[2u * v + 1u].xyz - h.l;
                    let pull = -valve_flow(k, v) / max(dot(d, d), 1e-8);
                    if (pull > best) {
                        best = pull;
                        to = v;
                    }
                }
                p.aux = vec4<f32>(h.v, 0.0);
                if (best > 0.0) {
                    let g = F.valve[2u * to];
                    let ax = F.valve[2u * to + 1u].xyz;
                    let origin = g.xyz - 0.5 * lift_of(k, to) * ax;
                    let d = h.l - origin;
                    let r = length(d);
                    let r3 = r * r * r + 3.0 * valve_flow(k, to) * time / 6.2831853;
                    let gate = 0.60 * g.w;
                    // Close to the valve, by way of the nearest place of its rim: those under its head too.
                    let e = across(ax);
                    let turn = atan2(dot(d, e[1]), dot(d, e[0]));
                    let low = way_point(k, to, vec3<f32>(1.0, turn, 0.0));
                    let high = way_point(k, to, vec3<f32>(1.0, turn, 1.0));
                    let lane = clamp(dot(h.l - low, high - low) / max(dot(high - low, high - low), 1e-12), 0.0, 1.0);
                    let rim = mix(low, high, lane) - h.l;
                    let left = length(rim);
                    let reach = abs(F.cyl[k][side_of(to)]) * time;
                    let near = r3 < gate * gate * gate;
                    if (near && left > max(0.5 * reach, 0.0015)) {
                        // The gas gathers speed as it comes near: half that of the gap on the way [S].
                        h.l += rim * (0.5 * reach / left);
                        vl += rim * (0.5 * reach / (left * time));
                    } else if (near) {
                        // As far along as it can be in this step.
                        let far = min(0.5, reach / (WAY * g.w));
                        p.aux = vec4<f32>(1.0 - far * rand(), turn, lane, f32(to) + 1.0);
                        l = way_point(k, to, p.aux.xyz);
                        vl = (way_point(k, to, p.aux.xyz) - way_point(k, to, p.aux.xyz - vec3<f32>(0.02, 0.0, 0.0))) * (F.cyl[k][side_of(to)] / (0.02 * WAY * g.w));
                    } else {
                        h.l = origin + d * (pow(r3, 1.0 / 3.0) / r);
                        vl += d / r * valve_flow(k, to) / (6.2831853 * r * r);
                    }
                } else if (nv == 0u && fl.y < -2.0) {
                    // Two-stroke: towards the exhaust side [S].
                    let e = vec3<f32>(0.0, 0.0, 0.96) - q;
                    let r = max(length(e), 0.08);
                    q += e / r * min(-fl.y * time / rb * 0.10 / (r * r), 0.6);
                    h.l = to_local(c, q);
                    if (length(vec3<f32>(0.0, 0.0, 0.96) - q) < 0.14) {
                        h.l = to_local(c, spawn_cyl(k).q.xyz);
                    }
                }
                if (p.aux.w == 0.0) {
                    l = contain(c, h.l, vec3<f32>(0.0)).l;
                    p.q = vec4<f32>(to_rel(c, l), p.q.w);
                }
            } else {
                l = to_local(c, q);
            }
            if (p.aux.w == 0.0) {
                // Velocity for the trail: jet, cell, swirl and piston.
                vl += p.aux.xyz + stream(k, c, p.q.xyz, l) + F.b.y * F.motion[k].z * p.eddy.xyz;
            }
        }
        let world = to_world(c, l);
        var g = charge(k, c, l);
        var shown = 1.0;
        if (p.aux.w > 0.0) {
            g = between(k, side_of(u32(p.aux.w) - 1u), p.aux.x, g);
            // Without the port there is nothing to take over from.
            shown = select(relay(own, p.aux.x), 1.0, F.a.w < 0.5);
        }
        p.pos = vec4<f32>(world, g.x);
        p.vel = vec4<f32>(dir_world(c, vl), p.vel.w);
        var now = tint(g.x, g.y, g.z, own, F.tone[2u * k + u32(g.z > 0.5)].rgb);
        now.a *= shown;
        p.color = settle(before, now);
    }
    parts[i] = p;
}
