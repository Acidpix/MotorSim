// Particles carried by the simulated flow. Prefixed by gas.wgsl.
//
// In the ducts a particle keeps its place along the pipe (fraction of the length) and in the
// section; it moves at the simulated 1D velocity with a turbulent velocity profile. In the
// cylinders (0D in the simulation) positions are relative to the space between crown and roof, so
// they follow the piston; tumble and valve jets are illustrative [S].

struct Particle {
    // duct: fraction of the length, place in the unit disc; cylinder: x/rb, y/rb, height fraction
    q: vec4<f32>,       // w: pipe index, or -1 - cylinder
    // world position, temperature
    pos: vec4<f32>,
    // world velocity, life left (s of simulated time)
    vel: vec4<f32>,
    // rgb, opacity
    color: vec4<f32>,
};

struct Pipe {
    // first node, first cell, cell count, cumulated share of the particles
    info: vec4<f32>,
    // length
    size: vec4<f32>,
};

struct Node {
    // centre, radius
    p: vec4<f32>,
    // unit normal of the frame
    n: vec4<f32>,
};

struct Flow {
    // simulated time step, step number, particle count, pipes
    a: vec4<f32>,
    // share in the cylinders, turbulence, life (s of simulated time), size (m)
    b: vec4<f32>,
    // unused, combustion shown, unused; emissivity of the hot particles
    c: vec4<f32>,
    // trail (simulated s), longest trail (m), ambient luminance, real look (0: data colours)
    d: vec4<f32>,
    // mean place of the intake and exhaust valves in the head plane
    valves: vec4<f32>,
    // per cylinder: speed in through the intake, out through the exhaust, crank speed, crown speed
    cyl: array<vec4<f32>, 32>,
    // black-body radiance every 50 K from 500 K
    body: array<vec4<f32>, 72>,
    // data colours of each cylinder: unburned zone, burned zone
    tone: array<vec4<f32>, 64>,
};

const NODES: u32 = 32u;

fn pcg(v: u32) -> u32 {
    let s = v * 747796405u + 2891336453u;
    let w = ((s >> ((s >> 28u) + 4u)) ^ s) * 277803737u;
    return (w >> 22u) ^ w;
}

fn body_glow(t: f32) -> vec3<f32> {
    let x = clamp((t - 500.0) / 50.0, 0.0, 70.99);
    let i = u32(x);
    if (t < 500.0) {
        return vec3<f32>(0.0);
    }
    return mix(F.body[i].rgb, F.body[i + 1u].rgb, fract(x));
}
