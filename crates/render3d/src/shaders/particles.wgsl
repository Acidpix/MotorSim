// Particles carried by the simulated flow. Prefixed by gas.wgsl.
//
// In the ducts a particle keeps its place along the pipe (fraction of the length) and in the
// section; it moves at the simulated 1D velocity with a turbulent velocity profile. In the
// cylinders (0D in the simulation) positions are relative to the space between crown and roof, by
// fraction of its volume along the radius, so they follow the piston and enter its bowl. They turn
// with the simulated swirl and tumble cell, and spread with the simulated eddy viscosity.
//
// Between the two they go round the head of an open valve, at the simulated speed, through the gap
// that its simulated lift leaves; the shape of that path and the decay of the jet beyond [S].

struct Particle {
    // duct: fraction of the length, place in the unit disc; cylinder: x/rb, y/rb, height fraction
    q: vec4<f32>,       // w: pipe index, or -1 - cylinder
    // world position, temperature
    pos: vec4<f32>,
    // world velocity, share of its life that is left
    vel: vec4<f32>,
    // rgb, opacity
    color: vec4<f32>,
    // cylinder: speed of the jet that carries it (local, m/s), or its way round a valve: fraction of the way in,
    // azimuth, place across the gap; w: 0 in the charge, k + 1 passing valve k, -1 out of the engine, unseen
    // duct: w -1 out of the pipes, unseen; k + 1 at its valve end, round valve k as above
    // Fuel droplets, in a duct or a cylinder: direction of their hole (local) or scatter in the section, and age (s);
    // a droplet passing valve k has -k - 1 there, and its way round it as above. In a cylinder their `q` is in metres.
    aux: vec4<f32>,
    // Its eddy: turbulent velocity over its simulated intensity, along x, y, z in a cylinder, in the section of a duct;
    // w: 1 once drawn.
    eddy: vec4<f32>,
};

struct Pipe {
    // first node, first cell, cell count, cumulated share of the particles
    info: vec4<f32>,
    // length, first data colour, valve end (1 right, -1 left, 0 none), 2 × cylinder + exhaust side
    size: vec4<f32>,
    // what the left and the right ends lead to: pipe (negative: none) and its end (0 left, 1 right)
    next: vec4<f32>,
};

struct Node {
    // centre, radius
    p: vec4<f32>,
    // unit normal of the frame
    n: vec4<f32>,
};

// Volumes and flows of a two-stroke cylinder, see particles_ported.wgsl.
struct Ported {
    // mass flows (kg/s): intake to crankcase, crankcase to cylinder, cylinder to exhaust; share of the crankcase gas in the ducts
    flow: vec4<f32>,
    // masses (kg): crankcase, cylinder, what stands for the outside; share of fresh charge in the cylinder
    mass: vec4<f32>,
    // speeds along the intake, the transfers, the exhaust passage; of the jets of the transfers (m/s)
    speed: vec4<f32>,
    // crankcase: temperature, fuel and burned fractions; share of fresh charge in the gas that leaves
    gas: vec4<f32>,
    // cylinder: temperature and fuel fraction of the fresh charge, temperature of the burned gas; burned fraction in the exhaust duct
    inside: vec4<f32>,
    // exhaust duct at the port: temperature; mean weight of the nearness to the port in the cylinder
    beyond: vec4<f32>,
    // data colours: crankcase, fresh charge, burned gas
    tone: array<vec4<f32>, 3>,
};

struct Flow {
    // simulated time step, step number, particle count, pipes
    a: vec4<f32>,
    // share in the cylinders, turbulence, share of a life that goes by in a second of simulated time, size (m)
    b: vec4<f32>,
    // number of valves, combustion shown, displacement (m³), emissivity of the hot particles
    c: vec4<f32>,
    // trail (simulated s), longest trail (m), ambient luminance, look (0: data colours, 1: real, 2: real with lit beads)
    d: vec4<f32>,
    // per cylinder: speed into it through the intake and the exhaust valves (negative: out), crank speed, crown speed
    cyl: array<vec4<f32>, 32>,
    // black-body radiance every 50 K from 500 K
    body: array<vec4<f32>, 72>,
    // data colours of each cylinder: unburned zone, burned zone
    tone: array<vec4<f32>, 64>,
    // per cylinder: swirl (rad/s), rate of the tumble cell Aπ/(BH) (1/s), turbulence intensity (m/s), eddy viscosity (m²/s)
    motion: array<vec4<f32>, 32>,
    // per valve: centre of the seat (local), head diameter; outward axis, stem diameter (negative: exhaust)
    valve: array<vec4<f32>, 24>,
    // lifts, three vectors of four valves per cylinder (m)
    lift: array<vec4<f32>, 96>,
    // all the particles, droplets last; holes of the nozzle, half angle of the ring they make (rad)
    e: vec4<f32>,
    // nozzle in a cylinder (local): tip and kind (0 none, 1 in the chamber, 2 in the port, 3 jet of a carburettor, in the first port; its flow is that of the first opening), direction of the spray; volume of the ducts (m³)
    nozzle: array<vec4<f32>, 2>,
    // nozzle in the port of each cylinder: pipe, fraction of its length, place in the section
    port: array<vec4<f32>, 32>,
    // two openings of the injector per cylinder: time since it opened and closed (s), speed before the break-up (m/s),
    // penetration over √t after it; then fuel flow over the most of one opening (1/s), evaporation rate (1/s)
    spray: array<vec4<f32>, 128>,
    // simulated time between the two images (s), of which `a.x` is shown: all of it, unless the gas goes too far;
    // two-stroke (0/1), its first way in the pipes (intake, transfers, exhaust), number of transfers
    f: vec4<f32>,
    // colours of the lit beads: fresh, warm, hot gas, flame, fuel
    colours: array<vec4<f32>, 5>,
    // two-stroke: radius of the webs, half width between them, crank axis in the frame of the gas, piston crown to its hollow (m)
    shape: vec4<f32>,
    ported: array<Ported, 32>,
};

const NODES: u32 = 64u;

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
