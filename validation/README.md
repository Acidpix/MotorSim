# Validation against a measured engine

`epa_inline4_2.0l_di/` holds the test of a production engine on a dynamometer and the same engine as a preset. The
method, the results and what they changed in the model are in `docs/ARCHITECTURE.md`, §39.

```
cargo run --release -p sim-core --example validation               # one steady point out of three
cargo run --release -p sim-core --example validation -- every=1    # all of them
cargo run --release -p sim-core --example validation -- motoring   # friction from the motoring test
```

## Measurements

2014 Mazda SKYACTIV-G 2.0 L (13:1, US version), tested by the US Environmental Protection Agency. Work of the US
government, public. The values come from the published workbooks, converted to SI; the BMEP is computed from the torque.

> 2014 Mazda 2.0L SKYACTIV-G Engine Tier 2 Fuel - Test Data Package. Version 2018-02. Ann Arbor, MI: US EPA, National
> Vehicle and Fuel Emissions Laboratory, National Center for Advanced Technology, 2018.

- `steady_state.csv`: 137 steady points (torque, fuel and air flow, manifold pressure, spark, lambda, cam phases,
  temperatures).
- `full_load.csv`: torque at full load, 36 speeds.
- `motoring.csv`: torque without combustion, throttle closed, 37 speeds.

Source page: <https://www.epa.gov/vehicle-and-fuel-emissions-testing/benchmarking-advanced-low-emission-light-duty-vehicle-technology>.
Papers of the same tests: SAE 2016-01-0565, SAE 2016-01-1007, SAE 2017-01-1016.

## Engine file

`engine.toml` marks the origin of every value: `[M]` maker's data or measurement, `[F]` secondary source (extracts of the
workshop manual), `[D]` deduced, `[E]` estimated.

Three values were identified on measurements, the others were not adjusted:

| Value | Identified on | Checked on |
|---|---|---|
| lift at which the manual gives the valve events (0.17 mm) | air flow of the 1750 rpm points | the other speeds |
| constant of the flame speed (0.70, published range 0.52 to 0.84) | consumption of the 1750 rpm points | the other speeds |
| speed terms of the friction | motoring test | the fired points |

The estimated values that matter most are the exhaust and intake lengths, the volume of the plenum and the tumble of the
ports: the maker did not publish them for this version.
