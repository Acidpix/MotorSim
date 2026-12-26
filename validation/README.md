# Validation against measured engines

Each folder holds the test of a production engine on a dynamometer and the same engine as a preset. The method, the results
and what they changed in the model are in `docs/ARCHITECTURE.md`, §39.

| Folder | Engine | Points | What it checks |
|---|---|---|---|
| `epa_inline4_2.0l_di` | 2014 Mazda SKYACTIV-G 2.0, 13:1 | 137 | reference engine, some values identified on it |
| `epa_v6_4.3l_di` | 2014 Chevrolet EcoTec3 4.3 V6 (LV3), 11:1 | 108 | another architecture, first compared blind |
| `epa_inline4_1.5l_di_turbo` | 2016 Honda 1.5 turbo (L15B7), 10.6:1 | 190 | high load, knock; the turbocharger itself is not simulated |
| `epa_inline6_3.0l_diesel` | 2015 BMW 3.0 turbo diesel (N57TU), 16.5:1 | 207 | diesel combustion, with and without recirculated gas |

```
cargo run --release -p sim-core --example validation                                  # the Mazda, one steady point out of three
cargo run --release -p sim-core --example validation -- engine=epa_v6_4.3l_di every=1 # all the points of the V6
cargo run --release -p sim-core --example validation -- motoring                      # friction from the motoring test
```

The options are listed at the top of `crates/sim-core/examples/validation.rs`.

## Files

- `steady_state.csv`: steady points (torque, fuel and air flow, pressures, spark or injection timing, lambda, cam phases,
  temperatures), converted to SI from the published workbooks. The BMEP is computed from the torque.
- `engine.toml`: the engine as a preset. Every value is marked: `[M]` maker's data or measurement, `[F]` secondary source,
  `[D]` deduced, `[E]` estimated.
- `test.toml`: how the comparison program reads the engine.
- Mazda only: `full_load.csv` (torque at full load, 36 speeds) and `motoring.csv` (torque without combustion, 37 speeds).

## Measurements

Tests of the US Environmental Protection Agency, or made for it. Work of the US government, public.
Source page: <https://www.epa.gov/vehicle-and-fuel-emissions-testing/benchmarking-advanced-low-emission-light-duty-vehicle-technology>.

> 2014 Mazda 2.0L SKYACTIV-G Engine Tier 2 Fuel - Test Data Package. Version 2018-02.
> 2014 Chevrolet 4.3L EcoTec3 LV3 Engine Tier 2 Fuel - Test Data Package. Version 2018-08.
> 2016 Honda 1.5L L15B7 Engine Tier 2 Fuel - Test Data Package. Version 2018-05.
> 2015 BMW 3.0L N57 Engine Diesel Fuel - Test Data Package. Version 2018-06.
> Ann Arbor, MI: US EPA, National Vehicle and Fuel Emissions Laboratory, National Center for Advanced Technology, 2018.

Papers of the same tests: SAE 2016-01-0565, 2016-01-1007 and 2017-01-1016 (Mazda), 2018-01-0319 (Honda).

Faults found in the measurements, and what is done about them:

- **Air meter** of the gasoline engines: it reads 3 to 11 % less than the fuel flow times lambda below 5 g/s. The reference air
  flow is the latter; the comparison also prints the former.
- **BMW, BMEP column**: computed with a displacement of 3.298 L instead of 2.993 L, so 9 % low. Recomputed from the torque.
- **BMW, cylinder pressure**: the recorded IMEP is lower than the BMEP, so the pressures read low. The IMEP is not used; the
  peak pressure is only a rough check. The angle of half the heat release depends much less on it.
- **Honda, turbine inlet pressure**: at some points it is lower than the pressure behind the turbine (static pressure in a
  fast flow).

## Engine geometry

- Mazda: workshop manual (extracts) and SAE papers of the maker.
- V6: [GM-EFI, LV3](https://gm-efi.com/a-closer-look-at-gms-4-3l-lv3-v6/). The centre of the cam lobes is not published: usual
  values.
- Honda: EPA report, SAE 2018-01-0319 (footnote 1: the effective strokes are measured at 1 mm of valve opening);
  [Motorreviewer](https://www.motorreviewer.com/engine.php?engine_id=136) and
  [Avtotachki](https://en.avtotachki.com/dvigateli-honda-l15a-l15b-l15c/) for the rod.
- BMW: EPA/FEV report and BMW's own training document
  [ST1306 N57TU Engine](https://bmwtechinfo.bmwgroup.com/tech_training_manual/ST1306%20N57TU%20Diesel%20Engine.pdf) (valves,
  lifts, valve timing).

## Values identified on measurements

| Value | Identified on | Checked on |
|---|---|---|
| Mazda: lift at which the manual gives the valve events (0.17 mm) and cam angles (+4.7° intake, −5.8° exhaust) | air flow of the 1750 rpm points | the other speeds |
| Mazda, V6, Honda: friction | motoring tests | the fired points |
| V6: angle of the cam at rest (4° earlier than usual) | air flow of 5 points under 4 bar, 1000 to 2000 rpm | the others |
| BMW: friction | fuel flow against load at each speed (Willans lines) | not independent of the consumption at low load |
| Honda: split of the valve durations (219° + 185°) and lengths of the ducts | air flow of 9 points | the 131 others above 1.5 bar |
| constant of the flame speed (0.84, published range 0.52 to 0.84) and turbulent Prandtl number of the developing flame (0.3, published range 0.3 to 1) | 12 points of the Mazda | the others, and the V6 and the Honda |
| constant of the mixing law of the diesel (2.5) | angle of half the heat release, 11 points without recirculated gas | the 196 others |

The V6 was compared blind first: the results with the usual cam centre, before anything was adjusted on its fired points, are
in the architecture document next to those with the identified one.

The estimated values that matter most are the lengths of the ducts, the volumes and the tumble of the ports: the makers did not
publish them.
