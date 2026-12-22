# The atmosphere

How astra models the air a flight passes through, how that compares with the ISA and with RASAero II, and why high-altitude flights from a hot pad come out lower in astra than in RASAero II.

The code is in `kernel/src/sim/environment.rs`: `ExtendedIsa` (built from the pad conditions) and `AtmosphereProfile` (built from forecast levels), with RASAero II's own atmosphere for comparison flights in `kernel/src/sim/rasaero_air.rs`. The atmosphere is set by the flight's options, not by the aero model: choosing rasaeroA or any other model leaves it unchanged.

Every rasaeroA flight on this page also flies RASAero II's rail guide on its rail buttons (`railGuide: "rasaero"` in the flight's options), so that its drag matches RASAero II's. Without that option rasaeroA flies OpenRocket's rail buttons, and its flights come out higher: 10.8% above RASAero II on the median example, and over 30% on Qu8k and Proteus6 ([MODELS.md](MODELS.md)).

## The sources of air

1. **A forecast profile** (`AtmosphereProfile`). When the simulator loads an Open-Meteo forecast, it passes the 19 pressure levels desktop OpenRocket asks for, 1000 to 30 hPa (ground to about 24 km), each with its altitude, temperature and humidity. Between levels, temperature and humidity are linear and pressure is linear in its logarithm. Below the lowest level and above the highest, the profile follows the standard atmosphere's shape, scaled to match the profile at that level. With a profile the pad-only model below is not used at all.
2. **The pad conditions only** (`ExtendedIsa`). Given the site altitude, temperature, pressure and humidity, astra builds OpenRocket's extended ISA, sampled every 500 m and interpolated linearly, as desktop OpenRocket does.
3. **RASAero II's atmosphere** (`RasaeroAir`), only when the flight's options ask for it with `"atmosphere": "rasaero"`, and only on the rasaeroA aero model. It is for comparing astra with RASAero II, not for real flights: see [Flying RASAero II's atmosphere](#flying-rasaero-iis-atmosphere).

## The ISA

The International Standard Atmosphere is a fixed reference, an average of mid-latitude conditions:

- Sea level: 15°C (59°F), 101,325 Pa (29.92 inHg), dry air.
- The temperature falls 6.5°C per km (about 3.57°F per 1,000 ft) to −56.5°C at 11 km (36,089 ft).
- Above that, fixed temperatures and lapse rates layer by layer, to about 85 km.
- Altitudes are geopotential, and pressure follows from hydrostatics and the gas law.

Almost no real day matches it. The ISA has no way to take a measured pad reading.

## A standard day

A standard day is a day whose air is the ISA: at any site, the pad temperature and pressure are the ISA's values at the site's altitude, and the column above follows the ISA. It is a reference, not a forecast.

At a site h feet above sea level, below 11 km:

- Temperature: 59 − 0.0035662 · h °F (15°C less 6.5°C per km).
- Pressure: 101,325 · (1 − 2.25577 × 10⁻⁵ · h_m)^5.25588 Pa, with h_m the altitude in meters.

| Site altitude (ft) | Temperature | Pressure |
|---|---|---|
| 0 | 59.0°F (15.0°C) | 29.92 inHg (101,325 Pa) |
| 1,000 | 55.4°F (13.0°C) | 28.86 inHg (97,717 Pa) |
| 3,750 | 45.6°F (7.6°C) | 26.08 inHg (88,327 Pa) |
| 5,000 | 41.2°F (5.1°C) | 24.90 inHg (84,307 Pa) |

### Using it to take the atmosphere out of a comparison

When two programs build different air from the same pad reading, their flights differ for reasons that have nothing to do with the rocket. A standard-day pad removes that:

- From standard pad values, every pad-only model in this document builds the ISA or close to it: OpenRocket's extended ISA reproduces it exactly, and RASAero II's offsets are all zero, leaving only its fitted curves, within −1% to +3% of the ISA.
- Both programs then fly through the same air, so what is left of the difference is aerodynamics, mass, thrust and the flight itself.

How it is done in the RASAero II comparison:

1. Keep everything in the example file (design, motor, rail, site altitude) and set the wind to zero.
2. Set the pad temperature to 59 − 0.0035662 · altitude °F and the pad pressure to 0, which RASAero II reads as the standard pressure at the site.
3. Fly the file in RASAero II, and fly astra from RASAero II's own resulting pad pressure and temperature, so both start from identical values.
4. Compare the apogees. Comparing the as-flown and standard-day differences shows how much of a gap is the atmosphere.

A standard day is only a way to compare programs. It says nothing about how a real flight will go: for that, fly the real air (a forecast profile or a sounding).

## OpenRocket's extended ISA (astra)

It is the ISA with its first layer replaced, so that it can start from the pad reading:

1. **Below 11 km**, the temperature is a straight line from the pad temperature to the standard 216.65 K (−56.5°C) at 11 km, not the ISA's 6.5°C per km. The same line is carried down from the pad to sea level.
2. **Pressure** starts from the pad pressure instead of 101,325 Pa at sea level, and is integrated upward through that temperature line.

Everything else is the ISA: the layer altitudes, the temperatures and lapse rates from 11 to 85 km, geopotential altitude and the pressure equations. Above 11 km the temperatures are the standard ones, but pressure and density keep whatever ratio to standard they reached at 11 km.

With standard pad conditions it reproduces the ISA exactly, apart from the 500 m sampling (at most about 0.05% in pressure).

Starting from the pad reading is correct: those are measured values. The straight line to 11 km is a guess: one pad reading cannot say how deep the day's heat goes. A hot day often heats only the lowest one to three kilometers. When the heat is shallow, a warm pad leaves the air above 11 km too dense: on a pad 19 K above standard, about 5 to 7% too dense from 35,000 ft up. The model is physically consistent throughout: temperature, pressure and density obey the gas law and hydrostatics.

## RASAero II's atmosphere

RASAero II turns the pad conditions into three altitude offsets, one each for density, temperature and pressure. The density offset, for example, is (ρ_site / 0.002378 − 1) · (−40,000) ft. It then reads its own fitted curves at (height above the pad + offset), each with its own offset. Density comes from its own fit (exponential above 45,000 ft), not from pressure and temperature.

Two consequences:

- Density, temperature and pressure are shifted separately, so they do not satisfy the gas law together, and the speed of sound does not match the density.
- A hot pad has a positive density altitude, and the whole density curve slides up by it. The air is thinner than standard at every height, stratosphere included: about 0.88 to 0.94 of the ISA on Qu8k's pad.

With standard pad conditions the offsets are zero, and RASAero II's fitted curves are within −1% to +3% of the ISA in density, with about the same speed of sound.

## The hot-pad gap, measured on Qu8k

Qu8k is a RASAero II example: Derek Deville's rocket that won the Carmack Prize at Black Rock in 2011, about Mach 3.5 at burnout with most of its coast above 50,000 ft. Its example file launches from 3,750 ft at 80°F, 34°F (19 K) above standard.

Flown side by side with the rasaeroA aero model, at 8 to 10 s the two flights have the same speed (3,414 vs 3,404 ft/s) and the same CD (0.344 vs 0.346), but astra's drag force is 8% higher (1,088 vs 1,005 lbf). The difference is the air.

Density against the ISA at the same altitude above sea level:

| Altitude (ft) | astra / ISA | RASAero II / ISA | astra / RASAero II |
|---|---|---|---|
| 3,750 (pad) | 0.937 | 0.936 | 1.00 |
| 10,000 | 0.958 | 0.923 | 1.04 |
| 20,000 | 0.992 | 0.903 | 1.10 |
| 35,000 | 1.042 | 0.903 | 1.15 |
| 50,000 | 1.052 | 0.882 | 1.19 |
| 70,000 | 1.060 | 0.891 | 1.19 |
| 100,000 | 1.071 | 0.900 | 1.19 |

Up to about 20,000 ft nearly all of the gap is RASAero II thinning the air. Above about 35,000 ft about a third of it is astra's straight line to 11 km and two thirds are RASAero II's offsets.

The pad temperature moves RASAero II's apogee much more than astra's. Qu8k from a standard-day pad: RASAero II 111,204 ft (119,684 ft as flown), astra 109,358 ft (107,277 ft as flown).

## Flights from a standard-day pad

The high-altitude RASAero II examples, flown in both programs with the rasaeroA model as described in [Using it to take the atmosphere out of a comparison](#using-it-to-take-the-atmosphere-out-of-a-comparison). Differences are astra against RASAero II. These runs came before the comparison's other fixes (split thrust curves and a vertical rail), so they isolate the atmosphere and nothing else:

| Design | As flown | Standard day |
|---|---|---|
| Qu8k | −10.4% | −1.7% |
| Proteus6 | −9.6% | −2.5% |
| DontDebate | −8.4% | −1.8% |
| Kinsel | −6.0% | −1.0% |
| L500Roc | −4.0% | −0.2% |
| Full Metal Jacket1 | −2.2% | +1.9% |
| AeroPac | −2.4% | +8.9% |

On a standard day the atmospheres agree, and these flights land within −2.5% to +1.9%. AeroPac is the exception: it launches off a 7.64° rail, where astra's 6 DOF rocket turns over more slowly than RASAero II's 2 DOF point mass and flies higher. The hot pad had been hiding that. Full Metal Jacket1's +1.9% is its sparse thrust curve. Both are explained in [Flying RASAero II's atmosphere](#flying-rasaero-iis-atmosphere) below.

## Against the measured apogees

| Flight | Measured | RASAero II | astra (OpenRocket's extended ISA) |
|---|---|---|---|
| Qu8k (integrated accelerometer) | 121,478 ft | 119,684 (−1.5%) | 107,277 (−11.7%) |
| Proteus6 (integrated accelerometer) | 85,067 ft | 81,499 (−4.2%) | 73,687 (−13.4%) |

RASAero II's thinner air lands closer on both. On a standard day its Qu8k would be 8.5% low, so the match depends on thinning the air on a hot day. That does not settle which atmosphere is right: it is two flights, both apogees come from integrated accelerometers, and the example files ship with RASAero II and may have been set up to land near the flights. Physically, a hot pad at Black Rock cannot thin the stratosphere by 10%.

## How the three models compare

Judged as models of the air, OpenRocket's extended ISA is the most sound of the three. Its air is physically consistent, and its only error is the guess about how deep a hot day's heat goes. The plain ISA throws away the pad reading. RASAero II's air is not consistent with itself: its density, temperature and pressure do not obey the gas law together.

No pad-only model can know the air aloft on a non-standard day. Only data from above the pad can: the forecast profile, which astra flies whenever one is loaded, or a weather balloon sounding. For a flight above roughly 20,000 ft that profile is the input that matters; for lower flights and for standard days the pad-only models agree closely.

## Flying RASAero II's atmosphere

To compare the rasaeroA aero model with RASAero II at any pad conditions, not only on a standard day, astra carries a copy of RASAero II's atmosphere. A flight flies it when its options say `"atmosphere": "rasaero"`.

**What it computes.** From the pad's temperature and pressure: the pad's density by the gas law, then the density altitude, the temperature altitude and the pressure altitude. At each height above the pad it reads RASAero II's density, temperature and pressure fits, each at its own altitude plus that height, the speed of sound from the temperature, and the kinematic viscosity from RASAero II's fit against density altitude. RASAero II's Reynolds number uses that speed of sound and viscosity, so astra's friction does too. The air is dry: humidity is ignored.

**How it reaches the flight.** RASAero II's density, speed of sound and viscosity do not follow from its temperature and pressure, so the atmosphere hands them to the flight as given values (`GivenAir` in `kernel/src/aero/atmosphere.rs`). Every other atmosphere leaves them unset and works them out from temperature and pressure as before, so no other flight moves. The temperature and pressure are RASAero II's too: the flight records them, and the pressure feeds the nozzle-exit thrust correction.

**Its rules.**

- Only the rasaeroA aero model flies it. Any other model is refused with an error that says so, and the kernel refuses an options buffer that asks for it on a model without every rasaeroA term set.
- It cannot be combined with forecast levels.
- A pad temperature or pressure that is not given is RASAero II's own standard value at the site altitude.
- To match RASAero II's flight, ask for its rail guide too: `{"atmosphere": "rasaero", "railGuide": "rasaero"}`. Each is its own option, and either can be flown without the other.

**Where it differs from RASAero II.** RASAero II writes its troposphere pressure constant three ways (6.87535e-6, 6.8753e-6 and 6.8735e-6 per foot) and finds the pad's pressure altitude with a power that is not quite its fit's inverse. astra uses one constant and the exact inverse, so the pad's pressure reads back exactly; pressure moves by at most 0.05%. RASAero II also works in single precision. Against the Python port of RASAero II's atmosphere, from a standard pad and from Qu8k's, density and viscosity agree within 0.002% and the speed of sound within 0.0002%, up to 30 km.

**What it does to the comparison.** The RASAero II examples flown as their files set them up, with RASAero II's atmosphere in astra (astra against RASAero II):

| Design | With OpenRocket's extended ISA | With RASAero II's atmosphere |
|---|---|---|
| Qu8k | −10.4% | +0.5% |
| Proteus6 | −9.6% | −0.8% |
| DontDebate | −8.2% | −0.1% |
| Kinsel | −6.0% | +0.2% |
| L500Roc | −4.0% | +0.3% |
| Full Metal Jacket1 | −2.2% | +2.7% |
| AeroPac | −2.4% | +10.9% |

With the same air in both programs, the median over all 24 examples was +0.2%, and 19 were within ±0.8%. The other five were not the air:

- **Gibb and Rabia** flew launch shoes, which astra does not have. The comparison now turns each into a rail button of the same frontal area in both programs.
- **Full Metal Jacket 1 and 2** fly a thrust curve of only four points, where astra's motor mass (linear in time) and RASAero II's (by impulse) drift apart. The comparison now splits each curve into steps of at most 0.05 s.
- **AeroPac** flies off a 7.64° rail, where astra's 6 DOF and RASAero II's 2 DOF part ways. The comparison now flies both programs with the rail vertical, and records AeroPac on its own rail separately: there astra flies 10.6% higher.

With those three changes all 24 landed within −0.7% to +0.4%. Since then the rasaeroA model fixes RASAero II's square-fin friction, which moves Byrum, the one example with square fins, to −12.8%; the other 23 stay within −0.7% to +0.4%. See [MODELS.md](MODELS.md) (bug 11c) and DIVERGENCE.md ("astra's rasaeroA flights against RASAero II's").
