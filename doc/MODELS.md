# The aero models

astra has three aero models, chosen with `setAeroModel` or a flight's `aeroModel` option. On this page **RASAero II** is Rogers Aeroscience's program, and **rasaeroA** is astra's model built from it. This page explains what each one is, compares each with RASAero II and with measured flights on RASAero II's 24 example designs, says what the MMRocket model would have to change to match RASAero II, and lists what still differs between the rasaeroA model and RASAero II.

## What each model uses

Every piece of a flight, and where MMRocket's and rasaeroA's version of it comes from. "OpenRocket" means astra's port of desktop OpenRocket. "MMRocket" is one of the MMRocket term sets (`rogersKbf`, `supersonicAero`, `stubbyNoseFloor`), and rasaeroA, which includes those sets, keeps them wherever it does not replace them. Between Mach 0.9 and 1.05 every RASAero II term in rasaeroA runs in a straight line from its subsonic value to its supersonic one, as RASAero II joins them.

| Piece | MMRocket | rasaeroA |
|---|---|---|
| **Lift and CP** | | |
| Nose and transition lift, below Mach 1 | OpenRocket (Barrowman) | RASAero II's (Modified Barrowman: nose lift grows with the body tube behind it) |
| Nose and transition lift, above Mach 1 | MMRocket (nose lift growing with Mach) | RASAero II's supersonic charts |
| Body lift at angle of attack | OpenRocket (Galejs, crossflow coefficient 1.1) | RASAero II's (viscous crossflow by Mach, Reynolds number and length over diameter) |
| Fin lift, below Mach 1 | OpenRocket (compressible Barrowman slope) | RASAero II's (Modified Barrowman: incompressible slope) |
| Fin lift, Mach 1 to 1.5 | OpenRocket | RASAero II's supersonic charts |
| Fin lift, above Mach 1.5 | MMRocket (Busemann terms) | RASAero II's supersonic charts |
| Fins once the leading edge is supersonic | The linear fin above | RASAero II's modified Newtonian fin, where it lifts more |
| Fin CP | OpenRocket | RASAero II's |
| Fin-body carryover | MMRocket (Rogers' Kbf, NACA 1307 split, half for fins with no body behind them) | RASAero II's (full carryover) |
| Fin count factor | OpenRocket | RASAero II's for 3 to 8 fins, OpenRocket for other counts |
| Tube fins | OpenRocket | OpenRocket (RASAero II has none) |
| Roll forcing and roll damping | OpenRocket | OpenRocket |
| Pitch and yaw damping | OpenRocket plus MMRocket's linear damping moment | MMRocket |
| Static CP and CNa reported (`getStaticInfo`) | At zero angle of attack | At RASAero II's 4 degrees |
| **Drag** | | |
| Skin friction coefficient | OpenRocket (turbulent fit, `1 - 0.1 M^2` below Mach 0.9), MMRocket fit above Mach 3.5 | RASAero II's (laminar, transitional or turbulent, its roughness rule and its compressibility) |
| Body friction and form factor | OpenRocket (`1 + 1/(2F)`) | RASAero II's (`1 + 60/F^3 + 0.0025 F`) |
| Fin friction | OpenRocket plus MMRocket's fin interference drag | RASAero II's (profile drag, its rounded and square fin fits, interference friction) |
| Nose drag | OpenRocket, plus MMRocket's stubby nose floor, ogive wave drag (Fleeman) and joint slope | RASAero II's. Below Mach 0.9 there is no separate term: the nose's pressure drag is part of the body's form factor (`1 + 60/F^3 + 0.0025 F`). Above Mach 0.9: its wave drag fits and tip bluntness |
| Shoulder and boat tail drag | OpenRocket plus MMRocket's boat tail wave drag | RASAero II's (flare wave drag, boat tail drag) |
| Fin pressure drag | OpenRocket plus MMRocket section and transonic thickness drag | RASAero II's. Below Mach 0.9 there is no separate term: the fin's thickness drag is part of its friction (the `100 (t/c)^4` and thickness factor in its profile drag) and its base drag. Above Mach 0.9: thin-airfoil wave drag, leading-edge bluntness, Newtonian wedge drag |
| Body base drag | OpenRocket's `0.12 + 0.13 M^2` (below Mach 1) and `0.25 / M` (above), with four MMRocket changes: held at 0.136 below Mach 0.9 (NACA and NASA base measurements), at most `1.2 / M^2` above Mach 1, at least NASA TR R-100's measured values from Mach 1.3 to 4, and smaller behind a boat tail of 16° or less (by the cube of aft over fore radius) above Mach 1.05 | RASAero II's (Hoerner subsonic, its base pressure supersonic), held at no less than NASA TR R-100's measured values from Mach 1.3 to 4, as MMRocket is |
| Fin base drag (blunt trailing edge) | OpenRocket | RASAero II's |
| Rail buttons | OpenRocket | OpenRocket, or RASAero II's rail guide when the flight asks for `railGuide: "rasaero"` |
| Launch lugs | OpenRocket | OpenRocket |
| Tube fin drag | OpenRocket | OpenRocket |
| In-line pod bases | MMRocket | MMRocket |
| Drag at angle of attack (axial share) | OpenRocket | OpenRocket |
| Design keys `fullyTurbulent` and `tipRadius` | Ignored | RASAero II's turbulent boundary layer and blunt nose tip |
| **Flight** | | |
| Flight dynamics | OpenRocket 6 DOF | OpenRocket 6 DOF (RASAero II flies a 2 DOF point mass) |
| Atmosphere | A forecast profile, or OpenRocket extended ISA from the pad | A forecast profile, or OpenRocket extended ISA from the pad; or RASAero II's atmosphere when the flight asks for `atmosphere: "rasaero"` |
| Wind and turbulence | OpenRocket | OpenRocket |
| Mass, CG and inertia | OpenRocket | OpenRocket |
| Motor thrust and mass | OpenRocket (mass linear in time between curve points) | OpenRocket |
| Thrust curve point timing | MMRocket (from ignition) | MMRocket |
| Launch rail, staging, events and recovery | OpenRocket | OpenRocket |

## In short

- **OpenRocket** and **MMRocket** fly about 5% higher than RASAero II on a typical example, and up to 40 to 52% higher on supersonic ones. From Mach 2 up their drag is 14 to 31% below RASAero II's.
- **rasaeroA**, flying RASAero II's rail guide (`railGuide: "rasaero"`), matches RASAero II's drag, lift and CP on every example, and its flights land within −0.8% to +0.4% of RASAero II's on 23 of the 24. The 24th, Byrum, differs on purpose: the rasaeroA model fixes a RASAero II bug that Byrum's square fins trigger.
- **Against the measured apogees**, RASAero II and rasaeroA are off by about 6% on average, OpenRocket and MMRocket by about 11%. These are RASAero II's own example files, so this is evidence, not proof.
- **The largest single gap** between MMRocket and RASAero II is rail guide drag, which RASAero II puts at about 10 to 40 times what MMRocket gives rail buttons.

## The three models and RASAero II

| | What it is | Held to |
|---|---|---|
| **OpenRocket** (`openrocket`, the default) | astra's port of desktop OpenRocket Barrowman-based aerodynamics | desktop OpenRocket |
| **MMRocket** (`mmrocket`) | OpenRocket with three sets of terms replaced from mmrocket-sim: Rogers' fin-body interference (`rogersKbf`), supersonic aerodynamics (`supersonicAero`) and a floor for stubby noses (`stubbyNoseFloor`). These change lift and several drag terms: fin interference and section drag, base drag, wave drag and friction compressibility. Skin friction and rail button drag stay OpenRocket. | mmrocket-sim |
| **rasaeroA** (`rasaeroA`) | MMRocket with nine more sets of terms replaced by RASAero II's: its lift (crossflow, Modified Barrowman below Mach 1, supersonic charts, Newtonian fins) and its drag buildup (friction, form factor, base, nose, transitions, fins). Rail buttons keep OpenRocket's drag unless a flight asks for RASAero II's rail guide (`railGuide: "rasaero"`). RASAero II's bugs are fixed, not copied (see [RASAero II's bugs](#rasaero-iis-bugs-and-what-the-rasaeroa-model-does-with-them)). | RASAero II in its Modified Barrowman option |
| **RASAero II** | Rogers Aeroscience's program: its own aerodynamics, a point-mass flight and its own atmosphere | the reference on this page |

Each model replaces terms inside the same flight; none is a separate engine. The term sets and what each replaces are in `kernel/src/aero/models.rs` and in DIVERGENCE.md ("astra flies a rasaeroA model").

All three astra models fly the whole rocket in 6 DOF. RASAero II flies a point mass in the vertical plane in 2 DOF, always pointing along its path. On the rasaeroA model a flight may also fly RASAero II's atmosphere (`atmosphere: "rasaero"`), for comparing with RASAero II only ([ATMOSPHERE.md](ATMOSPHERE.md)).

## How they were compared

A comparison kept locally by the developer (not in this repository) flies RASAero II's 24 example designs in RASAero II itself and in astra. AeroPac is two-stage, so there are 25 stage configurations.

- **Aerodynamics:** sea level, Mach 0.1 to 5, at zero angle of attack and as RASAero II's "0 to 4 degree" figures, every coefficient on RASAero II's reference area. RASAero II runs in its Modified Barrowman option on every example, including the 22 saved in Barrowman.
- **Flights:** both programs fly each file's own motor (RASAero II's rasp.eng curves), launch site and wind. astra's weights and CGs are solved to RASAero II's. The OpenRocket and MMRocket models fly OpenRocket extended ISA from RASAero II's pad conditions; the rasaeroA model flies RASAero II's atmosphere, with RASAero II's rail guide (`railGuide: "rasaero"`) so that both programs have the same rail guide drag.
- **Three rules keep the comparison about the rocket** (DIVERGENCE.md, "astra's rasaeroA flights against RASAero II's"):
  - The two programs are compared with the launch rail vertical in both. This removes the difference between astra's 6 DOF and RASAero II's 2 DOF. Each file's own rail is flown too, for the comparison with measured apogees.
  - A launch shoe, which astra does not have, becomes a rail button of the same frontal area in both programs.
  - Each thrust curve segment is split into steps of at most 0.05 s, each step's mass by impulse, as RASAero II burns propellant.

## Aerodynamics against RASAero II

The median over the 25 configurations of astra minus RASAero II, shown as OpenRocket / MMRocket / rasaeroA. CD and CNa are in percent, CP in calibers (positive: astra's CP is farther aft).

| | M0.3 | M0.6 | M0.9 | M1.2 | M1.5 | M2 | M3 | M4 | M5 |
|---|---|---|---|---|---|---|---|---|---|
| CD power off | −10 / −1 / 0 | −12 / −13 / 0 | 0 / −21 / 0 | −10 / −5 / 0 | −17 / −7 / 0 | −24 / −14 / +1 | −29 / −24 / 0 | −28 / −29 / 0 | −25 / −31 / 0 |
| CNa, zero angle | −13 / −19 / 0 | −9 / −16 / 0 | −1 / −9 / 0 | +17 / +25 / 0 | +5 / +20 / 0 | −23 / +6 / 0 | −41 / −10 / 0 | −45 / −12 / 0 | −46 / −13 / 0 |
| CP, zero angle | +0.09 / −0.06 / 0.00 | +0.22 / +0.04 / 0.00 | +0.49 / +0.34 / 0.00 | +0.52 / +0.59 / 0.00 | +0.60 / +0.81 / 0.00 | −0.28 / +0.52 / 0.00 | −1.25 / +0.11 / 0.00 | −1.48 / +0.01 / 0.00 | −1.88 / −0.36 / 0.00 |
| CNa, 0 to 4 degrees | −9 / −16 / 0 | −7 / −13 / 0 | +1 / −6 / 0 | +19 / +52 / 0 | +12 / +27 / 0 | −13 / +15 / 0 | −21 / +7 / 0 | −21 / +15 / 0 | −18 / +18 / 0 |
| CP, 0 to 4 degrees | −0.19 / −0.28 / 0.00 | −0.05 / −0.14 / 0.00 | +0.28 / +0.11 / 0.00 | +0.43 / +0.80 / 0.00 | +0.48 / +0.88 / 0.00 | −0.53 / +0.33 / 0.00 | −1.66 / −0.23 / 0.00 | −1.91 / −0.32 / 0.00 | −1.93 / −0.39 / 0.00 |

- **OpenRocket** has less drag than RASAero II almost everywhere, by 10 to 30% above Mach 1. Supersonic, its lift falls well short (CNa −41% at Mach 3) and its CP sits more than a caliber forward.
- **MMRocket** closes most of OpenRocket supersonic lift and CP gap above Mach 2, but its drag is lower still at high Mach (−31% at Mach 5). Below Mach 1 its lift is 9 to 19% low. Between Mach 1 and 1.5 its lift is 20 to 50% high and its CP up to 0.9 caliber aft.
- **rasaeroA** matches RASAero II at every Mach on every configuration but one, with a worst CP difference of 0.01 caliber. The exception is Byrum, the one example with square fins: its subsonic drag is 42% higher at Mach 0.3 and 8% higher at Mach 0.6, because the rasaeroA model fixes RASAero II's square-fin friction (bug 11c below). Around Mach 2 its drag is up to 1% higher on most configurations, because rasaeroA holds supersonic base drag at no less than NASA TR R-100's measurements (see [what still differs](#the-rasaeroa-model-against-rasaero-ii-what-still-differs)).

## Flights against RASAero II

Apogee, with the rail vertical in both programs:

| Design | RASAero II (ft) | OpenRocket | MMRocket | rasaeroA |
|---|---|---|---|---|
| AeroPac104KStageOne&Two-2 | 148,432 | −24.8% | −5.9% | +0.0% |
| Blister | 8,301 | +10.4% | +9.5% | +0.3% |
| Byrum | 5,281 | +23.7% | +22.6% | −12.8% |
| CalIsp1 | 3,890 | +5.6% | +3.1% | +0.1% |
| CalIsp2 | 3,962 | +5.8% | +3.6% | +0.1% |
| CalIsp3 | 3,890 | +5.6% | +3.2% | +0.1% |
| CalIsp4 | 4,862 | +5.6% | +7.7% | +0.1% |
| CalIsp5 | 4,851 | +5.7% | +6.7% | +0.1% |
| CancerDescending | 6,328 | +5.2% | +2.8% | +0.2% |
| DontDebateThisN5800MinDia | 62,197 | +2.5% | −6.8% | −0.4% |
| EZI65-1 | 4,214 | +12.7% | +11.1% | +0.2% |
| Full Metal Jacket1 | 38,772 | +0.4% | −1.8% | +0.1% |
| Full Metal Jacket2 | 32,548 | −3.0% | −5.9% | −0.1% |
| Gibb | 4,324 | +2.5% | +0.1% | +0.2% |
| IonDrive | 8,642 | −7.4% | −7.9% | +0.2% |
| Kinsel_P4935_A-601_Rocket | 41,098 | +52.2% | +40.2% | +0.1% |
| L500Roc | 26,509 | −5.3% | −11.6% | +0.1% |
| Proteus6 | 81,728 | +10.4% | +22.9% | −0.8% |
| Qu8k | 120,155 | +33.6% | +18.8% | +0.3% |
| Rabia-ShortFinCan | 10,225 | +10.8% | +12.1% | +0.4% |
| Rabia | 12,575 | +12.3% | +12.1% | +0.4% |
| Raven | 9,332 | +29.3% | +28.4% | +0.3% |
| Thunder&Lightning | 3,989 | +8.1% | +5.3% | +0.2% |
| Torrent | 13,717 | +3.0% | +4.0% | −0.0% |

| | Median | Mean absolute | Range |
|---|---|---|---|
| OpenRocket | +5.7% | 11.9% | −24.8% to +52.2% |
| MMRocket | +4.7% | 10.6% | −11.6% to +40.2% |
| rasaeroA | +0.1% | 0.7% | −12.8% to +0.4% |

The OpenRocket and MMRocket models' largest differences are on the supersonic flights (Kinsel, Qu8k, Raven, Proteus6), where their drag and lift are furthest from RASAero II's. Three of those (Qu8k, Kinsel, Proteus6) also launch from hot pads, where OpenRocket extended ISA is up to 19% denser aloft than RASAero II's air ([ATMOSPHERE.md](ATMOSPHERE.md)). That pulls these two models lower, so on those flights their aerodynamic gap is larger than the table shows.

## Flights against the measured apogees

Each file's own rail, as the real flight used it. The measured apogees are the ones the example files record in their comments (barometric, GPS, optical and integrated accelerometer).

| Design | Measured (ft) | RASAero II | OpenRocket | MMRocket | rasaeroA |
|---|---|---|---|---|---|
| AeroPac104KStageOne&Two-2 | 104,659 | +9.0% | −10.2% | +13.5% | +20.6% |
| Blister | 9,026 | −8.0% | +1.6% | +0.7% | −7.7% |
| Byrum | 5,732 | −7.9% | +13.9% | +12.9% | −19.6% |
| CalIsp1 | 3,964 | −2.2% | +3.3% | +0.9% | −2.0% |
| CalIsp2 | 3,837 | +2.9% | +8.9% | +6.7% | +3.1% |
| CalIsp3 | 3,710 | +4.5% | +10.5% | +7.9% | +4.7% |
| CalIsp4 | 5,085 | −4.7% | +0.7% | +2.7% | −4.5% |
| CalIsp5 | 4,930 | −1.9% | +3.7% | +4.8% | −1.7% |
| CancerDescending | 6,188 | +2.3% | +7.5% | +5.1% | +2.4% |
| DontDebateThisN5800MinDia | 56,573 | +9.6% | +12.3% | +2.1% | +9.1% |
| EZI65-1 | 3,965 | +6.3% | +19.8% | +18.1% | +6.5% |
| Full Metal Jacket1 | 37,981 | +2.1% | +2.5% | +0.3% | +2.2% |
| Full Metal Jacket2 | 30,038 | +8.4% | +5.1% | +2.0% | +8.3% |
| Gibb | 3,913 | +10.5% | +13.2% | +10.6% | +10.7% |
| IonDrive | 8,027 | +7.7% | −0.2% | −0.9% | +7.8% |
| Kinsel_P4935_A-601_Rocket | 42,771 | −3.9% | +46.3% | +34.7% | −3.8% |
| L500Roc | 24,771 | +7.0% | +1.3% | −5.4% | +7.2% |
| Proteus6 | 85,067 | −4.2% | +5.9% | +17.7% | −5.0% |
| Qu8k | 121,478 | −1.5% | +31.7% | +17.1% | −1.1% |
| Rabia-ShortFinCan | 10,584 | −3.4% | +7.0% | +8.3% | −3.0% |
| Rabia | 12,745 | −1.3% | +10.8% | +10.7% | −1.0% |
| Raven | 8,815 | +5.9% | +36.9% | +36.0% | +6.2% |
| Thunder&Lightning | 3,577 | +11.5% | +20.5% | +17.5% | +11.8% |
| Torrent | 12,807 | +7.1% | +10.4% | +11.4% | +7.1% |

| | Mean absolute | Median | Worst |
|---|---|---|---|
| RASAero II | 5.6% | +2.6% | +11.5% (Thunder&Lightning) |
| OpenRocket | 11.9% | +8.2% | +46.3% (Kinsel) |
| MMRocket | 10.3% | +8.1% | +36.0% (Raven) |
| rasaeroA | 6.5% | +2.8% | +20.6% (AeroPac) |

- **rasaeroA** lands where RASAero II does, because it reproduces RASAero II's aerodynamics. Its two large misses are AeroPac and Byrum. AeroPac flies off a 7.64° rail, where astra's 6 DOF rocket turns over more slowly than RASAero II's 2 DOF point mass. Byrum's square fins get the friction that RASAero II gives them only above Mach 1.05 (bug 11c below).
- **OpenRocket and MMRocket** land within a few percent of the measured apogee on several flights (Blister, CalIsp1, CalIsp4, Full Metal Jacket1, IonDrive, L500Roc). Their largest misses are the supersonic flights: Kinsel (Mach 1.9), Qu8k (3.5), Raven (1.1) and Proteus6 (2.8). MMRocket overshoots all four by 17 to 36%; OpenRocket overshoots three of them by 32 to 46%. The atmosphere does not explain this: on those pads their air is denser than RASAero II's, which should make them fly lower, not higher.
- **rasaeroA's column flies RASAero II's rail guide** (`railGuide: "rasaero"`), as everywhere in this comparison. With its default, OpenRocket's rail buttons, it misses by 14.7% on average (see item 1 under [What MMRocket would change](#what-mmrocket-would-change-to-match-rasaero-ii)).
- **These are RASAero II's own example files**, which may have been set up to fly close to the real flights. The match against measured apogees is a check, not a proof.

## What MMRocket would change to match RASAero II

This section is for the mmrocket-sim developers. Each item says what MMRocket does now, what RASAero II does, how much it moves the numbers, and which rasaeroA term set in astra already does it (in `kernel/src/aero/rasaero.rs`, `fin.rs`, `body.rs` and `tube_fin.rs`).

The eight items below are the ones that move MMRocket's numbers furthest from RASAero II's. Each says where MMRocket's version comes from; rasaeroA uses RASAero II's for all eight (see [What each model uses](#what-each-model-uses)).

### Drag, by term

Medians over the configurations, as RASAero II / MMRocket, on the reference area:

| Term | M0.6 | M0.9 | M1.2 | M2 | M5 |
|---|---|---|---|---|---|
| Rail guides | 0.108 / 0.003 | 0.161 / 0.004 | 0.130 / 0.005 | 0.096 / 0.008 | 0.096 / 0.010 |
| Body friction (with RASAero II's form drag) | 0.240 / 0.220 | 0.228 / 0.198 | 0.195 / 0.184 | 0.143 / 0.146 | 0.064 / 0.063 |
| Fin friction | 0.100 / 0.080 | 0.119 / 0.072 | 0.100 / 0.067 | 0.076 / 0.053 | 0.034 / 0.023 |
| Body base | 0.056 / 0.136 | 0.057 / 0.136 | 0.205 / 0.208 | 0.144 / 0.148 | 0.050 / 0.048 |
| Fin pressure | 0.000 / 0.001 | 0.000 / 0.004 | 0.001 / 0.066 | 0.047 / 0.062 | 0.037 / 0.027 |
| Nose | 0.000 / 0.000 | 0.000 / 0.006 | 0.062 / 0.088 | 0.052 / 0.053 | 0.044 / 0.040 |
| Total | 0.493 / 0.474 | 0.534 / 0.467 | 0.777 / 0.701 | 0.610 / 0.508 | 0.376 / 0.247 |

Below Mach 1 the totals look close only because two errors cancel: MMRocket's rail guide drag is about 0.1 too low and its base drag about 0.08 too high.

In order of how much each moves the drag:

1. **Rail guide drag.** *Source in MMRocket: OpenRocket, unchanged.* OpenRocket rail button drag comes to about 0.003 to 0.010. RASAero II treats the buttons as one rail guide with a drag coefficient of 5.04 at rest, rising to 5.625 past Mach 1.8, on the guide's own frontal area: 0.10 to 0.16 here. This is the largest gap at every Mach, and about two thirds of the gap at Mach 5. astra: `rasaeroRailGuide`, which rasaeroA flies only when a flight's or a sweep's options ask for `railGuide: "rasaero"`.

   Which is right? Per unit of frontal area, OpenRocket is the better physics: a short cylinder in crossflow has a drag coefficient of about 1.2, less inside the boundary layer, and OpenRocket accounts for both. RASAero II's 5.04 is about four times that, and its code gives no reason for the factor of 4.5. But the flights favor RASAero II's. rasaeroA against the measured apogees, with OpenRocket's buttons (its default) and with RASAero II's rail guide (`railGuide: "rasaero"`), everything else unchanged:

   | | Mean absolute | Median |
   |---|---|---|
   | RASAero II | 5.6% | +2.6% |
   | rasaeroA, RASAero II's rail guide (`railGuide: "rasaero"`) | 6.5% | +2.8% |
   | rasaeroA, OpenRocket's buttons (the default) | 14.7% | +11.6% |

   With OpenRocket buttons rasaeroA flies above the measured apogee on 23 of the 24 flights, by up to 33% (Proteus6), and is worse than MMRocket (10.3%). Only Blister (−7.7% to +1.9%) and Byrum (−19.6% to −14.7%) get closer. The four designs without rail guides (DontDebateThisN5800MinDia, L500Roc and the two Full Metal Jackets) do not move. So RASAero II's rail guide term is most likely a calibration: it carries drag that no model counts on a real rocket (fillets, paint, screws, fin misalignment, the buttons' standoffs) and books it to the rail guides. These are RASAero II's own example files, so this is evidence, not proof.
2. **Subsonic base drag.** *Source in MMRocket: its own (`rogersKbf`), on top of OpenRocket.* OpenRocket base drag `0.12 + 0.13 M^2` is capped at 0.136, a level taken from NACA and NASA base measurements, up to Mach 0.9. That is about 2.4 times RASAero II's, which uses Hoerner's `0.029 / sqrt(CD_f)`, with CD_f the body's friction and form drag on the base area. Above Mach 1 the two agree. Change this together with item 1; changing either alone makes the subsonic total worse. astra: `rasaeroBaseDrag`.
3. **Fin friction.** *Source in MMRocket: OpenRocket friction plus its own fin interference drag (`rogersKbf`, `supersonicAero`).* It is 20 to 40% below RASAero II's from Mach 0.6 up. OpenRocket alone is lower still, a third to a half of RASAero II's. RASAero II uses a profile drag `2 Cf (1 + a t/c + 100 (t/c)^4)` on the fin's own Reynolds number, its own fits for rounded and square fins, a Mach and sweep factor, and friction on the panel continued into the body to the axis. astra: `rasaeroFriction`.

   RASAero II has no separate fin pressure drag below Mach 0.9: the `a t/c + 100 (t/c)^4` part of its profile drag is the section's subsonic form and pressure drag. OpenRocket books that drag separately, on the leading and trailing edges, growing as `(1 - M^2)^-0.417 - 1`. Added on top of RASAero II's profile drag it would count the same drag twice: about 0.002 more at Mach 0.3, 0.009 at Mach 0.6 and 0.045 at Mach 0.9 (medians over the examples).

   Which is right? For most fins, rounded or airfoiled, RASAero II's. Its profile drag is the standard wing form factor in aircraft design (Raymer, from Hoerner's section data): below the transonic range a streamlined section's pressure drag comes from its boundary layer, so it scales with friction and thickness. OpenRocket's edge drag rises 25 times from Mach 0.3 to 0.9, where a 3 to 6% thick section holds nearly flat drag until its drag divergence Mach, about 0.85 or higher; MMRocket's own code calls it "a spurious early transonic rise". For square-edged fins neither is clearly right. A square edge is a blunt face, so OpenRocket's stagnation drag on the edge's frontal area is the more physical form, while RASAero II covers square fins with an empirical 2.7 times friction factor. Byrum is the only example with square fins, and one flight does not settle it: against its measured apogee RASAero II is −7.9%, rasaeroA −19.6% and OpenRocket +13.9%.
4. **Body friction below Mach 1.** *Source in MMRocket: OpenRocket, unchanged.* It runs 4% low at Mach 0.3, 8% at Mach 0.6 and 13% at Mach 0.9. Two things differ. OpenRocket body correction is `1 + 1/(2F)`, where RASAero II uses the form factor `1 + 60/F^3 + 0.0025 F` (F is the length over the diameter); at F = 10 that is 1.050 against 1.085. And OpenRocket lowers its friction coefficient by `1 - 0.1 M^2` below Mach 0.9, about 8% at Mach 0.9, where RASAero II does not. The first is most of the gap at Mach 0.3, the second most of its growth with Mach. Above Mach 1 the two agree. Neither side is right on both counts. RASAero II's form factor is the better established one: it is the standard form factor for streamlined bodies in aircraft design (Raymer, from Hoerner's data), where OpenRocket is a simpler rule from Barrowman. OpenRocket Mach correction is the one closer to physics: turbulent skin friction does fall with Mach as the air at the wall heats and thins (about 7% by Mach 0.9), and RASAero II leaves that out below Mach 1.05. astra: `rasaeroFriction`.
5. **Transonic fin and nose drag.** *Source in MMRocket: its own (`supersonicAero`), replacing OpenRocket.* At Mach 1.2 MMRocket's fin pressure drag is 0.066 where RASAero II's is 0.001 (OpenRocket is 0.041), and its nose drag is 0.088 against RASAero II's 0.062 (OpenRocket 0.135). RASAero II joins its subsonic and supersonic values with a straight line from Mach 0.9 to 1.05, and ramps fin wave drag up from the section's onset Mach to the Mach where its leading edge goes sonic. Above Mach 3, MMRocket's fin pressure drag is the lower one. astra: `rasaeroFinPressure`, `rasaeroNoseWave`, `rasaeroTransitions`.

   Both use the same theory for fin wave drag, thin-airfoil `K (t/c)^2 / β`. They differ in where it starts:

   | | MMRocket (`thicknessWave`) | RASAero II |
   |---|---|---|
   | Starts | Mach 0.9, every fin | `0.9 / sqrt(cos Λ)`, Λ the sweep of the fin's thickest line |
   | Full strength | Mach 1.05, every fin, then lowered behind a subsonic edge by its sweep relief (`thicknessWaveSweepFactor`) | `1 / cos Λ_LE`, where the leading edge goes supersonic |
   | Between | smooth rise to a peak at Mach 1.05 | rise as `((M^2 - M_c^2) / (M_le^2 - M_c^2))^1.5` |
   | Near Mach 1 | capped by transonic similarity (Liepmann & Roshko, Ashley & Landahl) | no cap; the straight line from Mach 0.9 to 1.05 hides it |

   Why MMRocket differs: RASAero II is closed source, and mmrocket-sim cites only its Users Manual, for the Mach 0.9 and 1.05 band limits. mmrocket-sim tuned its fin wave drag against ARCAS (NASA TN D-4013 and D-4014), whose total drag it read 0.055 to 0.181 low from Mach 1.0 to 1.2, and against the Army-Navy Basic Finner, whose fins are unswept. On RASAero II's examples, most of which have swept fins, its peak at Mach 1.05 overshoots RASAero II's.

   **Tested: RASAero II's onset and ramp in MMRocket.** A temporary build of astra's MMRocket model took RASAero II's onset and ramp in place of `thicknessWave`'s and kept MMRocket's similarity cap. It was scored against mmrocket-sim's measured anchors (its `validation/anchors.json`, drag rows on the finned test rockets, as its `score.mjs` scores them; the unchanged model reproduces mmrocket-sim's own numbers) and flown on RASAero II's examples. Keeping or dropping MMRocket's sweep relief on top made no difference worth reporting.

   | | MMRocket now | With RASAero II's onset and ramp |
   |---|---|---|
   | Fin pressure drag, median, Mach 1.2 / 1.5 / 2 (RASAero II: 0.001 / 0.008 / 0.047) | 0.066 / 0.069 / 0.062 | 0.005 / 0.009 / 0.032 |
   | Measured drag gates passed (125 on the finned test rockets) | 33 | 34 |
   | NASA TR R-100 finned bodies, Mach 0.94 to 1.3 | 0.01 to 0.06 too high | up to 0.014 lower, 3 more gates pass |
   | ARCAS, Mach 0.95 and 1.0 | 0.085 to 0.15 too low | 0.02 to 0.07 lower still |
   | NACA RM A53D02 (strongly swept fins) | 18 of 29 gates | 16 of 29 (about 0.006 lower) |
   | Apogee against RASAero II, mean absolute | 10.6% | 10.1% |
   | Apogee against the measured apogees, mean absolute | 10.3% | 11.1% |

   The fin term itself moves to RASAero II's, and the R-100 finned bodies favor it. The rest is mixed. ARCAS already reads low through Mach 1, and the later onset makes it lower. On the flights, MMRocket's total drag was already below RASAero II's, so taking away transonic fin drag makes the supersonic flights go higher (Kinsel +40.2% to +45.2% against RASAero II), and the miss against the measured apogees grows. MMRocket's transonic fin peak was partly standing in for drag it lacks elsewhere: rail guides (item 1) and base drag. Changing this alone makes MMRocket's flights worse. It belongs with items 1 and 2, not before them.

### Lift and CP

These move stability margin more than apogee.

6. **Subsonic CNa** is 9 to 19% low. *Source in MMRocket: OpenRocket fin slope, unchanged, with MMRocket body carryover (`supersonicAero`, which applies at every Mach despite its name).* OpenRocket compresses the fin slope with Mach. MMRocket splits the fin-body lift by NACA 1307 and weights the body's share by the body behind the fins, so fins with no body behind them get half the carryover. RASAero II's Modified Barrowman keeps the incompressible slope at every subsonic Mach, takes the full carryover, and adds nose lift for the body tube behind the nose. astra: `rasaeroModifiedBarrowman`.
7. **CNa and CP from Mach 1 to 1.5.** *Source in MMRocket: its own (`supersonicAero`), replacing OpenRocket.* MMRocket's CNa is 20 to 50% high there, and its CP up to 0.9 caliber aft. RASAero II uses its supersonic charts from Mach 1.05 and a straight line from its subsonic values at Mach 0.9. astra: `rasaeroSupersonicLift`, `rasaeroNewtonianFins`.
8. **Body lift at angle of attack.** *Source in MMRocket: OpenRocket, unchanged.* OpenRocket uses Galejs' body lift with a constant crossflow coefficient of 1.1. RASAero II's coefficient depends on Mach, Reynolds number and length over diameter. astra: `rasaeroCrossflow`.

### How to check a change

- Compare against RASAero II in its Modified Barrowman option.
- Take the atmosphere out first: fly a standard-day pad in both programs ([ATMOSPHERE.md](ATMOSPHERE.md)), since MMRocket cannot fly RASAero II's atmosphere.
- Fly with the rail vertical in both programs, so that 6 DOF against 2 DOF does not show up as aerodynamics.

These eight items are what separates MMRocket from astra's rasaeroA model, which has all of them (the first when a flight asks for `railGuide: "rasaero"`) and then lands within −0.8% to +0.4% of RASAero II on 23 of the 24 examples.

## The rasaeroA model against RASAero II: what still differs

Its aerodynamics match RASAero II's on every example, term by term, except where it fixes a RASAero II bug or holds base drag to NASA's measurements. What is left is in the flight, or where the two programs model different parts:

| Difference | What it does | Where it shows |
|---|---|---|
| **RASAero II's bugs fixed** (table below) | The rasaeroA model does what RASAero II meant, so a design that triggers a bug differs on purpose. | Byrum's square fins (bug 11c): −12.8%. No other example triggers a fixed bug enough to show. |
| **Supersonic base drag held to NASA TR R-100** | From Mach 1.3 to 4, rasaeroA's body base drag is RASAero II's base pressure fit or NASA TR R-100's measured base drag, whichever is higher, the same floor the MMRocket model uses (table below). RASAero II's fit tracks the measurements within about 4%, but dips under them by up to 2.6% between Mach 1.7 and 3. | Drag up to 1% higher around Mach 2. Apogees move 0.3% or less: Proteus6 −0.8% and DontDebateThisN5800MinDia −0.4% against RASAero II, from −0.7% and −0.0% without the floor. |
| **6 DOF against 2 DOF** | astra flies the whole rocket. RASAero II flies a point mass that always points along its path. Off a tilted rail, astra's rocket turns over more slowly and flies higher. | AeroPac on its 7.64° rail: +10.6% (+0.0% with the rail vertical). The other tilted rails: 0.1 point or less. |
| **The atmosphere** | Unless a flight asks for `atmosphere: "rasaero"`, the rasaeroA model flies OpenRocket extended ISA or a forecast profile, as the other models do. On a hot pad that air is denser aloft than RASAero II's. | Up to about 10% lower on the high flights from hot pads (Qu8k −10.4%). |
| **Launch shoes** | astra has no launch shoe. The comparison turns each into a rail button of the same frontal area in both programs. | Gibb and Rabia: 3.0% and 3.5% high when flown as shoes. |
| **Motor mass between curve points** | astra interpolates the motor's mass linearly in time, as OpenRocket does. RASAero II burns propellant in proportion to impulse. | Only on sparse curves: the Full Metal Jackets' four-point curve flew 2.7% and 2.1% high until split. |
| **Rail buttons** | rasaeroA flies OpenRocket's rail button drag unless a flight asks for RASAero II's rail guide with `railGuide: "rasaero"`. The comparison asks for it. | With OpenRocket's buttons, rasaeroA flies 10.8% above RASAero II on the median example, and misses the measured apogees by 14.7% on average (item 1 above). |
| **Parts RASAero II does not have, or models differently** | Tube fins, nose shapes RASAero II has no fit for, and launch lugs keep the MMRocket model's terms. | None of the 24 examples has them. |

### Supersonic base drag against NASA TR R-100

NASA TR R-100 (Love, 1961) collects measured base pressures at supersonic speeds on bodies of revolution with a turbulent boundary layer (its Fig. 3). RASAero II fits its own base pressure curve, and OpenRocket uses `0.25 / M`. Base drag on the base area, and each one's difference from R-100:

| Mach | NASA TR R-100 | RASAero II | RASAero II vs R-100 | OpenRocket | OpenRocket vs R-100 |
|---|---|---|---|---|---|
| 1.30 | 0.1890 | 0.1966 | +4.0% | 0.1923 | +1.8% |
| 1.50 | 0.1780 | 0.1799 | +1.1% | 0.1667 | −6.4% |
| 1.70 | 0.1650 | 0.1647 | −0.2% | 0.1471 | −10.9% |
| 1.95 | 0.1514 | 0.1475 | −2.6% | 0.1282 | −15.3% |
| 2.00 | 0.1475 | 0.1443 | −2.2% | 0.1250 | −15.3% |
| 2.30 | 0.1287 | 0.1267 | −1.5% | 0.1087 | −15.5% |
| 2.55 | 0.1153 | 0.1140 | −1.2% | 0.0980 | −15.0% |
| 3.00 | 0.0953 | 0.0949 | −0.4% | 0.0833 | −12.6% |
| 3.50 | 0.0779 | 0.0787 | +1.0% | 0.0714 | −8.3% |
| 4.00 | 0.0638 | 0.0665 | +4.2% | 0.0625 | −2.0% |

RASAero II's fit is close to the measurements everywhere, so the floor only lifts it between Mach 1.7 and 3, by at most 2.6%. OpenRocket's `0.25 / M` is 11 to 15% under the measurements from Mach 1.7 to 3, which is why the MMRocket model added the floor. rasaeroA keeps RASAero II's fit where it is at or above R-100 (including its higher values near Mach 1.3 and 4), and R-100 where it is not.

## RASAero II's bugs and what the rasaeroA model does with them

The list comes from the Python port's method reference (`docs/method-reference.md`, section 8, which numbers them 1 to 23), plus three slips found while building the rasaeroA model. "Fixed" means the rasaeroA model does what RASAero II meant, not what it does. "Not carried over" means astra builds that part its own way, so the bug cannot happen.

### Aerodynamics

| # | What RASAero II does | Why it is a bug | What the rasaeroA model does |
|---|---|---|---|
| 8 | A power-law nose's form drag override (n from 0 to 0.3) is 0.8 at n = 0.1 from one branch and 0.2 from the other. | One shape gets two drag values, and the drag jumps fourfold across n = 0.1. | Not carried over: every nose takes Hoerner's form factor on the body's friction, with no override. |
| 9 | The boat tail's diameters are set only when a reducer is the last body part, so a boat tail anywhere else has an angle of 0. | A mid-body reducer gets no boat-tail pressure drag. | Fixed: each boat tail uses its own slope and diameters wherever it sits. |
| 10 | The supersonic base drag's boat-tail scaling checks the last part in the list, which is often the fins. | A finned boat tail usually loses the scaling it should have. | Fixed: every narrowing part's base is scaled by the cube of its own aft over fore diameter. |
| 11a | A square fin's leading-edge bluntness drag takes twice the thickness as the edge's height. | The flat edge is one thickness tall. | Fixed: the flat face's stagnation drag on its real thickness. |
| 11b | The Newtonian fin term is scaled twice by an area ratio. | The fin's area enters the coefficient twice. | Fixed: each fin's Newtonian lift is put on the reference area once. |
| 11c | A square fin always gets the 2.7 turbulent friction factor above Mach 1.05, but below it only when the whole design is set turbulent. | RASAero II treats a square fin's boundary layer as turbulent, and that should not change at Mach 1.05. | Fixed: a square fin takes the turbulent factor at every Mach, with or without `fullyTurbulent`. This moves Byrum, the one example with square fins, from +0.2% to −12.8% of RASAero II's apogee: its drag is 42% higher at Mach 0.3 and 8% higher at Mach 0.6. |
| 12 | Supersonic fin CNa is 0 for fewer than 3 or more than 8 fins, and the Newtonian fin scales areas only for 3 to 8. | One, two or nine fins still lift. | Fixed: those counts keep OpenRocket fin count factor, and the Newtonian fin projects each fin by its roll angle at any count. |
| 13 | The power-law blend in the supersonic nose CNa does nothing (it reads the tangent ogive's chart twice), and a power-law branch of the supersonic nose CP can never run. | A power-law nose near n = 1 should look like the cone it is becoming. | Fixed: from n = 0.75 a power-law nose blends into the cone, which it is at n = 1. |
| 14 | It mixes 3.14159 and the exact pi, and uses three different pressure lapse constants. | One quantity, several values. | Fixed: one pi, one pressure constant, and the exact inverse of RASAero's pressure fit (within 0.05% of RASAero II's own pressure). |
| 15 | The site pressure input mixes site altitude and pressure altitude. | The pad's pressure gets counted against the wrong altitude. | Not carried over: astra builds RASAero's offsets from the pad's own temperature and pressure. |
| new | A hexagonal fin with a blunt base takes the wave drag factor `K = 2c/s`. | That counts a trailing wedge the section does not have. | Fixed: `K = c/s`, the leading wedge alone. |
| new | Modified Barrowman's fin count factor uses `F_N = 1` for two fins. | That counts two fins as four. | Fixed: two fins keep OpenRocket fin count factor. |
| new | The launch shoe's drag is 0 between Mach 0.9 and 1.05. | A launch shoe does not lose its drag going through Mach 1. | Not carried over: astra has no launch shoe. The comparison turns each shoe into a rail guide of the same area on both sides (see DIVERGENCE.md). |

### Geometry and design files

| # | What RASAero II does | Why it is a bug | What the rasaeroA model does |
|---|---|---|---|
| 1 | The file-open fix-ups recompute diameters every time a file opens, and the numbers depend on them. | The model depends on a GUI step. | Not carried over: astra reads its own design. |
| 2 | The equivalent fin-root body diameter keeps only the last segment (an assignment where a sum was meant). | The volume of the earlier segments is lost. | Not carried over: astra's own geometry. |
| 3 | A transition's front diameter is not saved. | Harmless in RASAero II, since fix-up 1 restores it. | Not carried over. |
| 4 | A booster's boat tail is built and never added. | The booster's boat tail has no drag. | Not carried over: a transition anywhere in the design gets RASAero's terms. |
| 5 | Fin can and boat tail lengths do not move later fins aft. | Later fins sit too far forward. | Not carried over: astra places each part itself. |
| 6 | A launch lug's length is ignored; only its diameter counts. | A long lug drags like a short one. | Not carried over: launch lugs keep OpenRocket drag, length included. |
| 7 | File slips: `NozzleExitDiameter` written but `NozzleDiameter` read, `OptimumMaxAlt` written with the weight, `UseBooster1` read twice. | Values do not survive a save and reopen. | Not carried over: astra has its own design files. |

### Simulation

Bugs 16 to 23 are in RASAero II's flight: the simple simulation diverges, the unstable flag is never reset between stages, the moment of inertia jumps, the ballistic descent takes alpha in radians as degrees, the wind branch keeps gravity constant, ascent ends on stage time rather than time since ignition, booster 1 off with booster 2 on is not handled, and roll damping is computed but unused. None of them is carried over: the rasaeroA model is aerodynamics only, and astra flies it in its own 6 DOF flight.
