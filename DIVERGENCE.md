# Known differences from OpenRocket

<!-- cspell:ignore ſtdev -->

One entry per difference between `astra` and OpenRocket that is not a bug, with the reason and what it affects. A difference with no entry here is a bug.

The reference is desktop OpenRocket: engine-java's OpenRocket run on the JVM, which the host's tests compare `astra` with. The host's own OpenRocket backends are the same Java compiled by TeaVM to JavaScript and WebAssembly, and TeaVM's runtime departs from the JDK in places. An entry marked **TeaVM builds only** is a difference from those two builds where `astra` and desktop OpenRocket agree.

Where an entry gives a "spread", it is how far an engine moves its own answer when one input (the wind's average, its direction or the latitude) is changed by 1 to 3 units in the last place (ulp). Differences are relative, or a share of the channel's range where the entry says so.

## `worstThetaDeg` can pick a different, equally worst roll angle

- **What:** `worstThetaDeg` tries 360 roll angles and keeps the one whose CP lies furthest forward. For a rocket with three or more fins per set the CP does not depend on roll angle, so every angle gives the same CP to within an ulp or two, and which angle wins is decided by rounding.
- **Why:** the kernel takes its sine from `libm`, as every transcendental must be (`kernel/src/aero/math.rs`). Desktop OpenRocket takes it from Java's `Math.sin`. The two disagree in the last bit for some arguments, which is enough to move the winning angle.
- **Affects:** the angle `worstThetaDeg` returns, on scenarios with symmetric fin sets: `astra` picks another angle than desktop in 41 cases of the host's aerodynamics test. The CP at that angle matches desktop's worst CP within 4.5e-16 relative (the largest is pods-powered-with-recovery-deployment with Rogers Kbf at Mach 1.5), and the contract suite does not hold `astra` to the angle itself.

## Thrusting nozzle areas are summed in motor order

- **What:** the thrust's air-pressure correction multiplies the thrusting motors' total nozzle exit area. OpenRocket sums one area per stage or pod set (FlightConditions.getThrustingNozzleExitArea) in its `HashMap`'s iteration order, which follows each component's random id; `astra` sums them in the order each assembly's first motor comes.
- **Why:** a sum in an order drawn from random ids is not reproducible, even by OpenRocket across two builds of one design; `astra`'s results must be deterministic.
- **Affects:** only a flight with three or more stages or pod sets thrusting at once with nozzle exit diameters set, where the total can differ in the last bit; with two or fewer the sum cannot depend on the order.

## Latitude and longitude convert degrees as java.lang.Math defines it

- **What:** **TeaVM builds only.** A flight's world position (WorldCoordinate) turns degrees into radians and back with `Math.toRadians` and `Math.toDegrees`. `astra` multiplies by the JDK's constants, as java.lang.Math defines both and desktop OpenRocket does; the TeaVM builds compute the conversions another way, which differs in the last bit for some arguments.
- **Why:** `astra` follows the Java source, not the TeaVM runtime (the aero sweep's degrees convert the same way).
- **Affects:** nothing against desktop. Against the TeaVM builds, the latitude and longitude series in their last bit from the first point, and through the latitude the Coriolis acceleration and gravity in theirs.

## A flight carries last-bit differences into its attitude

- **What:** `astra`'s flights agree with desktop OpenRocket's in the order and sources of every event and closely in the trajectory, but the channels that read the angle of attack (stability, CP, CNa, the moment, damping and corrective coefficients, the rates and the attitude angles) can differ by a large share of their range in some flights. Measured over the 66 flights of the host's flight comparison, each flown to the ground: every event comes in the same order from the same parts. In 54 of them every event lands at the same time, and the maximum altitude and velocity agree within 1.9e-11. Over all 66 the largest differences in the summary are three-stage-low-power-rocket's: 2.3e-4 in maximum altitude and 7.0e-4 in maximum velocity and Mach number. The maximum acceleration agrees within 2.7e-13 everywhere.
- **Why:** transcendentals come from `libm` (`kernel/src/aero/math.rs`), and Java's `Math` gives another last bit for some arguments, so the two engines' values part in their last bits early in the flight. A flight's attitude amplifies such a difference: near zero angle of attack, `acos` of the air velocity's axial share turns a last-bit difference into a much larger relative one, and a weathercocking, rolling rocket grows it from step to step. Desktop OpenRocket is as sensitive to its own last bits, as the table shows.
- **Affects:** every flight past the launch guide, most of all at small angles of attack. The flights it moves furthest are below, as shares of each channel's range, up to the first event that lands at another time. The two spread columns are each engine against itself, with the wind's direction or average 1 or 2 ulp off.

  | Flight                                                                 | Channel                           | `astra` against desktop | `astra`'s spread | Desktop's spread |
  | ---------------------------------------------------------------------- | --------------------------------- | ----------------------- | ---------------- | ---------------- |
  | simulation-extensions                                                  | stability                         | 0.19                    | 0.18             | 0.19             |
  |                                                                        | CNa                               | 0.17                    | 0.16             | 0.17             |
  |                                                                        | acceleration                      | 1.9e-3                  | 4.6e-3           | 2.5e-3           |
  |                                                                        | velocity                          | 5.3e-5                  | 5.3e-5           | 5.5e-5           |
  |                                                                        | altitude                          | 2.7e-6                  | 3.1e-6           | 2.9e-6           |
  | simulation-scripting                                                   | stability                         | 0.056                   | 0.090            | 0.091            |
  |                                                                        | CNa                               | 0.055                   | 0.19             | 0.19             |
  | three-stage-low-power-rocket                                           | yaw moment coefficient            | 1.7                     | 1.9              | 1.9              |
  |                                                                        | sideways acceleration, body frame | 0.88                    | 1.2              | 3.2              |
  |                                                                        | acceleration                      | 0.017                   | 0.081            | 0.061            |
  |                                                                        | velocity                          | 7.0e-4                  | 3.0e-3           | 1.4e-3           |
  |                                                                        | altitude                          | 2.3e-4                  | 2.9e-4           | 4.8e-4           |
  | a model rocket on an I motor, to Mach 1.55                             | sideways acceleration, body frame | 0.87                    | 1.4              | 1.7              |
  |                                                                        | pitch rate                        | 0.98                    | 1.2              | 1.4              |
  |                                                                        | roll rate                         | 3.2                     | 3.3              | 3.0              |
  |                                                                        | sideways position                 | 1.2                     | 0.64             | 0.72             |
  | weathercocking in a 12 m/s wind, after its first event at another time | yaw moment coefficient            | 1.6                     | 1.9              | 1.7              |
  |                                                                        | roll rate                         | 0.77                    | 0.84             | 0.72             |

  The sideways position of the flight to Mach 1.55 is the one figure here past both spreads. A stability lookup table on a tube fin rocket whose tubes stand apart is as sensitive (either engine moves its own altitude by 7e-5 of its range and its angle of attack by 3.5e-3), yet there `astra` gives desktop's trajectory to the bit.

- **Test bands:** the host's flight, contract and compare run bands are set just above the largest difference measured from desktop and are the same for every flight, so the few flights above set them and every flight passes. The steady flights agree to about 1e-11, far inside them: a fault that moves a steady flight's maximum altitude by less than 2.5e-4, its maximum velocity by less than 7.5e-4 or its flight time by less than 2e-3 passes the contract's flight comparison. The static figures, masses and sweeps are still held to 1e-12 and 1e-10, and the kernel's goldens to the bit. The sideways position and the roll rate of the flight to Mach 1.55 are past their whole range, so their bands hold almost nothing.
- **Compare run:** the host's comparison run flies 35 `.ork` files, 103 flight configurations, against desktop. The static figures, masses, parts, stages and aerodynamic sweeps are within the contract's bands in all 103, and the motor statistics and similarities too. Of the flights, 101 are within the bands and 2 within the bands for a shifted event (next entry: three-stage-low-power-rocket in configuration da326836); all 103 batches are within theirs. The host's copy of each example and OpenRocket's own count apart here and differ alike. The cases that differ most:
  - three-stage-low-power-rocket in configuration b13e8ca2 (not the one it opens with), in a 2 m/s wind: 2.0e-5 in maximum altitude, 4.7e-4 in maximum velocity, 4.6e-4 in maximum Mach number and 4.1e-12 in maximum acceleration; its batch at 8 m/s by 1.1e-3 in maximum velocity, the largest of any flight. All are within `astra`'s own spread.
  - three-stage-low-power-rocket in configuration 05896b5a: the flight is within `astra`'s own spread. Its batch differs by 4.5e-4 in maximum altitude and 5.4e-4 in maximum velocity at 4 m/s, and 6.0e-5 and 9.6e-5 at 8 m/s. Desktop's own spread on these four is 5.5e-4, 5.6e-4, 7.3e-5 and 2.5e-4.
  - simulation-extensions in configuration 487170d2: the flight time is 0.304 s (1.9e-3) from desktop's, where `astra`'s own spread is 0.296 s, and its batch's at 8 m/s 4.0e-3. Desktop's own spread is 2.1e-3 and 4.0e-3.
  - pods-airframes-and-winglets in configuration cb521292: the batch at 8 m/s differs by 1.7e-5 in maximum altitude (220.7615 m against 220.7652 m). That is 3.7 mm. Desktop's own spread there is 3.3 mm (1.5e-5), and 4.7 mm (2.1e-5) with the wind up to 16 ulp off.

## An event a step apart moves the rest of the flight in time

- **What:** apogee is detected on the step after the rocket starts down, an altitude deployment on the step that crosses its altitude and the ground hit on the step that reaches it, so the attitude differences above can decide where such an event lands. In 12 of the 66 flights measured an event comes at another time than desktop's. In simulation-extensions apogee is 0.76 of a step from it; in the forecast-and-wind-levels flight 0.14 (its wind comes from levels, which the spread's changes do not reach, so it has no measured spread); in simulation-scripting 0.055; in the other nine no event is more than 0.061 of a step away. Everything after it then happens at another instant: a chute at apogee opens at another time, the landing stepper's steps fall on another grid, an altitude deployment comes on another step, and the ground is reached at another time. Compared by time, a channel differs by its whole jump at each of these (simulation-scripting's acceleration by 0.91 of its range, its drag by 0.79). The summary figures after apogee differ by up to 1.9e-3 in flight time (simulation-extensions), 5.5e-4 in deployment velocity (three-stage-low-power-rocket), 8.1e-5 in ground hit velocity (forecast and wind levels) and 1.7e-4 in descent rate (simulation-extensions). In the other 54 flights the flight time agrees within 2.0e-7, the deployment velocity 7.1e-8, the ground hit velocity 7.9e-10 and the descent rate 1.6e-12.
- **Why:** the same last-bit seeds as the entry above, turned by apogee detection into a discrete choice of step. It is the step, not the physics: with the wind 1 or 2 ulp off, desktop moves its own apogee by 0.84 of a step in simulation-extensions and 0.55 in simulation-scripting (`astra`: 0.76 and 0.54), and its own acceleration after it by 0.95 and 1.0 of its range.
- **Affects:** flights whose apogee or another detected event lands a share of a step apart. The host's flight comparison holds the points from the first such event on to bands of their own, the "(shifted)" bands. A batch's summary figures are its flights', and the contract suite's batch samples fly harder (winds up to 8 m/s, one off a tilted rod): there the flight time differs by up to 4.0e-3 (simulation-extensions), the time to apogee 1.8e-3, the maximum velocity 5.4e-4 and the maximum altitude 4.5e-4 (all three-stage-low-power-rocket). Desktop's own spread on those four is 4.0e-3, 5.3e-3, 5.6e-4 and 5.5e-4. A batch's custom expression figures (the largest, smallest, last and apogee value of each of 39 expressions, five designs) follow the flights, as shares of the series' range: calm, within 2.5e-9 of desktop's (two-stage-high-power-rocket); at 4 m/s, 3.2e-9 (dual-parachute-deployment); at 8 m/s with gusts, 4.5e-3 (the yaw moment's mean on a-simple-model-rocket).
- **Contract flight options:** the contract suite flies six options the golden files do not (the RK6 stepper, a drag table, a stability table, guide-aware rod clearance, the rail exit probe with and without it) on all 16 scenarios, `astra` against desktop. Every event comes in the same order with the same type. In 17 of the 96 flights an event lands at another time: five options each on simulation-extensions, simulation-scripting and three-stage-low-power-rocket (all but the stability table), RK6 on 3d-printable-nose-cone-and-fins and the drag table on a-simple-model-rocket. The largest differences are 0.30 s in event times (the landing of simulation-extensions), 2.3e-4 in maximum altitude, 7.0e-4 in maximum velocity and Mach number and 5.5e-4 in deployment velocity (three-stage-low-power-rocket), 1.9e-3 in flight time (simulation-extensions) and 7.1e-11 in maximum acceleration. With the wind 1 to 3 ulp off, desktop moves its own by up to 0.70 s, 5.5e-4, 8.8e-4, 4.1e-3, 4.3e-3 and 1.3e-7 over the same 96 flights.

## An unstable sustainer has no settled event list

- **What:** on one generated design (`fuzz/1-174`, three stages flying Rogers Kbf, the supersonic model and a drag table), `astra`'s events after the second separation differ from desktop OpenRocket's: the next simulation warning comes at 4.37 s against 3.33 s, apogee at 11.75 s against 11.20 s, and desktop's flight has a TUMBLE that `astra`'s does not. The ten events before that agree.
- **Why:** the sustainer flies unstable, so a last-bit difference in its attitude grows until it decides the later events. With the launch rod's length changed by 1e-13 to 1e-9 of itself (7 flights each, the unchanged one included), desktop moves its own warning between 3.09 and 3.76 s and its apogee between 10.50 and 11.26 s, and `astra` its own between 3.14 and 4.50 s and 10.60 and 11.90 s. The TUMBLE comes in 3 of the 7 flights of each. With the rod 1e-10 longer the two engines agree: the warning at 3.34 s, apogee at 10.60 s and the landing at 65.42 s.
- **Affects:** the late events of flights this unstable. `kernel/tests/java_goldens.rs` holds this design's first ten events and leaves the rest out (`UNSETTLED_EVENTS`); every other design's event list is held whole.

## Events that compare equal can leave the event queue in another order

- **What:** **TeaVM builds only.** Flight events that FlightEvent.compareTo ranks equal (the same time, the same source stage, the same type) leave the event queue in the order its binary heap gives them. `astra`'s queue is the JDK's `java.util.PriorityQueue`, as desktop's is; the TeaVM builds run TeaVM's, whose poll takes the right child when the two children compare equal where the JDK takes the left, and whose iterator removal (SimulationStatus.removeUnattachedEvents at a separation) only sifts down. A split cluster's two motors burn out at one instant, and the TeaVM builds record their two BURNOUT events in the other order from `astra` and desktop.
- **Why:** `astra` follows the Java source and its class library, not the TeaVM runtime (as the degree conversions do).
- **Affects:** nothing against desktop: over the 66 flights of the host's flight comparison no equal events come in another order ("tied events reordered" is 0 on every one). Against the TeaVM builds, the order of equal events at one instant, such as the split cluster's burnouts, or two recovery devices of one stage that deploy at one instant (both at apogee, with the same delay); their times and sources, and everything after them, agree.

## Custom expressions compute their functions through libm

- **What:** the kernel calculates custom expressions during the flight (`kernel/src/sim/expressions/`), and every function and the `^` operator go through `libm`, as all of the kernel's math does, except `sqrt`: the kernel's square roots are WASM's `f64.sqrt`, which IEEE 754 and the WASM spec hold to the correctly rounded result `libm::sqrt` and `Math.sqrt` give too (`kernel/src/aero/math.rs`). Desktop OpenRocket takes them from Java's `Math`. `round` is java.lang.Math.round in both: the nearest whole number, a half toward positive infinity, NaN to 0, held to the range of a `long`. `random` draws from a generator seeded from the flight's seed, where OpenRocket draws from `Math.random`.
- **Why:** the kernel's determinism policy (README.md, "Policies"): the same expression gives the same bits in every browser, worker and native build.
- **Affects:** expressions that use those functions. Measured by replaying the kernel's evaluator over desktop's own flight data (the design's `replayExpressions` read) for 39 expressions on five designs, every branch, 124,260 points with `random` left out: 123,394 points agree to the bit, and 33 of the 39 expressions agree on every point. The other six, relative to desktop's value:

  | Expression                                       | Points that differ | Largest difference |
  | ------------------------------------------------ | ------------------ | ------------------ |
  | `^`                                              | 333 of 3,463       | 2.2e-16            |
  | `cbrt`                                           | 282                | 2.2e-16            |
  | `sinh` + `cosh` + `tanh`                         | 143                | 3.9e-16            |
  | `exp` + `log`                                    | 90 of 3,463        | 3.6e-16            |
  | `sin` + `cos` + `tan` + `asin` + `acos` + `atan` | 11 of 1,753        | 1.8e-15            |
  | `log10`                                          | 7                  | 1.9e-16            |

  `expm1`, `sqrt`, `floor`, `ceil`, `abs`, `round` and every other operator agree on every point.

- **TeaVM builds only:** TeaVM computes `log10`, `cbrt`, `sinh`, `cosh`, `tanh` and `expm1` its own way, so those two builds are further from desktop than `astra` is on some of them: their `expm1` is `exp(x) - 1`, which loses digits near zero, and their `tanh(1000)` is NaN where desktop and `astra` give 1.

## A symbol that equals a function's name only by Java's equalsIgnoreCase

- **What:** **TeaVM builds only.** OpenRocket refuses to build any formula whose variables include one named like its own functions (`mean`, `stdev` and the rest) ignoring case. A symbol such as `ſtdev` passes the symbol check, which compares lower case, and then java.lang.String.equalsIgnoreCase finds it equal to `stdev` (a long s upper-cases to S), so every formula of the list after it is a formula fault, on desktop and in `astra`. The TeaVM runtime's equalsIgnoreCase compares lower case alone and finds them different, and the TeaVM builds accept those formulas.
- **Why:** `astra` follows java.lang.String.
- **Affects:** nothing against desktop, which answers the grammar suite's formulas, symbols and lists as `astra` does, `ſtdev` followed by another expression included. Against the TeaVM builds, only lists with such a symbol.

## The computation time is astra's own clock

- **What:** a custom expression reading `tc`, the computation time, gets `astra`'s own measured computation time. Like OpenRocket (SimulationStatus.storeData), `astra` records at every point the seconds since the flight began, read from a monotonic clock (`performance.now()`, which the host supplies to the kernel). Every branch counts from the same start. As in OpenRocket's API, it is not a series of its own, only a value expressions read. `astra` reads the clock only in a flight (or batch sample) one of whose expressions reads `tc`.
- **Why:** the values cannot match OpenRocket's by nature: they are wall-clock readings, and two runs of the same engine already disagree. No test compares them to OpenRocket's, the kernel's goldens leave the column out, and no golden expression reads it.
- **Affects:** only expressions that read `tc`.

## The coast flight carries on from the flight instead of flying again from launch

- **What:** a deployment before apogee needs the time to apogee of the same flight with every deployment ignored (the optimum delay). OpenRocket's BasicEventSimulationEngine.computeCoastTime flies that coast flight again from launch. `astra` forks it from the flight itself at the top of the first such deployment and carries it on from there (`Flight::fork`, kernel/src/sim/flight/recovery.rs), then keeps its time for every later deployment as before.
- **Why:** until that deployment the two flights are the same flight: nothing has deployed, so OptimumCoastListener has ignored nothing, and the custom expressions only read the flight and draw from a generator of their own. The fork copies the state as it stands (the settings with the wind's noise per level, the motors, the branch with its event queue and tumble detector, the steps' stores, the generator copied rather than reseeded, the launch guide, the loop's locals and handleEvents' answer so far) and leaves out only what the coast flight never records: it warns of nothing, calculates no expression, reads no clock and flies no separated stage. Flown again from launch, the coast flight took 46% to 55% of such a flight's time (measured natively on five recorded flights).
- **Affects:** nothing in any answer: the results are identical to the bit. `cargo test` flies every recorded flight and batch both ways and holds each coast flight's every point, event and figure to the one flown from launch, with deployments at launch, on the guide, under thrust, before and after a separation, in gusts and in a batch. A flight with a rail exit probe still measuring still flies its coast flight from launch every time, as OpenRocket does: OpenRocket gives that flight a copy of the probe as it stands at the deployment, which then measures again from launch and can answer there, and a fork from the middle of the flight cannot reproduce it.

## astra warns of a stage separating under thrust

- **What:** when a stage separates while a motor in it, or in a stage below it, is still burning, `astra` adds the warning `SEPARATION_UNDER_THRUST` ("Stage separated while a motor was still burning (checked by Astra only)") and its `SIM_WARN` event at the separation's time. OpenRocket makes no such check.
- **Why:** an astra-only check on its flight events (TODO.md, "Uses for astra's flight events"). The flight itself is unchanged: no point, event time or figure moves.
- **Affects:** the warnings and the first branch's events of a flight that separates under thrust. Of the recorded flights, only `warning-a-middle-stage-separating-first-on-the-launch-guide` does, and its golden line gained the warning and the event. The host's flight comparison leaves the warning and one `SIM_WARN` at a separation out of its comparison with OpenRocket, and holds that astra raises it there and not on staged flights that separate after burnout.

## Values at events are astra's own batch reductions

- **What:** a batch can reduce a custom expression to its value at the first branch's first burnout, recovery device deployment or stage separation (`atBurnout`, `atDeployment`, `atSeparation`), interpolated at the event's time as the summary reads the speed at a deployment. OpenRocket has no such reduction, and its backends refuse a batch that asks for one (`AstraOnlyReductionError`).
- **Why:** an astra-only use of its flight events (TODO.md, "Uses for astra's flight events").
- **Affects:** only batches that ask for these reductions. `kernel/tests/batch_golden.rs` and the host's batch tests hold each to astra's own single flight, to the bit.

## astra flies desktop's AirStart and StopSimulation extensions

- **What:** a flight given `airStart` starts at its altitude above the site, moving at its speed along the rocket's axis (AirStart.AirStartListener.startSimulation); one given `stopSimulation` ends once its time reaches the stop time or its steps, counted over every branch, reach the stop step (StopSimulation.StopSimulationListener.postStep). A host's OpenRocket backends fly neither: they refuse a flight that asks for one, and a host sends them only to astra.
- **Why:** desktop OpenRocket runs these as simulation extensions, which the host's OpenRocket builds do not carry; astra runs them in its own listeners (`kernel/src/sim/flight/rules.rs`, `Flight::new`).
- **Affects:** only flights that ask for them. The host's rules tests hold each to what desktop's code does; no recorded flight or batch uses them, so the goldens are unchanged.

## astra flies event rules

- **What:** a flight's `rules` stop each branch at its first event of a kind, or light a stage's motors or deploy a recovery device once the altitude or speed crosses a value after the launch guide, after a delay; a stage or device a rule names no longer follows its own ignition or deployment. OpenRocket has none of this, and its backends refuse a flight that asks for it.
- **Why:** astra's own use of its flight events (TODO.md, "Uses for astra's flight events").
- **Affects:** only flights with rules. The host's rules tests hold each kind to the event or crossing it acts on.

## astra flies desktop's RollControl extension

- **What:** a flight given `rollControl` runs RollControl.RollControlListener: from its start time a PI controller on the roll rate (as the step's last flight conditions found it) turns the named fin set toward the target, at no more than the fin rate, within the largest fin angle, and FinSet.setCantAngle's 15°. The host's OpenRocket backends refuse it.
- **Why:** desktop runs it as a simulation extension, which the host's OpenRocket builds do not carry; astra runs it in its own listeners (`kernel/src/sim/flight/rules.rs`), turning the fin row the front end names in the model header.
- **Affects:** only flights that ask for it. The turned cant reaches the roll forcing, its only use in the aerodynamics; the mass tables keep the fin set's designed cant, whose effect on mass and inertia desktop recomputes and astra does not (second order). Desktop records the controller's fin position as a "Control fin cant" series; astra records none. The host's rules tests hold that the flight is the plain one until the start time and spins toward the target after it, and that a missing fin set fails the flight with desktop's message.

## astra flies mmrocket-sim's fairing and protuberance

- **What:** a `fairing` flies on astra as mmrocket-sim flies it, as a one-fin freeform strake of its outline whose drag is its Hoerner frontal-area override scaled by the airframe's drag now over the airframe's drag at Mach 0.3 (CD_BODY_SCALED), and a `protuberance` as a rail button that guides nothing whose drag is a fixed share of the airframe's drag (CD_BODY_RATIO), or a plate's 1.17·sin²(angle) or a typed frontal Cd; both keep their drag area after a separation changes the reference radius. The lowering is `with_attachment_carriers` in `kernel/src/front/attachments.rs`; the drag is `body_override_cd` in `kernel/src/aero/mod.rs`. The OpenRocket backends build a fairing as a mass component, as before, and no protuberance.
- **Why:** mmrocket-sim's carriers rest on its patched BarrowmanCalculator (overrideCDBodyRatio, overrideCDBodyNormalized and the reference-radius scaling), which the host's OpenRocket builds do not carry; astra implements the same arithmetic in its kernel.
- **Affects:** only designs with these parts. mmrocket-sim divides a fairing's drag by a probe of the rocket without its appendages, and normalizes by the full stack's body drag after a separation; astra divides by the live stage set's own airframe drag at Mach 0.3, which is the same quantity when every stage is active and differs only when a configuration grounds a stage. The host's attachment tests hold the carriers to mmrocket-sim's formulas and the fairing's added drag at Mach 0.3 to its override.

## astra flies a typed surface roughness

- **What:** an external part may state `roughness` (m, 0 to 500e-6, the roughest finish's). `astra` uses it in place of its `finish`'s size wherever OpenRocket reads `Finish.getRoughnessSize`: the roughness-limited skin friction, and the pipe loss through launch lugs and tube fins. It applies on every aerodynamic model. A value outside the limits is refused when the design is built (`kernel/src/front/factory.rs`).
- **Why:** OpenRocket offers nine finishes and no size between them; mmrocket-sim flies a typed size, and `astra` follows its arithmetic. mmrocket-sim also holds a launch lug or tube fin set to 5% of its bore; `astra` does not, as OpenRocket's own finishes reach 500 µm in any bore.
- **Affects:** only parts that state one. The OpenRocket backends ignore the key and fly the `finish`. `kernel/tests/mmrocket_model.rs` holds one design at 0, 6.35, 35 and 100 µm to the drag of mmrocket-sim v0.249's shipped engine within 1e-6 (`tests/mmrocket/roughness.json`), and a finish's own size, typed, to that finish to the bit on both models.

## A long canted fin root keeps a mass

- **What:** where the front of a canted fin root reaches past the body's radius, `astra` leaves that end at the body's surface line, as OpenRocket does at the back of the root (`fin_cant_y_offset` in `kernel/src/front/fins.rs`). OpenRocket tests only the back and takes the square root of a negative number at the front, so the fin set's and the rocket's mass and CG are NaN.
- **Why:** such a rocket has no answer in OpenRocket, so there is none to match. engine-java carries the same patch, on every model.
- **Affects:** only a fin set where half the root times the sine of the cant is more than the body's radius, such as a 200 mm root at 15° on a 50 mm tube. Every other offset keeps its value to the bit. The Java golden `weights/canted-root` holds three such fin sets and one just short of it.
