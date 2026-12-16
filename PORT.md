# The port of the TypeScript front end to Rust

## Goal

A design used to reach the kernel through a TypeScript front end in `ts/`: it built the rocket from the host's tree, computed the mass model, compiled the aero model, wrote the model, flight and batch buffers, and turned the kernel's answers back into results, and the Rust kernel only flew what it was handed.

All of that is Rust now (`kernel/src/front/`). The kernel takes the host's design as JSON and answers every question the front end answered. That gives:

- **one implementation** for a web host and for Python (native, through the same crate, no Node bridge);
- **a web host that needs only the `.wasm` and a thin loader**, like the Java engine, which is what lets the submodules go;
- **no buffer layout shared across two languages**: the buffers never leave the kernel.

The port matches engine-java, not the TypeScript: every answer engine-java can give is held to it (below). Where the kernel answers differently from engine-java, the fix is made in the kernel and pinned by the golden that found it.

## Scope

About 14,000 lines of TypeScript were ported, not counting `contract/types.ts` (568) and the generated layout (1,554):

| Area | Files | Lines | Does |
|---|---|---|---|
| `ts/mass/` | math, component, body, finSet, rings, external, massObjects, assemblies, bodyAttachments, fairingEnds, motor, factory, massCalculation, build | 7,627 | builds the rocket from the host's tree; mass, CG, inertia; the `Design` object |
| `ts/aero/` | units, warnings, geometry, checkGeometry, compile, models, table, sweep | 1,897 | geometry checks, warnings, the model buffer, sweeps and tables |
| `ts/sim/` | motors, guides, rules, lookup, motorCurve, flight, batch | 1,925 | flight and batch inputs, motor curves, decoding the answers into results |
| `ts/expressions/` | formula, expressions | 840 | custom expressions: OpenRocket's grammar, checks, postfix ops |
| `ts/` | kernel, design, javaText | 925 | loading the kernel, the `AstraDesign` API, Java-style number text |

## Order

Bottom up, by what each layer needs. The host ran on the TypeScript front end until the last phase; each phase landed as native Rust modules proven against the goldens below, with no change a user can see.

**Phase 0 (done): the capture harness and goldens.** See "Proof" below.

**Phase 1 (done): the design and its mass model.** The host's tree as JSON into Rust structs (serde), then `mass/`: math, component, body, finSet, rings, external, massObjects, assemblies, bodyAttachments, fairingEnds, motor, factory, massCalculation (`kernel/src/front/`).
Checkpoint: `componentMasses`, `componentInfo` for every part, `stageFigures` and staticInfo's mass figures equal engine-java's.

**Phase 2 (done): the aero model.** `aero/`: units, warnings, geometry, checkGeometry, compile, models, table, sweep (`kernel/src/front/aero/`). The compiled model is the static one the design's reads evaluate; a flight's model, with its motors, recovery, damping and in-flight warnings, comes with phase 3.
Checkpoint, against engine-java: the whole `staticInfo` (CP, CNa, stability and every warning text), `aeroSweep` on each design's options and on a Mach-altitude table, `worstThetaDeg`, `aeroForces` at three points, the aero table's direct evaluation at two, and each refusal of the sweep and of `worstThetaDeg`, word for word. Where the CP is flat across roll angles, `worstThetaDeg` is a tie the last bit decides: the angle then passes when astra's CP at engine-java's angle equals its own, and the CP at the worst angle is held to engine-java's. The table's interpolation is astra's own and has no engine-java counterpart.

**Phase 3 (done): flight and batch inputs.** `sim/`: motors, guides, rules, lookup, motorCurve; `expressions/`: formula, expressions.
Checkpoint: every flight and batch flown from these inputs answers as phase 4 holds it; `motorTimeline`, `motorState`, `checkExpressions`, `motorSimilarity` and `motorStatistics` equal.
Done: motorCurve (`kernel/src/front/sim/motor_curve.rs`), the expression check and the expression program (`kernel/src/front/expressions/`), and the flight's inputs: motors, guides, rules, lookup and the options (`kernel/src/front/sim/`), with the flight model (`front/aero/compile.rs`'s `FlightModelSetup`, `front/design/flight.rs`). engine-java answers only whole flights, so the flight's inputs are proven with phase 4, through `simulateJson` (below). The exception is what the OpenRocket backends never fly (`airStart`, `stopSimulation`, `rules`, `rollControl`): engine-java has no answer for them, so `rules.rs`' unit tests hold each refusal and each target's resolution, and the host's rules tests hold the flights. `checkExpressions` on 210 lists (200 fuzzed, 10 written to reach each fault and quirk), `getMotorStatistics` on 192 curves, `getMotorSimilarity` on 400 pairs and `setLengthUnit` on 17 symbols equal engine-java's answers, every figure exact. Java's `Character.isLetter` and `isDigit` are tables dumped from the JVM (`java_chars.rs`), since Rust's character classes are wider. `motorTimeline` and `motorState` (`kernel/src/front/design/motors.rs`) are astra's own reads with no facade read, so they are held to what engine-java shows of the same motors: `motorState(0)`'s mass and CG to `staticInfo`'s, each designation's placements to `componentMasses`' motor row, and its inertias to a flight's first `Ir` and `Il` where that row is the launch rocket (`staticInfo`'s own inertias come from another calculation and differ by percents on a few designs), all to the bar; each mount's ignition and burnout in a flight's events to the timeline's, to the bar (a flight lands an event one bit past it at most), and each ejection to come no earlier than the timeline's, since a flight records it at the step that reaches it.

**Phase 4 (done): results.** `sim/flight.ts` (decoding the kernel's answer into the flight result: branches, events, warnings, expression columns), `sim/batch.ts` (summaries), `javaText.ts`.
Checkpoint: the whole flight result and every batch summary equal engine-java's, with the integrated figures held as below.
Done: the flight result (`kernel/src/front/sim/result.rs`, `Design::flight`) and the batch summary. Every flight of the 278 designs, 414 in all (407 flown, 7 refused), is flown against engine-java's `simulateJson`:
- **Held to the bar:** every refusal word for word, the summary's keys, each warning's key, priority, sources and text (a flown figure in a LargeAOA or deployment speed warning aside), each branch's name, its events' kinds, sources and order, the series' keys, and every series' first row (the launch state the compiled model gives: mass, CG, CP, stability, thrust and the rest).
- **Counted apart:** the figures a flight integrates. astra's kernel is not OpenRocket's integrator. The two differ in the last bits, which a flight carries on and a chaotic one spreads far: tumbling, gusts, or an event detected a step away (DIVERGENCE.md). Flown again with its wind and rod length nudged by one ulp, every outlier but a few moves about as far from itself as it is from engine-java. The few are flights where an apogee lands one landing step (1 ms) apart after agreeing to about 1e-12 up to it. Of 1,495,904 such figures, batch samples' and motor ejections included, 900,925 are exact and 338,364 more within 1e-12. These counts are a floor that only rises, and the column count an event moved (2,936) a ceiling: an input that acts after launch and is 1% off (a deployment altitude, say) moves thousands of figures and fails it.
- **The batch** (`kernel/src/front/sim/batch.rs`, `Design::batch`): each design's batch request, 547 samples over 255 designs (543 flown, 4 refused), against what the host's OpenRocket backend answers (each sample flown through `simulateJson` in summary mode, its figures and expression reductions read off the result). Every refusal is word for word and every sample's figure keys and expression count exact; its 4,582 figures are counted with the flights' (above), since each is its flight's summary, and the test holds each sample's figures to the same sample flown alone with `Design::flight`, bit for bit.
- **Left out:** astra's own `SEPARATION_UNDER_THRUST` warning and its `SIM_WARN` event (DIVERGENCE.md), found by the warning's row in the kernel's answer.
- **Fixed in the kernel on the way:** a coast flight (computeCoastTime) that fails with anything but a SimulationException now stops the flight with `FAIL_COAST`, which reads as the facade's message. OpenRocket logs that failure and dereferences null; astra used to report the coast flight's own NaN. The facade's rail exit probe now carries the same coast probe, so its coast flight failing reads the same in engine-java too.
- **Moved with OpenRocket `e91a3a29f` (2026-12-15):** the kernel carries its zero airspeed guards (`e6a80c6de`): no roll damping at zero airspeed for fins and tube fins (`aero/fin.rs`, `aero/tube_fin.rs`), the tube friction formula's argument held to 0.5, and a rail button at or ahead of the nose tip in the free stream. Two designs with a button at the nose tip now fly where both engines failed with a NaN acceleration (`fuzz-cases/flight-nan-failure-message`, `fuzz/1-190`). The tube drag is also summed in fewer operations, so it moves in its last bit, and a chaotic flight carries that on: of the recorded flights' apogees, three-stage-low-power-rocket's moved 2.5e-4 and the tube fin rocket's under a stability table 4.2e-7, and the other 31 not at all. The flight, batch and Java goldens were rewritten.

**Phase 5 (done): the switch.** The `AstraDesign` API becomes kernel exports (below); `ts/` shrinks to a thin loader; the host's astra backend and the 27 host test files that import `engine-astra/ts` move to it; the rest of `ts/` and `layout.generated.ts` are deleted.
Checkpoint: the host's full unit suite and comparison run, and the kernel goldens, pass unchanged.
Done: the API below (`kernel/src/api.rs`), the loader (`ts/kernel.ts`, `ts/design.ts`), and the host's backend and tests on it. The loader and the contract types are the host's own; this repo builds and releases only the `.wasm`. The checks of the deleted TypeScript that the host's tests held (the options buffer, the lookup tables, the formula's postfix order, a backwards step's message) are the kernel's unit tests now (`front/sim/setup.rs`, `front/sim/lookup.rs`, `front/expressions/formula.rs`, `front/sim/result.rs`). The flight and batch goldens' recorded buffers are the Rust front end's, written through the `flightBuffers` and `batchBuffers` reads: two cluster models differed from the TypeScript's in the last bit of a few figures, and the goldens' lines are unchanged.

After the port: the restructure (engines vendored into the host, no submodules), then the Python bindings on the same crate.

## Proof: the differential test

**Capture (phase 0, done).** A one-time capture in the host flew the TypeScript front end over a corpus. Its answers are no longer kept: only the inputs are, in `kernel/tests/designs/` (the format is `kernel/tests/designs/README.md`'s), for engine-java to answer.

- **Designs:** 278: every flight configuration of the sample designs and e2e fixtures (53, from 19 `.ork` files) through the host's importer, the saved fuzz cases (10), 200 designs from the fuzz generator at seed 1, so every part type and option is reached, and 15 written to raise the warnings no other design reaches.
- **Per design:** the tree and length unit, the setter calls, the aero sweep, each flight's options and the batch request.
- **Helpers:** the inputs of `checkExpressions` (the fuzzed lists and 10 written ones), `motorSimilarity`, `motorStatistics`, `fairingEnds` and `isLengthUnit`; engine-java answers all but `fairingEnds`, which has no facade read, into `kernel/tests/java/helpers.json`.

**Check (every phase).** engine-java is the only reference. `npm run goldens` here replays each design in `kernel/tests/designs/cases` through engine-java's facade on the JVM, exactly as the host drives it (`goldens/`: a Gradle build that includes engine-java as it stands; engine-java knows nothing of astra), and writes `kernel/tests/java/`. `kernel/tests/java_goldens.rs` replays the same calls and reads against the Rust front end and holds every figure to 1e-12 relative, counting the exact ones (a flight's integrated figures are counted apart: phase 4). `GOLDEN_CASE=<part of a case's name>` lists every difference of that case. Each phase adds its reads to both. It runs in `npm run check` here and in CI with the rest of the kernel's tests.

A difference is a bug in the port, never a golden to rewrite.

## The kernel's API

A design is a handle, as in the Java engine's facade. Requests and answers are JSON; a flight's columns stay binary, since JSON would cost the most on the largest data.

| Export | Does |
|---|---|
| `astra_design_new(json)` | builds a design from `{tree, lengthUnit}`: its handle |
| `astra_design_free(handle)`, `astra_design_count()` | frees a design and its tables; how many the kernel holds |
| `astra_design_call(handle, json)` | one read or setter, `{method, args}`, by its `AstraDesign` name: the setters, `setLengthUnit`, every read, `flight`, `batch`, and `flightBuffers`, `batchBuffers` and `replayExpressions`, which the host's goldens and expression tests read |
| `astra_call(json)` | one helper without a design, `{method, args}`: `checkExpressions`, `motorStatistics`, `motorSimilarity`, `fairingEnds`, `isLengthUnit`, `attachmentCarriers`, `surfaceBumpFrontalArea`, and the reads the host's tests use (`aeroTableGrid`, `expressionSymbols`, `storedBits`, `flightGoldenLine`, `batchGoldenLine`) |
| `astra_alloc`, `astra_free`, `astra_answer_size`, `astra_free_answer`, `astra_standard_pressure` | memory, answers, and the standard atmosphere |

An answer is its JSON's length (`u64`), the JSON (`{"ok": value}` or `{"error": message}`), zeros to 8 bytes, then a flight's series as raw `f64` columns. `{"$num": "NaN" | "Infinity" | "-Infinity" | "-0"}` is a number JSON cannot write, and `{"$f64": [start, length, missing]}` a column. A refusal is the message engine-java gives, which the loader throws as an `Error`; `KernelRefused` and `FlightFailed` are gone. The buffers between the front end and the integrator (`kernel/src/layout.rs`) never leave the kernel.

**A host's loader** instantiates the `.wasm`, checks it has these exports, moves JSON across and frees every answer. After a trap the instance is dead (memory that cannot grow traps too), so the host loads a fresh one and builds its designs again. Nothing in the loader computes.

**The contract types stay hand-written.** A host's contract types are not generated from Rust (`ts-rs`): it is the contract of both backends, and engine-java answers the same shapes, so Rust cannot be its one source. The front end reads the host's JSON as untyped values on purpose, as the facade does, so a bad tree is refused with OpenRocket's message word for word; typed serde structs would refuse it with their own. What generation would catch, an answer drifting from the contract, the contract suite and the host's comparison run already catch by holding every answer key for key to OpenRocket's.

## Risks

Each of these is caught by the differential test; listed so the port handles them up front instead of finding them one mismatch at a time.

- **`Math.max` and `Math.min` with NaN** (123 uses). JavaScript returns NaN when either side is NaN; Rust's `f64::max` and `min` return the other side. Port them as helpers with JavaScript's rule, never as `f64::max`. Same for -0 against 0.
- **`Math.pow` (17 uses) and `Math.hypot` (1).** V8's own algorithms, not fdlibm, so the `libm` crate can differ in the last bit. If the test shows a difference, port V8's algorithm. `sin`, `cos`, `tan`, `asin`, `acos`, `atan2` and `log10` are fdlibm in V8, as in `libm`.
- **Number text in warnings and errors** (`String(x)`, `toFixed`). JavaScript's shortest round-trip text differs from Rust's `{}` (exponents, `1e21` and beyond, small numbers), and `toFixed` rounds an exact half up where Rust's formatting rounds it to even. A formatter that writes JavaScript's text exactly, tested on its own.
- **Iteration order.** JavaScript objects keep insertion order except that integer-like keys come first, in numeric order; `Map` keeps insertion order. Use `IndexMap` and reproduce the integer-key rule wherever an object is iterated.
- **Sorting.** Both sorts are stable, but Rust can panic on a comparator that is not a total order, where JavaScript just returns some order. Comparators on floats use `total_cmp` or the TypeScript's exact tie rules.
- **Integer arithmetic.** `| 0`, `Math.trunc`, `Math.imul` and `Math.fround` keep their 32-bit and `f32` meanings.
- **Handles.** A design a host drops must be freed with `astra_design_free`, and the kernel's memory figure (`memoryBytes`) shows a leak in a test.

## Out of scope

- No change to the physics. A result that differs from engine-java's is fixed as "Goal" says, never by rewriting a golden.
- The engine-java side, the restructure and the Python bindings: each comes after the switch.
