# engine-astra: astra, AstraRocket's own engine

astra is the app's second engine, written for this project: a **TypeScript front end** (`ts/`) that builds a design and compiles it into flat buffers, and a **Rust kernel** (`kernel/`) compiled to WebAssembly that evaluates the aerodynamics, flies the flight and runs batches. It answers the same engine contract as the OpenRocket backends (`web/src/engine/contract.ts`), through the adapter `web/src/engine/backends/astra.ts`, and it is checked against them on every read.

**astra never falls back to OpenRocket.** It answers every contract read itself. There is no per-method routing: a read it did not implement would throw `AstraNotImplemented` (none does today), and a read while its kernel is not loaded (loading, reloading after a trap, or a failed load) throws `AstraKernelUnavailable`. A kernel that fails to load fails the engine's load, with Retry, as an OpenRocket load does.

Users pick it in **Settings ▸ Simulation ▸ Engine** as **Astra (beta)** (`SELECTABLE_BACKENDS` in `web/src/engine/backend.ts`); the default stays OpenRocket. How the choice is stored and applied is in [docs/ENGINE.md, Selection](../docs/ENGINE.md#4-selection).

The committed outputs let the web app build without Rust:

- the kernel → `../web/public/engine/astra-kernel.wasm`, fetched by the adapter and cached on first use;
- the front end → consumed as source by the adapter (`ts/`), so Vite builds it with the app.

You only need a Rust toolchain to change the kernel.

How the engines fit together, why astra exists, how it is verified, its performance budgets and the measured history of each slice are in [docs/ENGINE.md](../docs/ENGINE.md). Every known difference from OpenRocket is in [DIVERGENCE.md](./DIVERGENCE.md).

> License: GPL-3.0, as the rest of the project.

## How astra works

The front end does the once-per-design work and writes flat buffers; the kernel does the hot work over them and writes result buffers back. Neither side holds a pointer into the other.

```mermaid
flowchart TD
  app["App: designs, flights, reports"] --> eng["engine() in backend.ts"]
  pref["Settings: stored preference"] -.->|"picked once per page load"| eng
  eng -->|"auto, or-wasm, or-js"| or["OpenRocket adapter"]
  eng -->|"astra"| ad["astra.ts adapter"]

  subgraph front["TypeScript front end: engine-astra/ts"]
    ad --> build["Build design: mass, CG, inertia, component info"]
    build --> compile["Compile: flat model buffer, layout from layout.generated.ts"]
    ad --> motors["Motor statistics and similarity"]
    ad --> chk["checkExpressions"]
    chk --> compileOps["Compile custom expressions: postfix ops"]
    ad --> opts["Flight options: conditions, air start, stop, rules, roll control"]
    results["Results: buffers to app types"]
  end

  subgraph kernel["Rust kernel: astra-kernel.wasm"]
    aero["Aero terms, alternative models, sweeps, worst theta, tables"]
    flight["Flight: integrator, events, staging, recovery, rules and custom expressions after each step"]
    batch["Batch runner: many flights at once, each returning only its summary figures and reduced expression figures, no time series"]
  end

  compile -->|"model buffer"| aero
  compile -->|"model buffer"| flight
  compile -->|"model and sample buffers"| batch
  compileOps -->|"options buffer"| flight
  opts -->|"options buffer"| flight
  compileOps -->|"sample options"| batch
  aero --> flight
  aero --> results
  flight -->|"result buffer, recorded points and expression values"| results
  batch -->|"summary and expression figures"| results
  results --> ad
  ad --> eng

  pool["Worker pool, at most 4: one kernel and one compiled model per worker"] -.->|"splits a batch"| batch
  clock["Host clock: performance.now"] -.->|"tc only"| flight
```

- **Build and compile** (`ts/mass/`, `ts/aero/compile.ts`): the design tree becomes a flat, immutable model (positions, reference areas, mass breakdown, motors with timing, recovery devices, stage and event setup), once per design. The buffer layouts are `#[repr(C)]` structs in `kernel/src/layout.rs`; `ts/layout.generated.ts` is generated from them.
- **Aero** (`kernel/src/aero/`): one pure function per OpenRocket term, plus a registry of named term replacements (`models.rs`) that the model buffer's `ModelEntry` list selects.
- **Flight** (`kernel/src/sim/flight/`): an integrator over the flat model with events and staging as an explicit state machine. A single flight records full series; a batch returns only figures.

## Performance

astra is much faster than the OpenRocket engine on the same work, with the same answers within the contract's bands. Measured in Node on one worker against or-wasm, the faster OpenRocket build; each cell is astra / or-wasm:

| design                      | one flight     | 100-sample batch | 1000-sample batch |
| --------------------------- | -------------- | ---------------- | ----------------- |
| a-simple-model-rocket       | 2.6 ms / 85 ms | 0.22 s / 16.4 s  | 2.2 s / 160 s     |
| dual-parachute-deployment   | 2.9 ms / 89 ms | 0.18 s / 10.8 s  | 1.7 s / 109 s     |
| two-stage-high-power-rocket | 4.5 ms / 87 ms | 0.26 s / 11.0 s  | 2.6 s / 109 s     |

That is 19 to 33 times faster for a flight and 42 to 75 times for a batch. A batch gains the most because the kernel compiles each design once, flies every sample in one call and records no series, only the summary figures asked for. Optimization and sweeps run through that batch path, so they get the full speedup. On top of that, the sim worker pool splits a batch across up to four workers.

From `web/`:

```bash
npm run bench:astra          # astra against its budgets: one flight, batches of 100 and 1000
npm run bench:astra -- --or  # the same work on or-wasm beside it (prints only; its 1000-sample batch takes minutes per design)
```

Run it alone, never beside other tests: timings taken while other files share the machine are not a budget's. The budgets, each performance pass and the timings with custom expressions on are in [docs/ENGINE.md, Performance](../docs/ENGINE.md#performance).

## Layout

```
engine-astra/
  package.json            no deps, nothing to install: named entry points for build-kernel.mjs
  build-kernel.mjs        test the kernel natively, build the release .wasm, vendor it into web/
  rust-toolchain.toml     the pinned Rust toolchain and WASM target
  eslint.config.js        re-exports web's config, which lints ts/ and contract/ as app source
  DIVERGENCE.md           every measured difference from OpenRocket, with its bound
  validation/             the aero scorecards npm run score:astra writes (classic and supersonic)
  contract/               the shapes the app and every engine share (types.ts); web re-exports it
  ts/                     the front end (not on the hot path)
    design.ts             AstraDesign, buildAstraDesign, AstraNotImplemented, AstraKernelUnavailable
    kernel.ts             loads the .wasm, moves buffers in and out of its memory (the only caller of the kernel)
    layout.generated.ts   offsets, sizes and constants written from the kernel's structs; never edit by hand
    javaText.ts           numbers printed as a Java message prints them
    mass/                 the design built as the facade builds it: mass, CG, inertia, component info, stage figures
    aero/                 the compile step: geometry, checkGeometry, warnings, the model buffer (compile.ts)
    sim/                  flight options and results (flight.ts), batches, motors, motor curves, lookup tables
    expressions/          custom expressions: OpenRocket's formula grammar, checks, and postfix ops for the kernel
  kernel/                 the Rust crate astra-kernel (cdylib for WASM, rlib for cargo test)
    src/
      lib.rs              the exported functions (astra_*) and the buffer checks in front of them
      layout.rs           the #[repr(C)] buffer structs, LAYOUT_VERSION, and the test that writes the TS layout
      bytes.rs            the one place buffers are read and written, with checked offsets
      aero/               one module per OpenRocket calculator; models.rs is the alternative model registry
      sim/
        flight/           the flight: event loop, steppers, staging, recovery, tumble, warnings, recording
        expressions/      custom expressions evaluated after each step, and a batch's reductions
        motor/            thrust curves, motor states, ignition, motor and rocket mass over time
        batch.rs          the batch runner: many samples, summary figures only
        summary.rs        FlightData's summary figures, streamed as points arrive
        environment.rs    atmosphere, gravity, wind, java.util.Random
        events.rs         FlightEvent and the event queue (java.util.PriorityQueue's heap)
        mass.rs, geodetic.rs, vector.rs, clock.rs
    tests/
      flight_golden.rs    recorded flights flown natively, held to tests/flights/golden.txt
      batch_golden.rs     recorded batches flown natively, held to tests/batches/golden.txt
      malformed_input.rs  every entry point fed cut and corrupted buffers: a status, never a panic
      flights/, batches/  the recorded buffers (*.bin) and each golden.txt
```

The adapter `web/src/engine/backends/astra.ts` loads the kernel once per page or worker and builds designs with the front end. The front end imports nothing from the app. The contract's shapes are astra's own, in `contract/types.ts`, which the app re-exports as `web/src/engine/types.ts`; `web/eslint.config.js` lints `ts/` and `contract/` to the same rules as `web/src`.

### Where OpenRocket maps to astra

Each kernel area opens with a table of its functions against the OpenRocket classes and methods they port. Start there when porting an upstream fix or tracing a figure:

| area                                  | mapping table in                     |
| ------------------------------------- | ------------------------------------ |
| aerodynamic terms                     | `kernel/src/aero/mod.rs`             |
| alternative models (term replacement) | `kernel/src/aero/models.rs`          |
| the flight, and where each part lives | `kernel/src/sim/flight/mod.rs`       |
| custom expressions                    | `kernel/src/sim/expressions/mod.rs`  |
| motors and thrust                     | `kernel/src/sim/motor/mod.rs`        |
| events and the queue                  | `kernel/src/sim/events.rs` (header)  |
| summary figures                       | `kernel/src/sim/summary.rs` (header) |

On the front end, each file's header names the OpenRocket code it follows (`ts/mass/build.ts`, `ts/aero/compile.ts`, `ts/sim/flight.ts`, `ts/sim/motorCurve.ts`, `ts/expressions/expressions.ts`).

### Where the shroud, drag bump, MMRocket model and flight extensions run

The camera shroud and drag bump (both from mmrocket-sim), the MMRocket model and desktop's flight extensions run on astra only. The OpenRocket backends strip or refuse them; nothing falls back.

```mermaid
flowchart TD
  sim["Simulation: aeroModel, airStart, stopSimulation, rules, rollControl"]
  tree["Design tree, with fairing (camera shroud) and protuberance parts"]
  sim -->|"flownAeroModel: MMRocket only on astra"| ad["astra.ts adapter"]
  tree --> ad
  sim -.->|"OpenRocket backends"| refuse["refuseAstraOnlyOptions: flight options refused"]
  tree -.->|"OpenRocket backends"| strip["withoutProtuberances: fairing kept as mass alone"]

  subgraph front["TypeScript front end: engine-astra/ts"]
    ad --> carriers["ts/mass/bodyAttachments.ts: shroud to a 1-fin freeform strake, protuberance to a rail button that guides nothing, each with a CD_BODY override"]
    carriers --> build["ts/mass/build.ts: build design, rule targets, control fin set"]
    build --> compile["ts/aero/compile.ts: AeroPart cd_body_mode, ratio, reference radius; control fin row"]
    ad -->|"aeroModel: mmrocket"| models["ts/aero/models.ts: mmrocket to rogersKbf, supersonicAero, stubbyNoseFloor; the ModelEntry list in the model buffer"]
    ad --> options["ts/sim/rules.ts: airStartFields, stopFields, ruleRows, rollFields"]
  end

  subgraph kernel["Rust kernel: astra-kernel.wasm"]
    aero["aero/mod.rs: body drag overrides, scaled from the body's drag at Mach 0.3"]
    registry["aero/models.rs: registry swaps terms for the MMRocket model"]
    flight["sim/flight: air start at launch, rules.rs after each step: stop, condition rules, roll control PI on the control fin cant"]
    warn["staging.rs: separation under thrust warning"]
  end

  compile -->|"model buffer"| aero
  models -->|"model buffer"| registry
  registry --> aero
  options -->|"FlightOptions and FlightRule rows"| flight
  aero --> flight
  flight --> warn
```

astra takes a tree with shrouds and drag bumps as it is: `buildAstraDesign` turns them into their carriers, and a shroud's ends are read by `ts/mass/fairingEnds.ts`, which the app's panel, drawing and `.ork` writer also use. `.ork` files carry the parts as mmrocket-sim writes them, and AirStart, StopSimulation and RollControl as desktop's extensions (`flightExtensions.ts`). The event rules are the app's own and are kept with the simulation. Each departure from desktop OpenRocket is recorded in [DIVERGENCE.md](./DIVERGENCE.md).

## Build

**Requirements.** [rustup](https://rustup.rs/) and Node 24+. `rust-toolchain.toml` pins Rust **1.99.0** with the `wasm32-unknown-unknown` target and the `clippy` and `rustfmt` components; rustup installs all of it the first time `cargo` runs in this folder. Nothing else installs: `package.json` has no dependencies.

From `engine-astra/`:

```bash
npm run build    # cargo test, then the release build for wasm32-unknown-unknown, copied to
                 # ../web/public/engine/astra-kernel.wasm (= node build-kernel.mjs)
npm run check    # cargo test only: fails if ts/layout.generated.ts is stale (= --check)
npm run layout   # rewrite ts/layout.generated.ts from the kernel's structs, then cargo test (= --layout)
```

Every web test that touches astra reads the vendored `web/public/engine/astra-kernel.wasm`, so a kernel change shows in them only after `npm run build`. The rebuilt `.wasm` ships with the kernel change that made it.

The release profile (`kernel/Cargo.toml`) is `opt-level = 3`, `lto`, one codegen unit and `panic = "abort"`. The crate's one dependency is `libm`.

### The version

astra's version is the `[package] version` in `kernel/Cargo.toml`, and that is its only copy. `web/vite.config.ts` reads it at build time and the app's About dialog shows it beside the OpenRocket engine's version (from `engine-java/extract/UPSTREAM`); the build fails if it is missing. Bump it by hand when a kernel or front-end change ships that changes what astra computes or flies, then run `npm run build` so `Cargo.lock` and the vendored `.wasm` carry it.

It is not `LAYOUT_VERSION`. That number (below) is the buffer contract between the kernel and `ts/`, bumped on any layout change whether or not users would see a difference.

### The buffer layout

`kernel/src/layout.rs` is the layout. Its `#[repr(C)]` structs are what the compiler lays out, and the test `typescript_layout_is_current` writes their offsets, sizes and constants into `ts/layout.generated.ts` (`offset_of!`, `size_of`). The TypeScript never computes an offset, and `cargo test` fails while the committed file is stale. The file's header says what each buffer holds, in order.

**Bump `LAYOUT_VERSION`** on any change to a struct, a constant the buffers carry, or how a buffer or an answer is laid out. Then:

1. `npm run layout` regenerates the TypeScript.
2. The kernel refuses a buffer written for another version (`STATUS_BAD_VERSION`), so the recorded buffers in `kernel/tests/flights` and `kernel/tests/batches` must be recorded again (see "Re-recording" below).
3. The goldens stay the same unless the answer's own bytes changed. When they do, the goldens are rewritten as part of that change, and the change says why.

`ts/kernel.ts` checks `astra_layout_version` on load and refuses a kernel built for another layout, which also catches a stale cached `.wasm`.

### The kernel's exports

`lib.rs` exports plain `extern "C"` functions; there is no `wasm-bindgen`. The front end allocates input buffers with `astra_alloc` and frees them with `astra_free`. `astra_flight` and `astra_expression_replay` return answers the kernel allocates, with their length stored in front (`astra_answer_size`), freed by `astra_free_answer`. Everything else writes into an output buffer the caller sized and returns a `STATUS_*` code. The exports that read buffers have safe Rust twins (`flight`, `batch`, `check_model`, `aero_sweep`, ...) that the native tests call.

## Tests and saved answers

### Kernel (Rust)

From `engine-astra/kernel/`:

```bash
cargo test                          # every unit test in src/, the layout check, and the three suites below
cargo test --test flight_golden     # one suite
```

- **Unit tests** in `src/` check terms, models, the environment (the JDK's first `Random` draws for seed 42), motors, the expression folds and the summary windows against the Java's behavior.
- **`flight_golden.rs`**: each recorded flight in `tests/flights` (a model buffer and an options buffer the front end compiled) flown natively; its whole answer hashed (FNV-1a, the wall-clock computation time left out, and in an answer that flew the failure weight, which only a failure sets) and held line for line to `tests/flights/golden.txt`. `web/tests/engine/astraFlight.kernel.test.ts` flies the same buffers on the WASM build and must print the same lines: the math is deterministic, so native and WASM agree to the bit.
- **`batch_golden.rs`**: every recorded flight as a one-sample batch gives its flight's summary to the bit, and each recorded batch in `tests/batches` is held to `tests/batches/golden.txt` (its answer hashed the same way, each row that flew without its failure weight); `web/tests/engine/astraBatch.kernel.test.ts` checks the WASM build against the same lines.
- **`malformed_input.rs`**: every recorded buffer cut short at many lengths and with each count field set to 0, 1, a large count and `u32::MAX`, handed to every entry point. Each must answer with a status and never panic: in WASM a panic is a trap, which takes the kernel instance down.

### Re-recording fixtures and goldens

| env var                         | read by                                            | what it rewrites                                       |
| ------------------------------- | -------------------------------------------------- | ------------------------------------------------------ |
| `ASTRA_WRITE_LAYOUT=1`          | `layout.rs` (`npm run layout` sets it)             | `ts/layout.generated.ts`                               |
| `ASTRA_WRITE_FLIGHT_FIXTURES=1` | `web/tests/engine/astraFlight.kernel.test.ts`      | the buffers in `kernel/tests/flights`                  |
| `ASTRA_WRITE_BATCH_FIXTURES=1`  | `web/tests/engine/astraBatch.kernel.test.ts`       | the buffers in `kernel/tests/batches`                  |
| `ASTRA_WRITE_GOLDEN=1`          | `kernel/tests/flight_golden.rs`, `batch_golden.rs` | `tests/flights/golden.txt`, `tests/batches/golden.txt` |

After a layout change the old fixtures fail `cargo test`, and `build-kernel.mjs` runs `cargo test` before it builds, so `npm run layout` writes the TypeScript and then reports the failing goldens, and `npm run build` stops before vendoring. The web tests refuse a kernel built for another layout, so vendor the new kernel by hand first, then record the fixtures from `web/`, in PowerShell (Vitest needs it, see below):

```powershell
cd engine-astra/kernel
cargo build --release --target wasm32-unknown-unknown
Copy-Item target/wasm32-unknown-unknown/release/astra_kernel.wasm ../../web/public/engine/astra-kernel.wasm
cd ../../web
$env:ASTRA_WRITE_FLIGHT_FIXTURES = '1'; $env:ASTRA_WRITE_BATCH_FIXTURES = '1'
npm run test -- tests/engine/astraFlight.kernel.test.ts tests/engine/astraBatch.kernel.test.ts
Remove-Item Env:ASTRA_WRITE_FLIGHT_FIXTURES, Env:ASTRA_WRITE_BATCH_FIXTURES
cd ../engine-astra
npm run build                       # the goldens must pass on the new buffers; this vendors the kernel again
```

Rewrite a golden only for a **deliberate change of results** (a ported upstream fix, a matched OpenRocket behavior, a new answer format), and record what moved and why: in `DIVERGENCE.md` when it changes a difference from OpenRocket, and in the change itself otherwise. Then:

```powershell
$env:ASTRA_WRITE_GOLDEN = '1'; cargo test --test flight_golden --test batch_golden; Remove-Item Env:ASTRA_WRITE_GOLDEN
```

**Never** rewrite a golden for a refactor, a cleanup or a speedup. Those must leave `golden.txt` byte-identical, natively and in the WASM web tests; that is the proof that they changed no result.

### Web (TypeScript and the WASM build)

The front end and the vendored kernel are tested from `web/` by Vitest. **Run Vitest under PowerShell**: under Git Bash every file fails with "reading 'config'".

| tests (`web/tests/`)                                                                                                                                                       | what they hold                                                                                       |
| -------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------- |
| `engine/astraKernel.test.ts`, `astraBackend.test.ts`                                                                                                                       | the loader, layout refusal and memory; the adapter answering every contract read                     |
| `engine/astraMass`, `astraStatic`, `astraAero`, `astraTable`, `astraEnvironment`, `astraMotor` (`.kernel.test.ts`)                                                         | each slice against or-js (and or-wasm with `CONTRACT_WASM=1`), with its bands                        |
| `engine/astraFlight`, `astraFlightMessages`, `astraBatch`, `astraExpressions`, `astraMotorCurve` (`.kernel.test.ts`), `astraFlightOptions.test.ts`, `astraFormula.test.ts` | flights, failures, batches, custom expressions and motor curves against OpenRocket; the WASM goldens |
| `engine/astraScorecard.kernel.test.ts`                                                                                                                                     | the validation scorecard and its floors (`npm run score:astra` also writes the scorecards)           |
| `engine/astraCompareRun.kernel.test.ts`, `astraBench.kernel.test.ts`                                                                                                       | run only through `npm run compare:astra` and `npm run bench:astra`                                   |
| `contract/` (`contract.kernel.test.ts`, bands in `astraBands.ts`)                                                                                                          | every contract scenario on astra against the golden files, per model, to astra's bands               |

All but the compare run and the bench are part of `npm run test`. To run only astra's:

```powershell
cd web
npm run test -- tests/engine/astra tests/contract
```

`ASTRA_FLIGHT_NUDGE=1` makes `astraFlight.kernel.test.ts` fly each case again with the wind direction one ulp off (`ASTRA_FLIGHT_NUDGE=windAverage`: the wind's average) and print how far astra's own flight moves; that is how the bands for last-bit effects in `DIVERGENCE.md` were measured.

### Fuzzing against OpenRocket

`web/tests/engine/astraFuzz.kernel.test.ts` draws random valid designs and flight options (`web/tests/engine/fuzz/generate.ts`), runs every contract read on astra and on or-js, and holds each to the bands astra is held to everywhere else (`web/tests/contract/astraBands.ts`). A read past them is classified as the compare run classifies it (shifted, within or-wasm's bands, within astra's own last-bit spread); one that is none of these is shrunk to the smallest design that keeps it outside and written to `web/test-results/fuzz/<read>-<seed>-<index>.json`. It runs only on purpose, never in the unit suite. From `web/`, in PowerShell:

```powershell
npm run fuzz:astra -- --seed 7 --count 200                  # cases 0..199 of seed 7
npm run fuzz:astra -- --seed 7 --start 200 --count 50       # cases 200..249
npm run fuzz:astra -- --seed 7 --count 50 --no-shrink       # report, do not shrink
npm run fuzz:astra -- --seed 7 --count 200 --jobs 4         # four Vitest runs side by side, tallies summed
npm run fuzz:astra -- --case tests/engine/fuzz-cases/<file>.json   # replay one saved case
```

`--budget` is each run's seconds (150 by default): a case not started by then is counted as not reached. With `--jobs`, each run logs to `web/test-results/fuzz/log-*.txt`. A find worth keeping goes in `web/tests/engine/fuzz-cases/`, and its fix gets its own test (`astraFlightMessages.kernel.test.ts` holds the refusals and failures found this way).

## Before a change counts as done

CI (`.github/workflows/gates.yml`) checks on every pull request:

- the `astra` job (Linux), from `kernel/`: `cargo fmt --check`, `cargo clippy --all-targets -- -D warnings`, then `npm run check` (`cargo test`: the unit tests, the layout check, the goldens and `malformed_input.rs`);
- the `astra-wasm` job (Windows): a clean `cargo build --release` for `wasm32-unknown-unknown`, compared byte for byte with `web/public/engine/astra-kernel.wasm`. It fails when the vendored kernel is not the build of the source; run `npm run build` here and include the rebuilt `.wasm`. The build is reproducible across machines and checkout paths, but each panic location in the `.wasm` holds its source file's path with the host's separator, so a build on Linux or macOS differs from the Windows one: vendor the kernel from Windows. Moving lines in a source file moves those locations, so an edit that only adds a comment also needs `npm run build`;
- the `unit` job: every web test against the vendored `.wasm` (the astra kernel tests, the scorecard floors and the contract suite).

The contract run with or-wasm, the compare run, `npm run score:astra` (which rewrites `validation/`) and the bench stay manual, so a kernel or front end change is checked by hand:

1. **Kernel** (from `engine-astra/kernel/`): `cargo test`, `cargo clippy --all-targets -- -D warnings` and `cargo fmt --check`.
2. **Layout and build** (from `engine-astra/`): `npm run check` passes (layout current), and `npm run build` has vendored the `.wasm` the web tests read.
3. **Goldens**: `golden.txt` in `kernel/tests/flights` and `kernel/tests/batches` unchanged, unless the change is a documented result change.
4. **Web** (from `web/`, in PowerShell): `npm run test:quick` (typecheck, lint, which covers `engine-astra/ts`, and the unit suite with every astra kernel test and the contract suite).
5. **Contract**: `npm run contract`, and `npm run contract -- --wasm` to include or-wasm.
6. **Compare run**: `npm run compare:astra` flies astra against or-js over the sample designs and every `.ork` in the repo. Name groups to keep it short: `npm run compare:astra -- examples` (also `fixtures`, `engine-java`, or several).
7. **Scorecard**: `npm run score:astra` holds `engine-java/validation/floors.json`, classic and supersonic, and rewrites `engine-astra/validation/`; an aero change that moves a score shows there.
8. **Budgets**: `npm run bench:astra`, run alone (see [Performance](#performance)).
9. **Docs**: `npm run check -- format spell` for the prose, and `npm run check -- repo` after editing a guide under `docs/`.

## Policies

- **Follow the Java, operation order included.** Ports are close to verbatim: sums and products in the order OpenRocket's source has them, the same branches and clamps, the same messages. Where the TeaVM runtime departs from the Java source, astra follows the source (degree conversions are the worked example). Update the mapping table when you port a new function.
- **Deterministic math.** Every transcendental goes through `libm` (`kernel/src/aero/math.rs`), the square root aside, and random draws come from the kernel's `JavaRandom` (`sim/environment.rs`); why, and why the square root is safe, is in [docs/ENGINE.md, Inside astra](../docs/ENGINE.md#5-inside-astra). The host clock reaches a flight only as the computation time a `tc` expression reads, which the golden hash leaves out.
- **No allocation in the step loop.** Tables are sized when a flight starts; only recorded points, events and warnings grow.
- **The kernel never panics on input.** Every read goes through `bytes.rs`'s checked offsets and answers a status; `malformed_input.rs` holds that.
- **Every measured difference is recorded.** A difference from OpenRocket goes in `DIVERGENCE.md` with what it is, why, what it affects, its measured bound and the test that measures it. Loosening a band needs an entry ([docs/ENGINE.md, Verification](../docs/ENGINE.md#verification)).
- **No unmeasured claims.** A figure in a doc, a comment or a band comes from a named test or run.
- **Result-neutral changes are proven, not argued.** A refactor or speedup leaves both goldens byte-identical, native and WASM.

## Extension points

- **An alternative aero model.** Every aerodynamic calculation is already a `Term` in `kernel/src/aero/models.rs`, named for the function that holds it (37: 13 with a replacement, 24 slots). To replace a slot, write the alternative beside its function, branch on `m.replaces(Term::X)` at that call site and list it in `Term::has_replacement`; a test refuses a model that names a term with none. Then add an entry to `REGISTRY`, with its id as a `MODEL_*` constant in `layout.rs` (`npm run layout`). Each term asks the selected set whether it is replaced. On the front end, name it in `AERO_MODELS` (`ts/aero/compile.ts`); the design selects it by name (`ts/mass/build.ts`). The contract suite runs every scenario per model alone and combined.
- **An aerodynamic model the app offers.** A model is a set of those term replacements. Add its id to `AeroModelId` (`contract/types.ts`) and its row to `AERO_MODEL_TERMS` (`ts/aero/models.ts`), then its label and translations in the app (`services/flight/aeroModel.ts`). The contract carries only the id (`aeroModel`, `setAeroModel`, `setAeroModelDefault`), so nothing between the app and the kernel changes.
- **A contract read.** The seam is `web/src/engine/contract.ts`: add the read there, implement it in the OpenRocket adapter and in astra (`web/src/engine/backends/astra.ts` over `ts/design.ts`), add it to the scenario runner (`web/tests/contract/scenario.ts`) and its golden files (`npm run contract:bless`, a deliberate change only), and to the checks in `web/src/engine/backends/compare.ts`.
- **A kernel export.** An `extern "C"` function in `lib.rs` with a safe twin for the native tests, its signature in the `ts/kernel.ts` interface, and its buffers in `layout.rs`. Add it to `malformed_input.rs`.
- **Flight events.** `sim/events.rs` holds the event kinds and the queue; `sim/flight/dispatch.rs` is where each handled event triggers what follows (ignition, separation, deployment, its own case); `sim/flight/listeners.rs` is the after-each-step hook; `sim/flight/rules.rs` holds astra's own listeners (desktop's StopSimulation extension and the event rules; AirStart only places the rocket in `Flight::new`); `sim/expressions/reduce.rs` holds a batch's reductions (`REDUCE_*`: the value at apogee, and astra's own values at the first burnout, deployment and stage separation, which the OpenRocket backends refuse). These are where the planned uses of astra's events land (TODO.md, "Uses for astra's flight events": event-based figures, rules on events, event checks, per-event batch statistics).
