# engine-astra: astra, AstraRocket's own engine

astra is a rocket flight engine written as a **Rust kernel** (`kernel/`) compiled to WebAssembly. It builds a design from a JSON component tree, compiles it into flat buffers, evaluates the aerodynamics, flies the flight and runs batches. It follows OpenRocket's physics, and every known difference from OpenRocket is in [DIVERGENCE.md](./DIVERGENCE.md).

This repo builds the kernel and publishes it as `astra-kernel.wasm` in a GitHub release (see [Releases](#releases)). A host loads that file, writes JSON requests into the kernel's memory and reads JSON answers back (see [The kernel's exports](#the-kernels-exports)). Nothing in this repo depends on any host.

> License: GPL-3.0.

## How astra works

Everything that computes is in the kernel. Its front end (`kernel/src/front/`) does the once-per-design work and writes flat buffers; the hot path does the work over them and writes result buffers back, which the front end turns into JSON answers. The buffers never leave the kernel: a host and the kernel trade JSON through a design handle (`kernel/src/api.rs`).

```mermaid
flowchart TD
  host["Host: loads astra-kernel.wasm"]

  subgraph kernel["Rust kernel: astra-kernel.wasm"]
    api["api.rs: design handles, every read and setter by name, helpers"]
    subgraph front["Front end: kernel/src/front"]
      build["Build design: mass, CG, inertia, component info"]
      compile["Compile: flat model buffer, layout in layout.rs"]
      motors["Motor statistics and similarity"]
      chk["checkExpressions"]
      compileOps["Compile custom expressions: postfix ops"]
      opts["Flight options: conditions, air start, stop, rules, roll control"]
      results["Results: buffers to JSON answers"]
    end
    aero["Aero terms, alternative models, sweeps, worst theta, tables"]
    flight["Flight: integrator, events, staging, recovery, rules and custom expressions after each step"]
    batch["Batch runner: many flights at once, each returning only its summary figures and reduced expression figures, no time series"]
  end

  host -->|"JSON request"| api
  api --> build
  build --> compile
  api --> motors
  api --> chk
  chk --> compileOps
  api --> opts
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
  motors --> api
  results --> api
  api -->|"JSON answer and f64 columns"| host

  clock["Host clock: astra_now_ms import"] -.->|"tc only"| flight
```

- **API** (`kernel/src/api.rs`): a design is a handle, as in engine-java's facade. Every read, setter and helper takes JSON and answers JSON.
- **Build and compile** (`kernel/src/front/`, with `front/design.rs` and `front/aero/compile.rs`): the design tree becomes a flat, immutable model (positions, reference areas, mass breakdown, motors with timing, recovery devices, stage and event setup), once per design. The buffer layouts are `#[repr(C)]` structs in `kernel/src/layout.rs`, written and read only inside the kernel.
- **Aero** (`kernel/src/aero/`): one pure function per OpenRocket term, plus a registry of named term replacements (`models.rs`) that the model buffer's `ModelEntry` list selects.
- **Flight** (`kernel/src/sim/flight/`): an integrator over the flat model with events and staging as an explicit state machine. A single flight records full series; a batch returns only figures.

## Performance

Measured in Node on one worker against engine-java's WASM and JavaScript builds, on 2026-12-15 with kernel 0.5.0, from one run:

| design                      | test          | astra  | engine-java WASM | engine-java JavaScript |
| --------------------------- | ------------- | ------ | ---------------- | ---------------------- |
| a-simple-model-rocket       | one flight    | 4.7 ms | 85 ms            | 237 ms                 |
|                             | 100 flights   | 0.24 s | 16.0 s           | 45.4 s                 |
|                             | 1,000 flights | 2.4 s  | 155 s            | 452 s                  |
| dual-parachute-deployment   | one flight    | 4.5 ms | 89 ms            | 226 ms                 |
|                             | 100 flights   | 0.19 s | 11.2 s           | 28.7 s                 |
|                             | 1,000 flights | 1.9 s  | 116 s            | 292 s                  |
| two-stage-high-power-rocket | one flight    | 6.8 ms | 88 ms            | 229 ms                 |
|                             | 100 flights   | 0.28 s | 12.6 s           | 31.2 s                 |
|                             | 1,000 flights | 2.9 s  | 115 s            | 347 s                  |

Against WASM, that is 13 to 20 times faster for a flight and 40 to 66 times for a batch. Against JS, the fallback where a browser cannot run the WASM build, it is 34 to 51 times for a flight and 110 to 187 times for a batch. engine-java's WASM is itself 2.5 to 3 times faster than its JS. `npm run bench:astra -- --or` in the simulator's `web/` times all three. A batch gains the most because the kernel compiles each design once, flies every sample in one call and records no series, only the summary figures asked for.

## Layout

```
engine-astra/
  package.json            no deps, nothing to install: named entry points for build-kernel.mjs, and what a release packs
  build-kernel.mjs        test the kernel natively, build the release .wasm into dist/astra-kernel.wasm
  rust-toolchain.toml     the pinned Rust toolchain and WASM target
  .github/workflows/      ci.yml (the kernel check and the WASM build), release.yml (a v<version> tag's release)
  dist/                   the built astra-kernel.wasm (not committed)
  goldens/                the writer of kernel/tests/java: engine-java's facade on the JVM (npm run goldens);
                          mmrocket.mjs records mmrocket-sim's answers, mmrocket-exceptions.json the known differences
  DIVERGENCE.md           every measured difference from OpenRocket, with its bound
  doc/ATMOSPHERE.md       the atmosphere: the ISA, OpenRocket's extended ISA, RASAero II's, and the hot-pad gap
  doc/MODELS.md           the three aero models side by side, against RASAero II and measured flights
  validation/             the aero scorecards (classic and the MMRocket model)
  kernel/                 the Rust crate astra-kernel (cdylib for WASM, rlib for cargo test)
    src/
      lib.rs              the exported functions (astra_*), and the buffer reads behind them (flight, batch, ...)
      api.rs              design handles and the JSON calls: every design read and setter, and the helpers
      layout.rs           the #[repr(C)] buffer structs and LAYOUT_VERSION
      bytes.rs            the one place buffers are read and written, with checked offsets
      golden.rs           the golden line of a recorded flight or batch, printed natively and by the .wasm
      front/              the front end (not on the hot path)
        design.rs         the design built as the facade builds it, its setters and its static and aero reads
        design/           the design's flight, batch and motor reads
        tree.rs, factory.rs  the component tree and the facade's tree builder
        body.rs, fins.rs, rings.rs, external.rs, mass_objects.rs, assemblies.rs, motor.rs
                          each kind of part, as OpenRocket's components
        mass_calc.rs      mass, CG and inertia (MassCalculator)
        attachments.rs    fairings and drag bumps turned into their carriers
        math.rs, crmath.rs, text.rs  Coordinate and MathUtil, correctly rounded pow and trig, Java's number text
        aero/             the compile step: geometry, checkGeometry (check.rs), warnings, units, the model buffer
                          (compile.rs), sweeps, tables
        sim/              flight options (setup.rs) and results (result.rs), batches, motors, motor curves, guides,
                          rules, lookup tables, the host's observer (observe.rs) and extension (extend.rs)
        expressions/      custom expressions: OpenRocket's formula grammar, checks, and postfix ops for the kernel
      aero/               one module per OpenRocket calculator; models.rs is the alternative model registry
      sim/
        flight/           the flight: event loop, steppers, staging, recovery, tumble, warnings, recording
        expressions/      custom expressions evaluated after each step, and a batch's reductions
        motor/            thrust curves, motor states, ignition, motor and rocket mass over time
        batch.rs          the batch runner: many samples, summary figures only
        summary.rs        FlightData's summary figures, streamed as points arrive
        environment.rs    atmosphere, gravity, wind, java.util.Random
        rasaero_air.rs    RASAero II's atmosphere, flown only on the rasaeroA model for comparing with RASAero II
        events.rs         FlightEvent and the event queue (java.util.PriorityQueue's heap)
        observer.rs       a flight watched as it flies: the hooks' switch, read only
        extension.rs      a flight extended as it flies: the hooks' switch and what each may change
        mass.rs, geodetic.rs, vector.rs, clock.rs
    tests/
      flight_golden.rs    recorded flights flown natively, held to tests/flights/golden.txt
      batch_golden.rs     recorded batches flown natively, held to tests/batches/golden.txt
      java_goldens.rs     engine-java's recorded answers (tests/java) replayed through the front end
      mmrocket_model.rs   the MMRocket model held to mmrocket-sim's own answers (tests/mmrocket)
      rasaero_model.rs    the rasaeroA model: Modified Barrowman lift below Mach 0.9, RASAero's supersonic lift, bridged lift and drag, static figures at 4 deg, RASAero II's atmosphere
      malformed_input.rs  every entry point fed cut and corrupted buffers: a status, never a panic
      observer.rs         every .ork design watched: the same answer, and the observer told what it holds
      extension.rs        every .ork design extended by a hands-off extension: the same answer; each hook's effect
      flights/, batches/  the recorded buffers (*.bin) and each golden.txt
```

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

In the front end, each file's header names the OpenRocket code it follows (`kernel/src/front/design.rs`, `front/aero/compile.rs`, `front/sim/setup.rs`, `front/sim/result.rs`, `front/sim/motor_curve.rs`, `front/expressions/check.rs`).

### The fairing, drag bump, MMRocket model and flight extensions

astra flies parts and options that OpenRocket's core does not: the fairing and drag bump (both from mmrocket-sim), the MMRocket aerodynamic model and its rasaeroA variant, and desktop OpenRocket's AirStart, StopSimulation and RollControl extensions, plus event rules.

```mermaid
flowchart TD
  sim["Flight options: aeroModel, airStart, stopSimulation, rules, rollControl"]
  tree["Design tree, with fairing and protuberance parts"]

  subgraph kernel["Rust kernel: astra-kernel.wasm"]
    subgraph front["Front end: kernel/src/front"]
      carriers["attachments.rs, with_attachment_carriers: fairing to a 1-fin freeform strake, protuberance to a rail button that guides nothing, each with a CD_BODY override"]
      build["design.rs, design/flight.rs: build_design, rule_targets, control fin set"]
      compile["aero/compile.rs: AeroPart cd_body_mode, ratio, reference radius; control fin row"]
      models["design.rs, aero_model_terms: mmrocket to rogersKbf, supersonicAero, stubbyNoseFloor; rasaeroA to those, rasaeroCrossflow, rasaeroNewtonianFins, rasaeroFinPressure, rasaeroFriction, rasaeroBaseDrag, rasaeroNoseWave, rasaeroTransitions, rasaeroModifiedBarrowman and rasaeroSupersonicLift, with rasaeroRailGuide from a flight's railGuide option; aero/compile.rs: the ModelEntry list in the model buffer"]
      options["sim/rules.rs: air_start_fields, stop_fields, rule_rows, roll_fields"]
    end
    aero["aero/mod.rs: body drag overrides, scaled from the body's drag at Mach 0.3"]
    registry["aero/models.rs: registry swaps terms for the MMRocket and rasaeroA models"]
    flight["sim/flight: air start at launch, rules.rs after each step: stop, condition rules, roll control PI on the control fin cant"]
    warn["staging.rs: separation under thrust warning"]
  end

  tree --> carriers
  carriers --> build
  build --> compile
  sim -->|"aeroModel: mmrocket"| models
  sim --> options
  compile -->|"model buffer"| aero
  models -->|"model buffer"| registry
  registry --> aero
  options -->|"FlightOptions and FlightRule rows"| flight
  aero --> flight
  flight --> warn
```

The kernel takes a tree with fairings and drag bumps as it is: it turns them into their carriers as it builds the design (`with_attachment_carriers`), and reads a fairing's ends with `fairing_ends` (both in `kernel/src/front/attachments.rs`). Each departure from desktop OpenRocket is recorded in [DIVERGENCE.md](./DIVERGENCE.md).

## Build

**Requirements.** [rustup](https://rustup.rs/) and Node 24+. `rust-toolchain.toml` pins Rust **1.99.0** with the `wasm32-unknown-unknown` target and the `clippy` and `rustfmt` components; rustup installs all of it the first time `cargo` runs in this folder. Nothing else installs: `package.json` has no dependencies.

From `engine-astra/`:

```bash
npm run build    # cargo test, then the release build for wasm32-unknown-unknown, copied to
                 # dist/astra-kernel.wasm, with its size and SHA-256 printed (= node build-kernel.mjs)
npm run check    # the whole kernel check, as CI runs it: cargo fmt --check, cargo clippy
                 # --all-targets -D warnings, then cargo test (= --check)
node build-kernel.mjs --wasm   # only the release build into dist/astra-kernel.wasm, no tests
npm run goldens  # rewrite kernel/tests/java: each design in kernel/tests/designs/cases replayed
                 # through engine-java's facade on the JVM (ENGINE_JAVA when set, else ../engine-java)
npm run goldens:mmrocket  # record mmrocket-sim's own answers (MMROCKET_SIM when set, else
                 # ../../mmrocket-sim) into kernel/tests/mmrocket/aero.json and engine-java's validation/,
                 # with the known differences listed in goldens/mmrocket-exceptions.json
node goldens/run.mjs --serve <port>   # engine-java's facade on the JVM, answering a host's calls: the host's
                 # tests drive OpenRocket as desktop runs it through this
```

`dist/` is not committed.

The release profile (`kernel/Cargo.toml`) is `opt-level = 3`, `lto`, one codegen unit and `panic = "abort"`. The crate's one dependency is `libm`.

### The version

astra's version is the `[package] version` in `kernel/Cargo.toml`, and that is its only copy. The release tag carries it (`v<version>`), and so does the `.wasm` built from it: the kernel writes it into the file as a custom section named `astra_version` (its UTF-8 text, readable without running the kernel), and the `version` call answers it. `build-kernel.mjs` reads the section back from the `.wasm` it built and fails when it does not match `kernel/Cargo.toml`, so no release can carry a `.wasm` that names another version. Bump it by hand when a kernel or front-end change ships that changes what astra computes or flies, then run `npm run build` so `Cargo.lock` carries it. A release is made from that version (below).

It is not `LAYOUT_VERSION`. That number (below) is the buffer contract between the kernel's front end and its hot path, which the recorded buffers in `kernel/tests` carry, bumped on any layout change whether or not a host would see a difference.

### Releases

Bump the `[package] version` in `kernel/Cargo.toml`, run `npm run build` so `kernel/Cargo.lock` carries it, and merge the change to `master`. That is the whole release.

`.github/workflows/release.yml` runs on every push to `master`. When no release `v<version>` exists for the version in `kernel/Cargo.toml` (for version `0.3.0`, `v0.3.0`), it runs `npm run build` (the tests included), packs the npm tarball, writes `dist/SHA256SUMS` (`sha256sum` format, for the `.wasm` and the tarball), and creates the GitHub release and its tag on that commit, with three assets, `astra-kernel.wasm`, `astrarocket-engine-astra-<version>.tgz` and `SHA256SUMS`, at `https://github.com/AstraRocket/engine-astra/releases/download/v<version>/<name>`. The asset names are part of the release: do not rename them. When the release exists already, the workflow does nothing. To retry a release that failed, run the workflow from the Actions tab.

The tarball is how the simulator takes a release: `web/package.json` there names its URL as a dependency, so `npm ci` installs it. It is `npm pack` of this folder at the release's version (set from `kernel/Cargo.toml`, since `package.json` carries none), holding `dist/astra-kernel.wasm` (`files` in `package.json`) with `package.json`, `README.md` and `LICENSE`. `private` in `package.json` keeps it off the npm registry; it is only ever installed from the release.

### The buffer layout

`kernel/src/layout.rs` is the layout. Its `#[repr(C)]` structs are what the compiler lays out. The model, options, sample and result buffers stay inside the kernel: the front end writes them and the hot path reads them, and no other language sees an offset. The file's header says what each buffer holds, in order.

**Bump `LAYOUT_VERSION`** on any change to a struct, a constant the buffers carry, or how a buffer is laid out. Then:

1. The kernel refuses a buffer written for another version (`STATUS_BAD_VERSION`), so the recorded buffers in `kernel/tests/flights` and `kernel/tests/batches` must be recorded again (see "Re-recording" below).
2. The goldens stay the same unless the answer's own bytes changed. When they do, the goldens are rewritten as part of that change, and the change says why.

### The kernel's exports

`lib.rs` exports plain `extern "C"` functions; there is no `wasm-bindgen`. A host writes each request into memory from `astra_alloc` and frees it with `astra_free`. The kernel imports five functions from the module `astra`, and a host must supply all five to load it:

- `astra_now_ms()`: the host's monotonic clock in milliseconds (`kernel/src/sim/clock.rs`).
- `astra_observe_event(json, json_len, values, values_len)` and `astra_observe_step(sample, branch, values, values_len)`: a flight's observer (below). The kernel calls them only for a flight or batch asked to be watched, so a host that never asks can supply functions that do nothing.
- `astra_extend_message(json, json_len, values, values_len) -> i32` and `astra_extend(hook, branch, values, values_len) -> i32`: a flight's extension (below). The kernel calls them only for a flight or batch asked to be extended, so a host that never asks can supply functions that return 0.

- `astra_design_new(json)` builds a design from `{"tree", "lengthUnit"}` and answers its handle. `astra_design_free(handle)` frees it, and `astra_design_count()` counts the live ones.
- `astra_design_call(handle, json)` runs one of the design's reads or setters by name, `{"method", "args"}` (`kernel/src/api.rs`).
- `astra_call(json)` runs a helper that needs no design: `version` (the kernel's version as text, such as `"0.5.0"`), `checkExpressions`, `motorStatistics`, `motorSimilarity`, `fairingEnds`, `isLengthUnit`, `attachmentCarriers`, `surfaceBumpFrontalArea`, `aeroTableGrid`, `expressionSymbols`, `storedBits`, `seriesKeys`, and `flightGoldenLine` and `batchGoldenLine` for checking a WASM build against the native goldens.
- `astra_standard_pressure(altitude)` takes and returns a plain number.

Each JSON call answers in memory the kernel allocates, with its length stored in front (`astra_answer_size`), freed by `astra_free_answer`. An answer is the JSON's length (`u64`), the JSON (`{"ok": value}` or `{"error": message}`), zeros to 8 bytes, then a flight's series as raw `f64` columns. In the JSON, `{"$num": "NaN" | "Infinity" | "-Infinity" | "-0"}` is a number JSON cannot write, and `{"$f64": [start, length, missing]}` is a column. A trap leaves that instance dead; a host must load a fresh one. Memory the kernel cannot grow to also traps.

A host should check on load that the kernel has every export it calls, which also catches a stale cached `.wasm`.

#### Watching a flight

The `flight` and `batch` reads take a second argument, `{"events": bool, "steps": bool}`, to have the flight watched as it flies (`kernel/src/sim/observer.rs`, `kernel/src/front/sim/observe.rs`). Null or absent watches nothing. The observer only reads: a watched flight or batch answers exactly what an unwatched one does (`kernel/tests/observer.rs` holds that on every `.ork` design).

- `astra_observe_event` gets a message as JSON, with a point's values when it has one: `{"message": "begin", "sample", "again"}` when a flight begins, `{"message": "branch", "sample", "branch", "branchName"}` when a branch begins, and `{"message": "event", "sample", "branch", "type", "time", "source"?, "sourceId"?}` for each event, written as the answer writes it, with the branch's last point as it stands then.
- `astra_observe_step` gets each point the flight stores once it is final, when `steps` asks for them.
- A point's values are its series in the order the `seriesKeys` helper lists, NaN for one not finite. `sample` is a batch sample's index, null (-1 in `astra_observe_step`) for a flight.
- Branches come in the order the flight flies them, each separated stage's after the stack's. A branch after the first starts after its separation: the stack's points before it are not stepped again.
- A coast flight (the optimum delay's) and the rail exit probe's flight are never watched. A batch sample whose streamed summary needs a point it dropped is flown again in full, and begins again with `again` true.
- A host must not call into the kernel from inside an observer call.

#### Extending a flight

The `flight` and `batch` reads take a third argument naming the hooks a host's extension is called at, each a boolean: `start`, `end`, `preStep`, `postStep`, `event`, `wind`, `thrust`, `mass` and `aero` (`kernel/src/sim/extension.rs`, `kernel/src/front/sim/extend.rs`). They are OpenRocket's SimulationListener hooks. Null, absent, or every hook false extends nothing. What a hook writes back flows into the flight, so an extended flight falls outside the goldens. Its answer says `"extended": true`, as does each batch sample that flew.

- `astra_extend_message` gets these messages as JSON:
  - `{"message": "start", "sample", "again", "rocket", "stages", "mounts", "devices"}` when a flight begins. `stages` is listed by stage number and `devices` by device id, which is what an action names.
  - `{"message": "end", "sample", "failed"}` when the flight has ended.
  - `{"message": "event", ...}` for each event about to be handled (but the ALTITUDE events each step queues), written as the observer's, with the step values.
- `astra_extend` gets every other hook with its values. The layouts are the constants in `sim/extension.rs`:
  - Every hook but start and end begins with a point: the time, position, velocity, orientation quaternion and rotation.
  - The step hooks and the event hook then carry the branch's flags and stage, room for up to 8 actions (end the branch, deploy a device, ignite a stage's motors, separate a stage, each with a delay), and the branch's last stored point in `seriesKeys` order.
  - A step hook may change the state, all but the time.
  - `wind`, `thrust`, `mass` and `aero` are called at every evaluation: an RK4 step evaluates four points. They may change the wind, the thrust, the mass with its CG and inertias, and the normal, pitch, side, yaw, roll and drag coefficients. `aero` is called only under the flight stepper, not under recovery or tumbling.
- The host writes its changes in place and answers 0 to go on, 1 to skip an event, or 2 to stop. A stop fails the flight ("an extension stopped the flight") at the next step, and no hook is called after it but `end`.
- An extended flight flies neither the coast flight that finds the optimum delay nor the rail exit probe's flight, because an extension's state cannot be copied into them. Where the optimum delay needed the coast flight it is NaN, and a rail length asked for is NaN.
- A batch sample flown again in full starts again with `again` true.
- A host must not call into the kernel from inside an extension call. Watching and extending can be asked for in the same call.

The buffer reads behind the API (`flight`, `batch`, `check_model`, `aero_sweep`, ...) are public Rust functions in `lib.rs`, which the native tests call.

## Tests and saved answers

From `engine-astra/kernel/`:

```bash
cargo test                          # every unit test in src/ and the suites below
cargo test --test flight_golden     # one suite
```

- **Unit tests** in `src/` check terms, models, the environment (the JDK's first `Random` draws for seed 42), motors, the expression folds and the summary windows against the Java's behavior.
- **`flight_golden.rs`**: each recorded flight in `tests/flights` (a model buffer and an options buffer the front end compiled) flown natively; its whole answer hashed (FNV-1a, the wall-clock computation time left out, and in an answer that flew the failure weight, which only a failure sets) and held line for line to `tests/flights/golden.txt`. The math is deterministic, so a WASM build flying the same buffers prints the same lines (`flightGoldenLine`).
- **`batch_golden.rs`**: every recorded flight as a one-sample batch gives its flight's summary to the bit, and each recorded batch in `tests/batches` is held to `tests/batches/golden.txt` (its answer hashed the same way, each row that flew without its failure weight). A WASM build prints the same lines (`batchGoldenLine`).
- **`java_goldens.rs`**: each design in `tests/java` (written by `npm run goldens`) replayed through the front end against engine-java's answers: its refusals word for word, its figures to 1e-12 relative.
- **`mmrocket_model.rs`**: the MMRocket model against mmrocket-sim's own recorded answers (`npm run goldens:mmrocket`): the drag, CP and CNa of 249 designs to Mach 5 and the drag of 222 with a nozzle burning, to 1e-6 relative, and 11 flights to 1%. Their forces while turning (CN, Cm, roll, and pitch and yaw damping) are held to 2e-6 in `src/front/aero/mmrocket_forces.rs`, inside the crate because no public call gives them. `goldens/mmrocket-exceptions.json` excepts known differences: roll force and total roll on the 63 designs with canted fins. Then the model's two fixes OpenRocket lacks. The base drag of 15 designs with in-line pods is held to mmrocket-sim v0.249's own answers (`tests/mmrocket`), and a motor lit after launch steps on its thrust curve's points; with the model off both behave as OpenRocket does.
- **`malformed_input.rs`**: every recorded buffer cut short at many lengths and with each count field set to 0, 1, a large count and `u32::MAX`, handed to every entry point. Each must answer with a status and never panic: in WASM a panic is a trap, which takes the kernel instance down.

### Re-recording fixtures and goldens

The recorded buffers in `kernel/tests/flights` and `kernel/tests/batches` are what the front end compiles, read out through a design's `flightBuffers` and `batchBuffers` reads. After a layout change the old ones fail `cargo test`, and `build-kernel.mjs` runs `cargo test` before it builds, so `npm run build` stops before it writes `dist/`. Build the new kernel without the tests first (`node build-kernel.mjs --wasm`), record the buffers again from those reads on that build, then check them here:

```bash
npm run build    # the goldens must pass on the new buffers
```

Rewrite a golden only for a **deliberate change of results** (a ported upstream fix, a matched OpenRocket behavior, a new answer format), and record what moved and why: in `DIVERGENCE.md` when it changes a difference from OpenRocket, and in the change itself otherwise. Then:

```powershell
$env:ASTRA_WRITE_GOLDEN = '1'; cargo test --test flight_golden --test batch_golden; Remove-Item Env:ASTRA_WRITE_GOLDEN
```

**Never** rewrite a golden for a refactor, a cleanup or a speedup. Those must leave `golden.txt` byte-identical, natively and on the WASM build; that is the proof that they changed no result.

## Before a change counts as done

CI (`.github/workflows/ci.yml`) runs on every pull request (and on every push to a branch with one open), on Linux: `npm run check`, which is `cargo fmt --check`, `cargo clippy --all-targets -- -D warnings`, then `cargo test` (the unit tests, the goldens, engine-java's goldens and `malformed_input.rs`); then `node build-kernel.mjs --wasm`, so a broken WASM build fails it.

1. **Kernel**: `npm run check` passes (rustfmt, clippy and the tests).
2. **Build**: `npm run build` has written `dist/astra-kernel.wasm`.
3. **Goldens**: `golden.txt` in `kernel/tests/flights` and `kernel/tests/batches` unchanged, unless the change is a documented result change.

## Policies

- **Follow the Java, operation order included.** Ports are close to verbatim: sums and products in the order OpenRocket's source has them, the same branches and clamps, the same messages. Where the TeaVM runtime departs from the Java source, astra follows the source (degree conversions are the worked example). Update the mapping table when you port a new function.
- **Deterministic math.** Every transcendental goes through `libm` (`kernel/src/aero/math.rs`), the square root aside (IEEE 754 requires it correctly rounded everywhere), and random draws come from the kernel's `JavaRandom` (`sim/environment.rs`). The host clock reaches a flight only as the computation time a `tc` expression reads, which the golden hash leaves out.
- **No allocation in the step loop.** Tables are sized when a flight starts; only recorded points, events and warnings grow.
- **The kernel never panics on input.** Every read goes through `bytes.rs`'s checked offsets and answers a status; `malformed_input.rs` holds that.
- **Every measured difference is recorded.** A difference from OpenRocket goes in `DIVERGENCE.md` with what it is, why, what it affects, its measured bound and the test that measures it.
- **No unmeasured claims.** A figure in a doc, a comment or a band comes from a named test or run.
- **Result-neutral changes are proven, not argued.** A refactor or speedup leaves both goldens byte-identical, native and WASM.

## Extension points

- **An alternative aero model.** Every aerodynamic calculation is already a `Term` in `kernel/src/aero/models.rs`, named for the function that holds it (49: 36 with a replacement, 13 slots). To replace a slot, write the alternative beside its function, branch on `m.replaces(Term::X)` at that call site and list it in `Term::has_replacement`; a test refuses a model that names a term with none. Then add an entry to `REGISTRY`, with its id as a `MODEL_*` constant in `layout.rs`. Each term asks the selected set whether it is replaced. In the front end, map its name to that id in `model_id` (`kernel/src/front/aero/compile.rs`) and add the name to `AERO_MODEL_NAMES` (`kernel/src/front/design.rs`); the design selects it by name.
- **A named aerodynamic model.** A model a host selects by name (`setAeroModel`) is a set of those term replacements: its term list goes in `aero_model_terms` (`kernel/src/front/design.rs`).
- **A design read or helper.** Most new work is a method or helper in `kernel/src/api.rs`'s JSON dispatch, which needs no new export.
- **A kernel export.** A new `extern "C"` function goes in `lib.rs`; a host calls it by that name. A new buffer read gets its struct in `layout.rs` and a case in `malformed_input.rs`.
- **Flight events.** `sim/events.rs` holds the event kinds and the queue; `sim/flight/dispatch.rs` is where each handled event triggers what follows (ignition, separation, deployment, its own case); `sim/flight/listeners.rs` is the after-each-step hook; `sim/flight/rules.rs` holds astra's own listeners (desktop's StopSimulation extension and the event rules; AirStart only places the rocket in `Flight::new`); `sim/expressions/reduce.rs` holds a batch's reductions (`REDUCE_*`: the value at apogee, and astra's own values at the first burnout, deployment and stage separation).
