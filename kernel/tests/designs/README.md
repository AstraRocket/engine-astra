# The front end's designs

The inputs the front end is checked on, and nothing else: no answers. `npm run goldens` in engine-astra replays each one through engine-java's facade on the JVM and writes the answers to `tests/java/`, which `tests/java_goldens.rs` holds the Rust front end to (`engine-astra/PORT.md`).

## The designs

285 in all, each one file under `cases/`:

- **53 from `.ork` files:** every flight configuration of the 19 distinct sample designs and e2e fixtures, through the host's importer;
- **10 saved fuzz cases**, several of them trees the front end refuses on purpose;
- **200 generated fuzz cases** (`drawCase(1, 0..199)`), each with its own drawn options, aero flags, sweep and batch;
- **15 hand-written designs** (`warnings_*`), each raising a geometry or calculator warning no other design reaches: pods on the axis forward of the nose, across it, inside the tube, past the tail and flush at a joint; a zero-length tube; a zero-area fin set; one tube fin and overlapping tube fins; and the same small step in diameter in each length unit, which only some units print as a step.
- **3 hand-written nozzle designs** (`nozzle_*`): one of the `.ork` designs with its own nozzle exit on each motor, as desktop OpenRocket saves it in `<motor>`, one of them wider than its motor; a motor with its own exit under a stage with a typed one, which flies instead; and the first again on the MMRocket model with each motor's published throat, so the tail-off fades its pressure thrust and base relief.
- **2 hand-written recovery designs** (`recovery_*`), both the last nozzle design on the MMRocket model: one with a spill hole in each of its three chutes, one of them wider than the cap; and one with no chute ever opening, in calm air, in 2 m/s of wind and on RK6, where every branch stays nose first and the tumbling rule adds no TUMBLE event.
- **2 hand-written weight designs** (`weights_*`), which fly nothing: long canted fin roots whose front reaches past the body; and a coupler with a ring in it, an engine block and a ring, none with an outer radius, at the back of a nose cone.

## One design

| Field | What |
|---|---|
| `id`, `source` | the design, and where it came from |
| `input` | `tree` (the host's design, as the front end receives it) and `lengthUnit` (the unit warning texts compare in) |
| `calls` | each setter, in order, as `[name, ...arguments]` |
| `sweep` | the aero sweep to read: `machMin`, `machMax`, `machStep`, `aoaDeg`, `thetaDeg`, `rollRate` |
| `flights` | the options of each flight, in order |
| `batch` | the batch request: `base`, `samples`, `metrics`, and `expressions` (each with its `reduction`) when it has any |

`helpers.json` holds the inputs of the helpers a host calls directly: `checkExpressions` (200 fuzzed lists, then 10 written to reach each symbol and formula fault, index and range parsing, and the Unicode cases Java's character classes decide), `motorStatistics`, `motorSimilarity` (pairs `a`, `b` by index into `motorStatistics`), `fairingEnds` and `isLengthUnit`. engine-java answers each at its input's index in `tests/java/helpers.json`, `isLengthUnit` as the unit `setLengthUnit` leaves from cm and from m; `fairingEnds` has no facade read.

engine-java answers each flight with `simulateJson`'s result, its series thinned to stay small: each column keeps its length and the rows a `stride` apart from the first, plus the last (`{stride, columns: {key: {length, rows}}}`).

The batch request is answered as a host's OpenRocket backend answers it: one BatchSummary per sample, `{figures, expressions?}` or `{error}`.

A number is a JSON number written as the shortest text that reads back to the same double. The four values JSON cannot hold are `{"$num": "-0" | "NaN" | "Infinity" | "-Infinity"}`.
