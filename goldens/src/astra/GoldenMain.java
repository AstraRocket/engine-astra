package astra;

import api.JsonLite;
import api.OpenRocketEngine;
import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.BarrowmanCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.aerodynamics.RASAeroDragCalculator;
import info.openrocket.core.aerodynamics.RASAeroStabilityCalculator;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.motor.MotorConfiguration;
import info.openrocket.core.rocketcomponent.ComponentAssembly;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.MotorMount;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import java.util.HashMap;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.stream.Stream;

/**
 * engine-astra's goldens: each design replayed through the facade on the JVM, as a host's OpenRocket backend drives
 * it, and the facade's answers written down for the astra kernel to be held to (engine-astra/PORT.md).
 *
 * <p>Arguments: the directory of design inputs (engine-astra/kernel/tests/designs/cases: each a JSON file with
 * `id`, `input.tree`, `input.lengthUnit` and `calls`, each call `[name, ...arguments]`), and the directory to write to. Numbers JSON cannot hold arrive and leave as {"$num": "-0" | "NaN" |
 * "Infinity" | "-Infinity"}.
 */
public final class GoldenMain {
    /** The contract's PLUGGED_DELAY: an ejection delay at or above it is a plugged motor, Motor.PLUGGED_DELAY. */
    private static final double PLUGGED_DELAY = 1e9;

    /** worstThetaDeg's points: the host's default (Mach 0.3, 0 degrees) and one supersonic at an angle. */
    private static final double[][] WORST_THETA_AT = { { 0.3, 0 }, { 1.2, 5 } };

    /** aeroForces' points: Mach, angle of attack and roll angle (rad). */
    private static final double[][] FORCES_AT = {
        { 0.3, 0, 0 },
        { 0.8, Math.toRadians(4), Math.toRadians(30) },
        { 1.6, Math.toRadians(8), Math.toRadians(45) },
    };

    /** The aero table's direct evaluation points: Mach and angle of attack (rad). */
    private static final double[][] POINT_AT = { { 0.5, Math.toRadians(2) }, { 1.2, Math.toRadians(6) } };

    /** Sweep options beyond the design's own: a Mach-altitude table, then each refusal getAeroSweep gives. */
    private static final String[] SWEEP_PROBES = {
        "{\"machMin\":0.5,\"machMax\":1.5,\"machStep\":0.25,\"machAlt\":[[0.4,1000],[1.0,5000],[2,12000]]}",
        "{\"machMin\":2,\"machMax\":1}",
        "{\"machMin\":0,\"machMax\":1000000000,\"machStep\":0.000001}",
        "{\"machAlt\":[[0.5]]}",
        "{\"machAlt\":5}",
    };

    /** worstThetaDeg's refusals: a negative Mach number, and an angle past the magnitude limit. */
    private static final double[][] WORST_THETA_PROBES = { { -1, 0 }, { 0.3, 2e6 } };

    /** The facade's RocketCtx flags as the replayed setters left them, for the calculator its reads build. */
    private static boolean rogersKbf;
    private static boolean supersonicAero;
    private static boolean stubbyNoseFloor;

    public static void main(String[] args) throws IOException {
        Path inputs = Paths.get(args[0]);
        Path out = Paths.get(args[1]).resolve("cases");
        Files.createDirectories(out);
        List<Path> files = new ArrayList<>();
        try (Stream<Path> s = Files.list(inputs)) {
            s.filter(p -> p.toString().endsWith(".json")).sorted().forEach(files::add);
        }
        List<Object> index = new ArrayList<>();
        for (Path f : files) {
            Map<String, Object> c = JsonLite.parseObject(Files.readString(f, StandardCharsets.UTF_8));
            Map<String, Object> answer = capture(c);
            String name = f.getFileName().toString();
            Files.writeString(out.resolve(name), write(answer) + "\n", StandardCharsets.UTF_8);
            Map<String, Object> entry = new LinkedHashMap<>();
            entry.put("id", c.get("id"));
            entry.put("file", "cases/" + name);
            index.add(entry);
        }
        Map<String, Object> top = new LinkedHashMap<>();
        top.put("jvm", System.getProperty("java.vendor") + " " + System.getProperty("java.runtime.version"));
        top.put("cases", index);
        Files.writeString(Paths.get(args[1]).resolve("index.json"), write(top) + "\n", StandardCharsets.UTF_8);
        System.out.println("astra goldens: " + files.size() + " designs written to " + Paths.get(args[1]));
        Path helpers = inputs.resolveSibling("helpers.json");
        if (Files.exists(helpers)) {
            Map<String, Object> h = JsonLite.parseObject(Files.readString(helpers, StandardCharsets.UTF_8));
            Files.writeString(Paths.get(args[1]).resolve("helpers.json"), write(captureHelpers(h)) + "\n", StandardCharsets.UTF_8);
            System.out.println("astra goldens: helpers written");
        }
    }

    /**
     * The facade's free reads on helpers.json's inputs, each answer at its input's index: checkExpressions,
     * getMotorStatistics, getMotorSimilarity and setLengthUnit (the default unit after it, from cm and from m).
     */
    @SuppressWarnings("unchecked")
    private static Map<String, Object> captureHelpers(Map<String, Object> h) {
        Map<String, Object> out = new LinkedHashMap<>();
        List<Object> checks = new ArrayList<>();
        for (Object list : (List<Object>) h.get("checkExpressions")) {
            Map<String, Object> request = new LinkedHashMap<>();
            request.put("expressions", decode(list));
            checks.add(envelope(OpenRocketEngine.checkExpressions(write(request))));
        }
        out.put("checkExpressions", checks);

        List<double[][]> curves = new ArrayList<>();
        List<Object> stats = new ArrayList<>();
        for (Object o : (List<Object>) h.get("motorStatistics")) {
            List<Object> points = (List<Object>) decode(o);
            double[] times = new double[points.size()];
            double[] thrusts = new double[points.size()];
            for (int i = 0; i < times.length; i++) {
                List<Object> p = (List<Object>) points.get(i);
                times[i] = number(p.get(0));
                thrusts[i] = number(p.get(1));
            }
            curves.add(new double[][] {times, thrusts});
            stats.add(envelope(OpenRocketEngine.getMotorStatistics(times, thrusts)));
        }
        out.put("motorStatistics", stats);

        List<Object> similar = new ArrayList<>();
        for (Object o : (List<Object>) h.get("motorSimilarity")) {
            Map<String, Object> pair = (Map<String, Object>) o;
            double[][] a = curves.get(((Double) pair.get("a")).intValue());
            double[][] b = curves.get(((Double) pair.get("b")).intValue());
            Map<String, Object> m = new LinkedHashMap<>();
            try {
                m.put("ok", OpenRocketEngine.getMotorSimilarity(a[0], a[1], b[0], b[1]));
            } catch (Throwable e) {
                m = error(e);
            }
            similar.add(m);
        }
        out.put("motorSimilarity", similar);

        List<Object> units = new ArrayList<>();
        for (Object o : (List<Object>) h.get("isLengthUnit")) {
            String symbol = (String) o;
            Map<String, Object> m = new LinkedHashMap<>();
            for (String from : new String[] {"cm", "m"}) {
                OpenRocketEngine.setLengthUnit(from);
                OpenRocketEngine.setLengthUnit(symbol);
                m.put(from, info.openrocket.core.unit.UnitGroup.UNITS_LENGTH.getDefaultUnit().getUnit());
            }
            units.add(m);
        }
        out.put("setLengthUnit", units);
        OpenRocketEngine.setLengthUnit("cm");
        return out;
    }

    @SuppressWarnings("unchecked")
    private static Map<String, Object> capture(Map<String, Object> c) {
        Map<String, Object> input = (Map<String, Object>) c.get("input");
        // JSON.stringify's view of the tree, which is what the host hands buildRocket: -0 is 0, NaN and infinity null.
        Object tree = asStringified(decode(input.get("tree")));
        String unit = input.get("lengthUnit") instanceof String ? (String) input.get("lengthUnit") : "cm";
        List<Object> calls = c.get("calls") instanceof List ? (List<Object>) c.get("calls") : List.of();

        Map<String, Object> answer = new LinkedHashMap<>();
        answer.put("id", c.get("id"));
        answer.put("source", c.get("source"));
        Map<String, Object> in = new LinkedHashMap<>();
        in.put("tree", tree);
        in.put("lengthUnit", unit);
        if (c.get("sweep") != null) in.put("sweep", c.get("sweep"));
        if (c.get("flights") instanceof List) in.put("flights", c.get("flights"));
        if (c.get("batch") instanceof Map) in.put("batch", c.get("batch"));
        answer.put("input", in);

        OpenRocketEngine.setLengthUnit(unit);
        rogersKbf = supersonicAero = stubbyNoseFloor = false;
        int handle;
        try {
            handle = OpenRocketEngine.buildRocket(write(tree));
        } catch (Throwable e) {
            answer.put("build", error(e));
            return answer;
        }
        answer.put("build", ok());
        try {
            List<Object> replayed = new ArrayList<>();
            for (Object o : calls) {
                List<Object> call = (List<Object>) decode(o);
                Map<String, Object> row = new LinkedHashMap<>();
                row.put("call", call);
                Map<String, Object> result;
                try {
                    apply(handle, call);
                    result = ok();
                } catch (Throwable e) {
                    result = error(e);
                }
                row.put("result", result);
                replayed.add(row);
            }
            answer.put("calls", replayed);

            Map<String, Object> reads = new LinkedHashMap<>();
            reads.put("componentMasses", envelope(OpenRocketEngine.getComponentMasses(handle)));
            Map<String, Object> infos = new LinkedHashMap<>();
            for (String id : partIds(tree)) {
                infos.put(id, envelope(OpenRocketEngine.getComponentInfo(handle, id)));
            }
            reads.put("componentInfo", infos);
            reads.put("staticInfo", envelope(OpenRocketEngine.getStaticInfo(handle)));
            Object stages = envelope(OpenRocketEngine.getRockSimStageFigures(handle));
            // The envelope carries its stages under a key; the host reads only them.
            if (stages instanceof Map && ((Map<String, Object>) stages).containsKey("ok")) {
                Object v = ((Map<String, Object>) stages).get("ok");
                Map<String, Object> wrapped = new LinkedHashMap<>();
                wrapped.put("ok", v instanceof Map ? ((Map<String, Object>) v).get("stages") : v);
                stages = wrapped;
            }
            reads.put("stageFigures", stages);
            Object sweep = c.get("sweep") instanceof Map ? decode(c.get("sweep")) : new LinkedHashMap<String, Object>();
            reads.put("aeroSweep", envelope(OpenRocketEngine.getAeroSweep(handle, write(sweep))));
            List<Object> worst = new ArrayList<>();
            for (double[] at : WORST_THETA_AT) {
                Map<String, Object> row = new LinkedHashMap<>();
                row.put("at", List.of(at[0], at[1]));
                Map<String, Object> result;
                try {
                    result = new LinkedHashMap<>();
                    result.put("ok", OpenRocketEngine.getWorstThetaDeg(handle, at[0], at[1]));
                } catch (Throwable e) {
                    result = error(e);
                }
                row.put("answer", result);
                worst.add(row);
            }
            reads.put("worstThetaDeg", worst);
            Rocket rocket = OpenRocketEngine.getRocketForTesting(handle);
            // The CP at the worst angle, which getWorstCP returns and the facade drops: where the CP is flat across
            // roll angles, the angle is a tie the last bit decides, and the CP is what can be held to.
            for (int i = 0; i < WORST_THETA_AT.length; i++) {
                double[] at = WORST_THETA_AT[i];
                Map<String, Object> row = (Map<String, Object>) worst.get(i);
                if (((Map<String, Object>) row.get("answer")).containsKey("ok")) {
                    FlightConfiguration config = rocket.getSelectedConfiguration();
                    row.put("cp", calculator().getWorstCP(config,
                            conditions(config, at[0], Math.toRadians(at[1]), 0), new WarningSet()).getX());
                }
            }
            List<Object> forces = new ArrayList<>();
            for (double[] at : FORCES_AT) {
                Map<String, Object> row = new LinkedHashMap<>();
                row.put("at", List.of(at[0], at[1], at[2]));
                row.put("answer", guarded(() -> forcesAt(rocket, at[0], at[1], at[2])));
                forces.add(row);
            }
            reads.put("aeroForces", forces);
            List<Object> points = new ArrayList<>();
            for (double[] at : POINT_AT) {
                Map<String, Object> row = new LinkedHashMap<>();
                row.put("at", List.of(at[0], at[1]));
                row.put("answer", guarded(() -> pointAt(rocket, at[0], at[1])));
                points.add(row);
            }
            reads.put("aeroPoint", points);
            List<Object> sweeps = new ArrayList<>();
            for (String options : SWEEP_PROBES) {
                Map<String, Object> row = new LinkedHashMap<>();
                row.put("options", JsonLite.parse(options));
                row.put("answer", envelope(OpenRocketEngine.getAeroSweep(handle, options)));
                sweeps.add(row);
            }
            reads.put("aeroSweepProbes", sweeps);
            List<Object> thetas = new ArrayList<>();
            for (double[] at : WORST_THETA_PROBES) {
                Map<String, Object> row = new LinkedHashMap<>();
                row.put("at", List.of(at[0], at[1]));
                row.put("answer", guarded(() -> OpenRocketEngine.getWorstThetaDeg(handle, at[0], at[1])));
                thetas.add(row);
            }
            reads.put("worstThetaProbes", thetas);
            answer.put("reads", reads);
            List<Object> flights = new ArrayList<>();
            if (c.get("flights") instanceof List) {
                for (Object o : (List<Object>) c.get("flights")) {
                    String raw = OpenRocketEngine.simulateJson(handle, write(asStringified(simulateOptions((Map<String, Object>) decode(o)))));
                    flights.add(thinned(envelope(raw, parseLarge(raw))));
                }
            }
            answer.put("flights", flights);
            if (c.get("batch") instanceof Map) answer.put("batch", batch(handle, (Map<String, Object>) decode(c.get("batch"))));
        } finally {
            OpenRocketEngine.free(handle);
        }
        return answer;
    }

    /**
     * A batch as a host's OpenRocket backend runs it: each sample flown
     * over the base in summary mode with the batch's expressions and no others, answering the asked figures (null
     * where not finite) and each expression's reduction, or the flight's error.
     */
    @SuppressWarnings("unchecked")
    private static List<Object> batch(int handle, Map<String, Object> request) {
        Map<String, Object> base = request.get("base") instanceof Map ? (Map<String, Object>) request.get("base") : Map.of();
        List<Object> metrics = request.get("metrics") instanceof List ? (List<Object>) request.get("metrics") : List.of();
        List<Object> expressions =
                request.get("expressions") instanceof List ? (List<Object>) request.get("expressions") : List.of();
        List<Object> out = new ArrayList<>();
        for (Object s : (List<Object>) request.get("samples")) {
            Map<String, Object> options = new LinkedHashMap<>(base);
            options.putAll((Map<String, Object>) s);
            options.put("series", "summary");
            options.remove("expressions");
            if (!expressions.isEmpty()) {
                List<Object> flown = new ArrayList<>();
                for (Object e : expressions) {
                    Map<String, Object> spec = new LinkedHashMap<>((Map<String, Object>) e);
                    spec.remove("reduction");
                    flown.add(spec);
                }
                options.put("expressions", flown);
            }
            Map<String, Object> row = new LinkedHashMap<>();
            try {
                // OpenRocketEngine.ts simulate: an aeroModel in the options is set on the design first.
                if (options.get("aeroModel") != null) apply(handle, List.of("setAeroModel", options.get("aeroModel")));
                String raw = OpenRocketEngine.simulateJson(handle, write(asStringified(simulateOptions(options))));
                Map<String, Object> answer = envelope(raw, parseLarge(raw));
                if (answer.containsKey("error")) {
                    row.put("error", answer.get("error"));
                } else {
                    Map<String, Object> result = (Map<String, Object>) answer.get("ok");
                    Map<String, Object> summary =
                            result.get("summary") instanceof Map ? (Map<String, Object>) result.get("summary") : Map.of();
                    Map<String, Object> figures = new LinkedHashMap<>();
                    for (Object m : metrics) figures.put((String) m, finite(summary.get(m)));
                    row.put("figures", figures);
                    if (!expressions.isEmpty()) {
                        Map<String, Object> series =
                                result.get("series") instanceof Map ? (Map<String, Object>) result.get("series") : Map.of();
                        row.put("expressions", reduceExpressions(series, expressions));
                    }
                }
            } catch (Throwable e) {
                row = error(e);
            }
            out.add(row);
        }
        return out;
    }

    private static Object finite(Object v) {
        return v instanceof Double && Double.isFinite((Double) v) ? v : null;
    }

    /** MathUtil.equals: relative, absolute near zero. */
    private static boolean mathEquals(double a, double b) {
        double epsilon = 1e-8;
        double absb = Math.abs(b);
        if (absb < epsilon / 2) return Math.abs(a) < epsilon / 2;
        return Math.abs(a - b) < epsilon * absb;
    }

    /**
     * The batch's expression figures from a flight, as a host's batch reduces them: each requested
     * expression's series in the first branch reduced, null for one that did not fly (a fault, or a repeated symbol,
     * which only its first use can have) or has no finite value. The apogee is the first point whose altitude equals
     * the highest within MathUtil.EPSILON, as FlightData.calculateInterestingValues finds it.
     */
    @SuppressWarnings("unchecked")
    private static List<Object> reduceExpressions(Map<String, Object> series, List<Object> expressions) {
        List<Object> altitude = series.get("altitude") instanceof List ? (List<Object>) series.get("altitude") : List.of();
        double highest = Double.NaN;
        for (Object a : altitude) {
            if (a instanceof Double && (Double.isNaN(highest) || (Double) a > highest)) highest = (Double) a;
        }
        int apogee = -1;
        for (int i = 0; i < altitude.size(); i++) {
            if (altitude.get(i) instanceof Double && mathEquals((Double) altitude.get(i), highest)) {
                apogee = i;
                break;
            }
        }
        List<String> symbols = new ArrayList<>();
        for (Object e : expressions) symbols.add(String.valueOf(((Map<String, Object>) e).get("symbol")).trim());
        List<Object> out = new ArrayList<>();
        for (int i = 0; i < expressions.size(); i++) {
            Object values = series.get("$" + symbols.get(i));
            String reduction = String.valueOf(((Map<String, Object>) expressions.get(i)).get("reduction"));
            out.add(symbols.indexOf(symbols.get(i)) == i && values instanceof List
                    ? reduce((List<Object>) values, reduction, apogee)
                    : null);
        }
        return out;
    }

    /** One reduction over a series' finite values; the apogee's over the point `apogee` (-1 for none). */
    private static Object reduce(List<Object> values, String reduction, int apogee) {
        if ("apogee".equals(reduction)) return apogee >= 0 && apogee < values.size() ? finite(values.get(apogee)) : null;
        double figure = Double.NaN;
        for (Object o : values) {
            if (!(o instanceof Double) || !Double.isFinite((Double) o)) continue;
            double v = (Double) o;
            if ("final".equals(reduction) || Double.isNaN(figure) || ("max".equals(reduction) && v > figure)
                    || ("min".equals(reduction) && v < figure)) {
                figure = v;
            }
        }
        return Double.isNaN(figure) ? null : figure;
    }

    /** The most rows of each series a golden keeps. */
    private static final int SERIES_ROWS = 64;

    /** JsonLite's parser without its input limit: a full flight's series can run past it. */
    private static Object parseLarge(String json) {
        try {
            java.lang.reflect.Constructor<JsonLite> k = JsonLite.class.getDeclaredConstructor(String.class);
            k.setAccessible(true);
            JsonLite p = k.newInstance(json);
            java.lang.reflect.Method ws = JsonLite.class.getDeclaredMethod("ws");
            java.lang.reflect.Method value = JsonLite.class.getDeclaredMethod("value");
            ws.setAccessible(true);
            value.setAccessible(true);
            ws.invoke(p);
            return value.invoke(p);
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * A flight's answer with each series thinned: every column keeps the rows a stride apart from the first, and the
     * last, the stride the smallest that keeps at most SERIES_ROWS. `{"length", "stride", "columns"}` stands in for the
     * series, so the full count of rows is still held to.
     */
    @SuppressWarnings("unchecked")
    private static Map<String, Object> thinned(Map<String, Object> answer) {
        if (!(answer.get("ok") instanceof Map)) return answer;
        Map<String, Object> result = (Map<String, Object>) answer.get("ok");
        if (result.get("series") instanceof Map) result.put("series", thinSeries((Map<String, Object>) result.get("series")));
        if (result.get("branches") instanceof List) {
            for (Object b : (List<Object>) result.get("branches")) {
                Map<String, Object> branch = (Map<String, Object>) b;
                if (branch.get("series") instanceof Map) branch.put("series", thinSeries((Map<String, Object>) branch.get("series")));
            }
        }
        return answer;
    }

    @SuppressWarnings("unchecked")
    private static Map<String, Object> thinSeries(Map<String, Object> series) {
        int length = 0;
        for (Object v : series.values()) if (v instanceof List) length = Math.max(length, ((List<Object>) v).size());
        int stride = Math.max(1, (length + SERIES_ROWS - 2) / (SERIES_ROWS - 1));
        Map<String, Object> columns = new LinkedHashMap<>();
        for (Map.Entry<String, Object> e : series.entrySet()) {
            if (!(e.getValue() instanceof List)) {
                columns.put(e.getKey(), e.getValue());
                continue;
            }
            List<Object> all = (List<Object>) e.getValue();
            List<Object> kept = new ArrayList<>();
            for (int i = 0; i < all.size(); i += stride) kept.add(all.get(i));
            if (!all.isEmpty() && (all.size() - 1) % stride != 0) kept.add(all.get(all.size() - 1));
            Map<String, Object> column = new LinkedHashMap<>();
            column.put("length", (double) all.size());
            column.put("rows", kept);
            columns.put(e.getKey(), column);
        }
        Map<String, Object> out = new LinkedHashMap<>();
        out.put("stride", (double) stride);
        out.put("columns", columns);
        return out;
    }

    /** The contract's SimulationOptions as the host's OpenRocket backend hands them to simulateJson, defaults included. */
    @SuppressWarnings("unchecked")
    private static Map<String, Object> simulateOptions(Map<String, Object> o) {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("rodLength", o.getOrDefault("launchRodLength", 1.0));
        m.put("rodAngle", o.getOrDefault("launchRodAngle", 0.0));
        m.put("rodDirection", o.get("launchRodDirection"));
        m.put("windAverage", o.getOrDefault("windAverage", 0.0));
        m.put("windStdDeviation", o.getOrDefault("windStdDeviation", 0.0));
        for (String k : new String[] {"windDirection", "windLevels", "windAltitudeReference", "geodetic", "gravityModel",
                "constantGravity", "maxAngleStep", "stepper"}) {
            m.put(k, o.get(k));
        }
        m.put("launchAltitude", o.getOrDefault("launchAltitude", 0.0));
        for (String k : new String[] {"temperature", "pressure", "relativeHumidity", "atmosphereLevels", "launchLatitude",
                "launchLongitude"}) {
            m.put(k, o.get(k));
        }
        m.put("timeStep", o.getOrDefault("timeStep", 0.05));
        for (String k : new String[] {"maxTime", "randomSeed", "recoverySpeedWarn", "mainHighSpeedWarn", "mainLowSpeedWarn",
                "guideAwareRodClearance", "railExitMinSpeed", "dragLookup", "stabilityLookup", "series"}) {
            m.put(k, o.get(k));
        }
        if (o.get("expressions") instanceof List) {
            List<Object> list = new ArrayList<>();
            for (Object e : (List<Object>) o.get("expressions")) {
                Map<String, Object> spec = new LinkedHashMap<>();
                spec.put("symbol", ((Map<String, Object>) e).get("symbol"));
                spec.put("expression", ((Map<String, Object>) e).get("expression"));
                list.add(spec);
            }
            m.put("expressions", list);
        }
        // JSON.stringify drops what is undefined.
        m.values().removeIf(v -> v == null);
        return m;
    }

    /** One contract setter, as the host's OpenRocket backend calls the facade for it. */
    @SuppressWarnings("unchecked")
    private static void apply(int h, List<Object> call) {
        String name = (String) call.get(0);
        switch (name) {
            case "setAeroModel": {
                if (!"openrocket".equals(call.get(1))) {
                    throw new IllegalArgumentException("astra only: aeroModel " + call.get(1));
                }
                OpenRocketEngine.setRogersModifiedBarrowman(h, false);
                OpenRocketEngine.setSupersonicAero(h, false);
                OpenRocketEngine.setStubbyNoseDrag(h, false);
                rogersKbf = supersonicAero = stubbyNoseFloor = false;
                return;
            }
            case "setRogersKbf":
                OpenRocketEngine.setRogersModifiedBarrowman(h, (Boolean) call.get(1));
                rogersKbf = (Boolean) call.get(1);
                return;
            case "setSupersonicAero":
                OpenRocketEngine.setSupersonicAero(h, (Boolean) call.get(1));
                supersonicAero = (Boolean) call.get(1);
                return;
            case "setStubbyNoseFloor":
                OpenRocketEngine.setStubbyNoseDrag(h, (Boolean) call.get(1));
                stubbyNoseFloor = (Boolean) call.get(1);
                return;
            case "setMotorById": {
                Map<String, Object> m = (Map<String, Object>) call.get(2);
                double delay = number(m.get("ejectionDelay"));
                OpenRocketEngine.setMotorById(h, (String) call.get(1), (String) m.get("designation"),
                        number(m.get("diameter")), number(m.get("length")), numbers(m.get("times")),
                        numbers(m.get("thrusts")), numbers(m.get("masses")), number(m.get("cgX")),
                        delay >= PLUGGED_DELAY ? Double.POSITIVE_INFINITY : delay);
                // The host's OpenRocket backend sends a motor's own exit this way; astra reads it off the motor.
                Object own = m.get("nozzleExitDiameter");
                if (own != null && Double.isFinite(number(own)) && number(own) > 0) {
                    OpenRocketEngine.setMotorNozzleById(h, (String) call.get(1), number(own));
                }
                // And its published throat, which only the MMRocket model's tail-off reads.
                Object throat = m.get("publishedNozzleThroat");
                if (throat != null && Double.isFinite(number(throat)) && number(throat) > 0) {
                    OpenRocketEngine.setMotorThroatById(h, (String) call.get(1), number(throat));
                }
                return;
            }
            case "setMotorIgnitionById": {
                double delay = call.size() > 3 && call.get(3) != null ? number(call.get(3)) : 0.0;
                OpenRocketEngine.setMotorIgnitionById(h, (String) call.get(1), (String) call.get(2), delay);
                return;
            }
            case "setStageActiveById":
                OpenRocketEngine.setStageActiveById(h, (String) call.get(1), (Boolean) call.get(2));
                return;
            default:
                throw new IllegalArgumentException("unknown call " + name);
        }
    }

    /** The facade's rasAeroCalculator over the flags the replayed setters left. */
    private static BarrowmanCalculator calculator() {
        RASAeroStabilityCalculator stab = new RASAeroStabilityCalculator();
        stab.setSupersonicAero(supersonicAero);
        stab.setRogersKbf(rogersKbf);
        RASAeroDragCalculator drag = new RASAeroDragCalculator();
        drag.setSupersonicAero(supersonicAero);
        drag.setRogersKbf(rogersKbf);
        drag.setStubbyNoseFloor(stubbyNoseFloor);
        return new BarrowmanCalculator(stab, drag);
    }

    /** A fresh FlightConditions of the selected configuration, moved by its setters. */
    private static FlightConditions conditions(FlightConfiguration config, double mach, double aoa, double theta) {
        FlightConditions c = new FlightConditions(config);
        c.setMach(mach);
        c.setAOA(aoa);
        c.setTheta(theta);
        return c;
    }

    /** The whole rocket's CP (m), CNa and CN at a point, as the facade's calculator gives them. */
    private static Map<String, Object> forcesAt(Rocket rocket, double mach, double aoa, double theta) {
        FlightConfiguration config = rocket.getSelectedConfiguration();
        AerodynamicForces f = calculator().getAerodynamicForces(config, conditions(config, mach, aoa, theta),
                new WarningSet());
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("cp", f.getCP().getX());
        m.put("cna", f.getCP().getWeight());
        m.put("cn", f.getCN());
        return m;
    }

    /** What an aero table node holds: CP, CNa, CN and the drag power off and on (the sweep's nozzle areas). */
    private static Map<String, Object> pointAt(Rocket rocket, double mach, double aoa) {
        FlightConfiguration config = rocket.getSelectedConfiguration();
        BarrowmanCalculator calc = calculator();
        AerodynamicForces off = calc.getAerodynamicForces(config, conditions(config, mach, aoa, 0), new WarningSet());
        FlightConditions on = conditions(config, mach, aoa, 0);
        Map<ComponentAssembly, Double> nozzles = new HashMap<>();
        for (RocketComponent c : rocket) {
            if (!(c instanceof MotorMount) || !((MotorMount) c).isMotorMount()) continue;
            MotorConfiguration mc = ((MotorMount) c).getMotorConfig(config.getFlightConfigurationID());
            if (mc == null) continue;
            double d = mc.getNozzleExitDiameter();
            if (d <= 0) continue;
            double area = mc.getMotorCount() * Math.PI * (d / 2) * (d / 2);
            nozzles.merge(((MotorMount) c).getAssembly(), area, Double::sum);
        }
        on.setThrustingNozzleExitAreas(nozzles);
        AerodynamicForces fOn = calc.getAerodynamicForces(config, on, new WarningSet());
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("cp", off.getCP().getX());
        m.put("cna", off.getCP().getWeight());
        m.put("cn", off.getCN());
        m.put("cdOff", off.getCD());
        m.put("cdOn", fOn.getCD());
        return m;
    }

    /** {"ok": value} or the facade's error text. */
    private static Map<String, Object> guarded(java.util.function.Supplier<Object> read) {
        Map<String, Object> m = new LinkedHashMap<>();
        try {
            m.put("ok", read.get());
        } catch (Throwable e) {
            return error(e);
        }
        return m;
    }

    /** Every part with an id, in tree order, stages included. */
    @SuppressWarnings("unchecked")
    private static List<String> partIds(Object tree) {
        List<String> ids = new ArrayList<>();
        if (tree instanceof Map && ((Map<String, Object>) tree).get("components") instanceof List) {
            for (Object n : (List<Object>) ((Map<String, Object>) tree).get("components")) walk(n, ids);
        }
        return ids;
    }

    @SuppressWarnings("unchecked")
    private static void walk(Object n, List<String> ids) {
        if (!(n instanceof Map)) return;
        Map<String, Object> node = (Map<String, Object>) n;
        if (node.get("id") instanceof String) ids.add((String) node.get("id"));
        if (node.get("children") instanceof List) {
            for (Object c : (List<Object>) node.get("children")) walk(c, ids);
        }
    }

    private static Map<String, Object> ok() {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("ok", null);
        return m;
    }

    /** The facade's own error text (errorJson): the message, or the class when there is none. */
    private static Map<String, Object> error(Throwable e) {
        String msg = e.getMessage();
        if (msg == null || msg.isEmpty()) msg = e.getClass().getSimpleName();
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("error", msg);
        return m;
    }

    /** A read's string as {"ok": value} or {"error": message}. */
    @SuppressWarnings("unchecked")
    private static Map<String, Object> envelope(String raw) {
        return envelope(raw, JsonLite.parse(raw));
    }

    @SuppressWarnings("unchecked")
    private static Map<String, Object> envelope(String raw, Object v) {
        Map<String, Object> m = new LinkedHashMap<>();
        if (v instanceof Map && ((Map<String, Object>) v).size() == 1 && ((Map<String, Object>) v).get("error") instanceof String) {
            m.put("error", ((Map<String, Object>) v).get("error"));
        } else {
            m.put("ok", v);
        }
        return m;
    }

    // ---- the capture's number forms ----

    @SuppressWarnings("unchecked")
    private static Object decode(Object v) {
        if (v instanceof Map) {
            Map<String, Object> m = (Map<String, Object>) v;
            if (m.size() == 1 && m.get("$num") instanceof String) {
                switch ((String) m.get("$num")) {
                    case "-0": return -0.0;
                    case "NaN": return Double.NaN;
                    case "Infinity": return Double.POSITIVE_INFINITY;
                    case "-Infinity": return Double.NEGATIVE_INFINITY;
                    default: throw new IllegalArgumentException("bad $num " + m.get("$num"));
                }
            }
            Map<String, Object> out = new LinkedHashMap<>();
            for (Map.Entry<String, Object> e : m.entrySet()) out.put(e.getKey(), decode(e.getValue()));
            return out;
        }
        if (v instanceof List) {
            List<Object> out = new ArrayList<>();
            for (Object o : (List<Object>) v) out.add(decode(o));
            return out;
        }
        return v;
    }

    @SuppressWarnings("unchecked")
    private static Object asStringified(Object v) {
        if (v instanceof Double) {
            double d = (Double) v;
            if (Double.isNaN(d) || Double.isInfinite(d)) return null;
            return d == 0.0 ? 0.0 : d;
        }
        if (v instanceof Map) {
            Map<String, Object> out = new LinkedHashMap<>();
            for (Map.Entry<String, Object> e : ((Map<String, Object>) v).entrySet()) {
                out.put(e.getKey(), asStringified(e.getValue()));
            }
            return out;
        }
        if (v instanceof List) {
            List<Object> out = new ArrayList<>();
            for (Object o : (List<Object>) v) out.add(asStringified(o));
            return out;
        }
        return v;
    }

    /** A JavaScript number as TeaVM hands it over: undefined and null are NaN. */
    private static double number(Object v) {
        return v instanceof Double ? (Double) v : Double.NaN;
    }

    @SuppressWarnings("unchecked")
    private static double[] numbers(Object v) {
        if (!(v instanceof List)) return null;
        List<Object> l = (List<Object>) v;
        double[] out = new double[l.size()];
        for (int i = 0; i < out.length; i++) out[i] = number(l.get(i));
        return out;
    }

    // ---- JSON out ----

    private static String write(Object v) {
        StringBuilder sb = new StringBuilder();
        write(sb, v);
        return sb.toString();
    }

    @SuppressWarnings("unchecked")
    private static void write(StringBuilder sb, Object v) {
        if (v == null) {
            sb.append("null");
        } else if (v instanceof Double) {
            double d = (Double) v;
            if (Double.isNaN(d)) sb.append("{\"$num\":\"NaN\"}");
            else if (d == Double.POSITIVE_INFINITY) sb.append("{\"$num\":\"Infinity\"}");
            else if (d == Double.NEGATIVE_INFINITY) sb.append("{\"$num\":\"-Infinity\"}");
            else if (d == 0.0 && Double.doubleToRawLongBits(d) != 0L) sb.append("{\"$num\":\"-0\"}");
            else sb.append(Double.toString(d));
        } else if (v instanceof Number) {
            sb.append(v.toString());
        } else if (v instanceof Boolean) {
            sb.append(v.toString());
        } else if (v instanceof String) {
            string(sb, (String) v);
        } else if (v instanceof Map) {
            sb.append('{');
            boolean first = true;
            for (Map.Entry<String, Object> e : ((Map<String, Object>) v).entrySet()) {
                if (!first) sb.append(',');
                first = false;
                string(sb, e.getKey());
                sb.append(':');
                write(sb, e.getValue());
            }
            sb.append('}');
        } else if (v instanceof List) {
            sb.append('[');
            boolean first = true;
            for (Object o : (List<Object>) v) {
                if (!first) sb.append(',');
                first = false;
                write(sb, o);
            }
            sb.append(']');
        } else {
            throw new IllegalArgumentException("cannot write " + v.getClass());
        }
    }

    private static void string(StringBuilder sb, String s) {
        sb.append('"');
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            switch (c) {
                case '"': sb.append("\\\""); break;
                case '\\': sb.append("\\\\"); break;
                case '\n': sb.append("\\n"); break;
                case '\r': sb.append("\\r"); break;
                case '\t': sb.append("\\t"); break;
                default:
                    if (c < 0x20) sb.append(String.format("\\u%04x", (int) c));
                    else sb.append(c);
            }
        }
        sb.append('"');
    }
}
