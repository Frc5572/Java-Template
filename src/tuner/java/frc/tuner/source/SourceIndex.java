package frc.tuner.source;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.stream.Stream;
import frc.tuner.source.SourceFile.BuilderInfo;
import frc.tuner.source.SourceFile.Call;
import frc.tuner.source.SourceFile.Chain;

/**
 * All builder chains and {@code @TypeStateBuilder} defaults in a set of source files, keyed by
 * tunable name.
 */
public final class SourceIndex {

    /** What the source says about one tunable key. */
    public sealed interface Saved {
        /** Written in the chain as a literal. */
        record Literal(Value value) implements Saved {
        }

        /** Not in the chain; the builder's default applies. */
        record Default(Value value) implements Saved {
        }

        /** In the chain, but not as a literal (an expression or another constant). */
        record NotLiteral(String source) implements Saved {
        }

        /** Not in the chain, and the default couldn't be found. */
        record Unknown() implements Saved {
        }

        /** No usable builder chain with this name. */
        record NoChain() implements Saved {
        }

        /** The value source gives, or null if it can't be known here. */
        default Value value() {
            if (this instanceof Literal l) {
                return l.value();
            }
            if (this instanceof Default d) {
                return d.value();
            }
            return null;
        }
    }

    public final List<SourceFile> files;
    /** Problems found while indexing, e.g. files that don't parse or duplicate names. */
    public final List<String> problems = new ArrayList<>();
    private final Map<String, Chain> chains = new LinkedHashMap<>();
    private final Map<String, BuilderInfo> builders = new HashMap<>();

    /** Index already-parsed files. */
    public SourceIndex(List<SourceFile> files) {
        this.files = List.copyOf(files);
        Map<String, Integer> counts = new HashMap<>();
        for (SourceFile f : files) {
            for (BuilderInfo b : f.builders) {
                builders.put(b.builderType(), b);
            }
            for (Chain c : f.chains) {
                counts.merge(c.name(), 1, Integer::sum);
                chains.putIfAbsent(c.name(), c);
            }
        }
        counts.forEach((name, count) -> {
            if (count > 1) {
                problems.add("\"" + name + "\" is built " + count
                    + " times in source, so it can't be saved until the name is unique.");
                chains.remove(name);
            }
        });
    }

    /** Parse and index every {@code .java} file under {@code root}. */
    public static SourceIndex load(Path root) throws IOException {
        List<SourceFile> files = new ArrayList<>();
        List<String> problems = new ArrayList<>();
        List<Path> paths;
        try (Stream<Path> walk = Files.walk(root)) {
            paths = walk.filter(p -> p.toString().endsWith(".java")).sorted().toList();
        }
        for (Path p : paths) {
            try {
                files.add(new SourceFile(p, Files.readString(p, StandardCharsets.UTF_8)));
            } catch (SourceFile.ParseException e) {
                problems.add("Couldn't parse " + e.getMessage());
            }
        }
        SourceIndex index = new SourceIndex(files);
        index.problems.addAll(0, problems);
        return index;
    }

    /** The chain building {@code name}, or null. */
    public Chain chain(String name) {
        return chains.get(name);
    }

    /** Default for {@code key} on the builder used by {@code chain}, or null if unknown. */
    public Value defaultFor(Chain chain, String key) {
        BuilderInfo info = builders.get(chain.builderType());
        return info == null ? null : info.optionalDefaults().get(key);
    }

    /** What the source currently says about {@code name}/{@code key}. */
    public Saved saved(String name, String key) {
        Chain chain = chains.get(name);
        if (chain == null) {
            return new Saved.NoChain();
        }
        Call call = chain.call(key);
        if (call != null) {
            return call.literal() != null ? new Saved.Literal(call.literal())
                : new Saved.NotLiteral(call.argText());
        }
        Value def = defaultFor(chain, key);
        return def != null ? new Saved.Default(def) : new Saved.Unknown();
    }

}
