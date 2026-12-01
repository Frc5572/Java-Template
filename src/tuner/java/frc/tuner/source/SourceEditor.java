package frc.tuner.source;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import frc.tuner.source.SourceFile.Call;
import frc.tuner.source.SourceFile.Chain;

/**
 * Writes tuned values back into builder chains by splicing text at ranges JavaParser found. Only
 * the argument of a changed call is replaced, and a missing optional call is inserted on its own
 * line before {@code .finish()} using that line's indentation. Nothing else in the file changes.
 */
public final class SourceEditor {

    private SourceEditor() {
    }

    /** One value to be written. {@code inserted} is true if the call is added to the chain. */
    public record Change(Path file, String name, String key, String before, Value after,
        boolean inserted) {
        @Override
        public String toString() {
            return name + " " + key + ": " + before + " -> " + after.toJava()
                + (inserted ? " (added)" : "");
        }
    }

    /** Planned edits: the changes, per-file new text, and anything that couldn't be written. */
    public record Plan(List<Change> changes, Map<Path, String> newText, List<String> skipped) {
        /** True if there is nothing to write. */
        public boolean isEmpty() {
            return changes.isEmpty();
        }
    }

    private record Edit(int start, int end, String text) {
    }

    /**
     * Plan writing {@code values} (name, then key, then value) into source. Values already equal to
     * what source gives are left alone. The planned text is re-parsed and checked; if it doesn't
     * read back as {@code values}, this throws rather than return a bad plan.
     */
    public static Plan plan(SourceIndex index, Map<String, Map<String, Value>> values) {
        List<Change> changes = new ArrayList<>();
        List<String> skipped = new ArrayList<>();
        Map<SourceFile, List<Edit>> edits = new LinkedHashMap<>();

        values.forEach((name, keys) -> {
            Chain chain = index.chain(name);
            if (chain == null) {
                skipped.add(name + ": no unique builder chain with this name found in source.");
                return;
            }
            StringBuilder inserts = new StringBuilder();
            keys.forEach((key, value) -> {
                Call call = chain.call(key);
                if (call != null) {
                    if (call.argStart() < 0) {
                        skipped.add(name + " " + key + ": call doesn't take a single argument.");
                    } else if (call.literal() == null) {
                        skipped.add(name + " " + key + ": source has \"" + call.argText()
                            + "\", which isn't a literal, so it was left alone.");
                    } else if (!sameType(call.literal(), value)) {
                        skipped.add(name + " " + key + ": source type doesn't match the robot's.");
                    } else if (!call.literal().equals(value)) {
                        edits.computeIfAbsent(chain.file(), f -> new ArrayList<>())
                            .add(new Edit(call.argStart(), call.argEnd(), value.toJava()));
                        changes.add(new Change(chain.file().path, name, key, call.argText(), value,
                            false));
                    }
                    return;
                }
                Value def = index.defaultFor(chain, key);
                if (Objects.equals(def, value)) {
                    return;
                }
                inserts.append('.').append(key).append('(').append(value.toJava()).append(')')
                    .append(chain.indent());
                changes.add(new Change(chain.file().path, name, key,
                    def == null ? "default" : def.toJava() + " (default)", value, true));
            });
            if (!inserts.isEmpty()) {
                edits.computeIfAbsent(chain.file(), f -> new ArrayList<>())
                    .add(new Edit(chain.finishOffset(), chain.finishOffset(), inserts.toString()));
            }
        });

        Map<Path, String> newText = new LinkedHashMap<>();
        edits.forEach((file, fileEdits) -> newText.put(file.path, apply(file.text, fileEdits)));
        Plan plan = new Plan(List.copyOf(changes), newText, List.copyOf(skipped));
        verify(plan);
        return plan;
    }

    private static boolean sameType(Value a, Value b) {
        return a.getClass().equals(b.getClass());
    }

    private static String apply(String text, List<Edit> edits) {
        List<Edit> sorted = new ArrayList<>(edits);
        sorted.sort(Comparator.comparingInt(Edit::start).reversed());
        StringBuilder sb = new StringBuilder(text);
        int limit = Integer.MAX_VALUE;
        for (Edit e : sorted) {
            if (e.end() > limit) {
                throw new IllegalStateException("Overlapping edits at offset " + e.start());
            }
            sb.replace(e.start(), e.end(), e.text());
            limit = e.start();
        }
        return sb.toString();
    }

    /** Re-parse the new text and check every change reads back as intended. */
    private static void verify(Plan plan) {
        List<SourceFile> files = new ArrayList<>();
        for (Map.Entry<Path, String> e : plan.newText().entrySet()) {
            try {
                files.add(new SourceFile(e.getKey(), e.getValue()));
            } catch (SourceFile.ParseException ex) {
                throw new IllegalStateException("Edited source doesn't parse: " + ex.getMessage());
            }
        }
        SourceIndex check = new SourceIndex(files);
        for (Change c : plan.changes()) {
            Value got = check.saved(c.name(), c.key()).value();
            if (!c.after().equals(got)) {
                throw new IllegalStateException("Edited source reads back " + c.name() + " "
                    + c.key() + " as " + got + ", expected " + c.after().toJava());
            }
        }
    }

    /**
     * Write the plan. Each file is first checked to be unchanged since it was indexed, then
     * replaced atomically.
     */
    public static void write(SourceIndex index, Plan plan) throws IOException {
        for (SourceFile f : index.files) {
            if (plan.newText().containsKey(f.path)
                && !Files.readString(f.path, StandardCharsets.UTF_8).equals(f.text)) {
                throw new IOException(f.path + " changed on disk since it was loaded. Reload and"
                    + " try again.");
            }
        }
        for (Map.Entry<Path, String> e : plan.newText().entrySet()) {
            Path target = e.getKey();
            Path tmp = target.resolveSibling(target.getFileName() + ".tuner-tmp");
            Files.writeString(tmp, e.getValue(), StandardCharsets.UTF_8);
            Files.move(tmp, target, StandardCopyOption.REPLACE_EXISTING,
                StandardCopyOption.ATOMIC_MOVE);
        }
    }

}
