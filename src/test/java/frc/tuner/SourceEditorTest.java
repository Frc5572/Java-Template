package frc.tuner;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertTrue;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;
import frc.tuner.source.SourceEditor;
import frc.tuner.source.SourceFile;
import frc.tuner.source.SourceIndex;
import frc.tuner.source.SourceIndex.Saved;
import frc.tuner.source.Value.BooleanValue;
import frc.tuner.source.Value.DoubleValue;

class SourceEditorTest {

    private static final String CONSTANTS = """
        package x;

        public class Constants {
            // A comment that must survive
            public static final PIDConstants pid = new PIDConstantsBuilder("Swerve/PID")
                .kP(0.0012) /* keep me */
                .kS(-0.251)
                .kV(150.0 / 7.0)
                .finish();

            public static final Foo[] foos = new Foo[] {
                new FooBuilder(Kind.A)
                    .encoder(new EncBuilder("Mod0/Encoder")
                        .clockwisePositive(false)
                        .magnetOffset(-0.106445)
                        .finish())
                    .finish(),
            };
        }
        """;

    private static final String PID_CLASS = """
        package x;

        public class PIDConstants {
            @TypeStateBuilder("PIDConstantsBuilder")
            public PIDConstants(@InitField String name, @RequiredField double kP,
                @OptionalField("0.0") double kI, @OptionalField("0.0") double kS,
                @OptionalField("0.0") double kV, @OptionalField(value = "false") boolean isArm) {
            }
        }
        """;

    private static SourceIndex index() throws Exception {
        return new SourceIndex(List.of(new SourceFile(Path.of("Constants.java"), CONSTANTS),
            new SourceFile(Path.of("PIDConstants.java"), PID_CLASS)));
    }

    private static Map<String, Map<String, frc.tuner.source.Value>> values(String name,
        Object... kv) {
        Map<String, frc.tuner.source.Value> keys = new LinkedHashMap<>();
        for (int i = 0; i < kv.length; i += 2) {
            keys.put((String) kv[i], kv[i + 1] instanceof Boolean b ? new BooleanValue(b)
                : new DoubleValue(((Number) kv[i + 1]).doubleValue()));
        }
        return Map.of(name, keys);
    }

    @Test
    void readsSavedValues() throws Exception {
        SourceIndex index = index();
        assertEquals(new Saved.Literal(new DoubleValue(0.0012)), index.saved("Swerve/PID", "kP"));
        assertEquals(new Saved.Literal(new DoubleValue(-0.251)), index.saved("Swerve/PID", "kS"));
        assertInstanceOf(Saved.NotLiteral.class, index.saved("Swerve/PID", "kV"));
        assertEquals(new Saved.Default(new DoubleValue(0.0)), index.saved("Swerve/PID", "kI"));
        assertEquals(new Saved.Default(new BooleanValue(false)),
            index.saved("Swerve/PID", "isArm"));
        assertEquals(new Saved.Literal(new DoubleValue(-0.106445)),
            index.saved("Mod0/Encoder", "magnetOffset"));
        assertInstanceOf(Saved.NoChain.class, index.saved("Nope", "kP"));
    }

    @Test
    void unchangedValuesProduceNoEdits() throws Exception {
        var plan = SourceEditor.plan(index(),
            values("Swerve/PID", "kP", 0.0012, "kS", -0.251, "kI", 0.0, "isArm", false));
        assertTrue(plan.isEmpty());
        assertTrue(plan.skipped().isEmpty());
    }

    @Test
    void replacesOnlyTheLiteral() throws Exception {
        var plan = SourceEditor.plan(index(), values("Swerve/PID", "kP", 0.0015, "kS", 0.3));
        String expected = CONSTANTS.replace(".kP(0.0012)", ".kP(0.0015)")
            .replace(".kS(-0.251)", ".kS(0.3)");
        assertEquals(expected, plan.newText().get(Path.of("Constants.java")));
    }

    @Test
    void insertsMissingCallsOnTheirOwnLines() throws Exception {
        var plan = SourceEditor.plan(index(), values("Swerve/PID", "kI", 0.5, "isArm", true));
        String expected = CONSTANTS.replace(
            "        .kV(150.0 / 7.0)\n        .finish();",
            "        .kV(150.0 / 7.0)\n        .kI(0.5)\n        .isArm(true)\n        .finish();");
        assertTrue(!expected.equals(CONSTANTS));
        assertEquals(expected, plan.newText().get(Path.of("Constants.java")));
    }

    @Test
    void editsNestedChains() throws Exception {
        var plan = SourceEditor.plan(index(), values("Mod0/Encoder", "magnetOffset", 0.25));
        assertEquals(CONSTANTS.replace("-0.106445", "0.25"),
            plan.newText().get(Path.of("Constants.java")));
    }

    @Test
    void skipsNonLiterals() throws Exception {
        var plan = SourceEditor.plan(index(), values("Swerve/PID", "kV", 1.0));
        assertTrue(plan.isEmpty());
        assertEquals(1, plan.skipped().size());
    }

    @Test
    void realConstantsRoundTrip() throws Exception {
        Path root = Path.of("src/main/java");
        SourceIndex index = SourceIndex.load(root);
        assertTrue(index.problems.isEmpty(), index.problems.toString());
        assertEquals(new Saved.Literal(new DoubleValue(100.0)),
            index.saved("Swerve/AnglePID", "kP"));
        // Changing and changing back gives the original file.
        var plan = SourceEditor.plan(index, values("Swerve/AnglePID", "kP", 90.0));
        Path constants = root.resolve("frc/robot/Constants.java");
        String edited = plan.newText().get(constants);
        String original = Files.readString(constants);
        assertEquals(original.replace(".kP(100.0)", ".kP(90.0)"), edited);
    }

}
