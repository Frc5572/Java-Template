package frc.tuner;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import frc.tuner.TunerTableModel.Folder;
import frc.tuner.TunerTableModel.Node;
import frc.tuner.source.SourceIndex;
import frc.tuner.source.Value;

class TunerTableModelTest {

    private static TunerTableModel model() {
        TunerTableModel m = new TunerTableModel(null, new SourceIndex(List.of()));
        for (String[] k : new String[][] {{"Swerve/Module1/Drive", "kP"},
            {"Swerve/Module0/Drive", "kP"}, {"Swerve/Module0/Drive", "kD"}, {"Swerve", "maxSpeed"},
            {"Arm", "kP"}}) {
            m.update(new RobotConnection.Update(k[0], k[1], "double", new Value.DoubleValue(1)));
        }
        return m;
    }

    private static List<String> shown(TunerTableModel m) {
        List<String> out = new ArrayList<>();
        for (int i = 0; i < m.getRowCount(); i++) {
            Node n = m.node(i);
            out.add("  ".repeat(n.depth()) + n.label() + (n instanceof Folder ? "/" : ""));
        }
        return out;
    }

    @Test
    void splitsNamesIntoFolders() {
        assertEquals(List.of("Arm/", "  kP", "Swerve/", "  Module0/", "    Drive/", "      kD",
            "      kP", "  Module1/", "    Drive/", "      kP", "  maxSpeed"), shown(model()));
    }

    @Test
    void collapsingHidesDescendants() {
        TunerTableModel m = model();
        Folder swerve = assertInstanceOf(Folder.class, m.node(2));
        m.setExpanded(swerve, false);
        assertEquals(List.of("Arm/", "  kP", "Swerve/"), shown(m));
        assertEquals(4, swerve.allKeys().size());
        m.setExpanded(swerve, true);
        assertEquals(11, m.getRowCount());

        m.setAllExpanded(false);
        assertEquals(List.of("Arm/", "Swerve/"), shown(m));
        // Expanding one level keeps the nested folders collapsed
        m.setExpanded(assertInstanceOf(Folder.class, m.node(1)), true);
        assertEquals(List.of("Arm/", "Swerve/", "  Module0/", "  Module1/", "  maxSpeed"),
            shown(m));
    }

}
