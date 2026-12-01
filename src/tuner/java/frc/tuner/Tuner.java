package frc.tuner;

import java.awt.BorderLayout;
import java.awt.Color;
import java.awt.Component;
import java.awt.FlowLayout;
import java.awt.Font;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import javax.swing.BorderFactory;
import javax.swing.JButton;
import javax.swing.JCheckBox;
import javax.swing.JFrame;
import javax.swing.JLabel;
import javax.swing.JOptionPane;
import javax.swing.JPanel;
import javax.swing.JScrollPane;
import javax.swing.JTable;
import javax.swing.JTextArea;
import javax.swing.JTextField;
import javax.swing.SwingUtilities;
import javax.swing.WindowConstants;
import javax.swing.table.DefaultTableCellRenderer;
import javax.swing.table.TableCellEditor;
import javax.swing.table.TableCellRenderer;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.tuner.TunerTableModel.Row;
import frc.tuner.source.SourceEditor;
import frc.tuner.source.SourceIndex;
import frc.tuner.source.Value;

/**
 * Desktop tool for live-tuning {@code TunableConstants} and saving the results back into source.
 * Run with {@code ./gradlew tune}.
 *
 * <p>
 * Values come from the robot's {@code /Tunables/} NetworkTables topics. Each group is matched to
 * the builder chain in source whose first argument is the same name, e.g.
 * {@code new PIDConstantsBuilder("Swerve/DrivePID")}, and each key to the call of the same name.
 */
public final class Tuner {

    private static final Path SOURCE_ROOT = Path.of("src/main/java");
    private static final Color DIFFERS = new Color(255, 236, 179);

    private final JFrame frame = new JFrame("Tuner");
    private final JLabel status = new JLabel("Disconnected");
    private final JLabel sourceStatus = new JLabel();
    private final RobotConnection robot;
    private final TunerTableModel model;
    private final JTable table;
    private SourceIndex index;

    private Tuner(String initialTarget) throws IOException {
        index = SourceIndex.load(SOURCE_ROOT);
        robot = new RobotConnection(u -> SwingUtilities.invokeLater(() -> onUpdate(u)),
            connected -> SwingUtilities.invokeLater(() -> status.setText(
                connected ? "Connected" : "Disconnected")));
        model = new TunerTableModel(robot, index);
        table = createTable();
        updateSourceStatus();

        JTextField target = new JTextField(initialTarget != null ? initialTarget : defaultTarget(), 12);
        JButton connect = new JButton("Connect");
        connect.addActionListener(e -> robot.connect(target.getText()));
        target.addActionListener(e -> robot.connect(target.getText()));
        JPanel top = new JPanel(new FlowLayout(FlowLayout.LEFT));
        top.add(new JLabel("Team or host:"));
        top.add(target);
        top.add(connect);
        top.add(status);

        JButton save = new JButton("Save to source...");
        save.addActionListener(e -> save());
        JButton reload = new JButton("Reload source");
        reload.addActionListener(e -> reload());
        JButton revert = new JButton("Revert selected");
        revert.setToolTipText("Send the source value of each selected row to the robot");
        revert.addActionListener(e -> revertSelected());
        JButton zero = new JButton("Zero swerve offsets...");
        zero.addActionListener(e -> zeroSwerveOffsets());
        JPanel bottom = new JPanel(new FlowLayout(FlowLayout.LEFT));
        bottom.add(save);
        bottom.add(reload);
        bottom.add(revert);
        bottom.add(zero);
        bottom.add(sourceStatus);

        frame.setLayout(new BorderLayout());
        frame.add(top, BorderLayout.NORTH);
        frame.add(new JScrollPane(table), BorderLayout.CENTER);
        frame.add(bottom, BorderLayout.SOUTH);
        frame.setDefaultCloseOperation(WindowConstants.DISPOSE_ON_CLOSE);
        frame.addWindowListener(new java.awt.event.WindowAdapter() {
            @Override
            public void windowClosed(java.awt.event.WindowEvent e) {
                robot.close();
                System.exit(0);
            }
        });
        frame.setSize(900, 600);
        frame.setLocationRelativeTo(null);
        frame.setVisible(true);
        robot.connect(target.getText());
    }

    private JTable createTable() {
        DefaultTableCellRenderer text = new DefaultTableCellRenderer();
        JTable t = new JTable(model) {
            @Override
            public TableCellRenderer getCellRenderer(int row, int column) {
                if (column == TunerTableModel.ROBOT
                    && modelRow(row).robot instanceof Value.BooleanValue) {
                    return getDefaultRenderer(Boolean.class);
                }
                return text;
            }

            @Override
            public TableCellEditor getCellEditor(int row, int column) {
                if (column == TunerTableModel.ROBOT
                    && modelRow(row).robot instanceof Value.BooleanValue) {
                    return getDefaultEditor(Boolean.class);
                }
                return super.getCellEditor(row, column);
            }

            private Row modelRow(int viewRow) {
                return model.row(convertRowIndexToModel(viewRow));
            }

            @Override
            public Object getValueAt(int row, int column) {
                Object v = super.getValueAt(row, column);
                if (column == TunerTableModel.ROBOT) {
                    if (v instanceof Value.BooleanValue b) {
                        return b.value();
                    }
                    return v == null ? "" : v.toString();
                }
                return v;
            }

            @Override
            public Component prepareRenderer(TableCellRenderer renderer, int row, int column) {
                Component c = super.prepareRenderer(renderer, row, column);
                Row r = modelRow(row);
                if (!isRowSelected(row)) {
                    c.setBackground(r.differs() ? DIFFERS : getBackground());
                }
                if (c instanceof JCheckBox box) {
                    box.setOpaque(true);
                }
                c.setFont(getFont().deriveFont(r.differs() ? Font.BOLD : Font.PLAIN));
                return c;
            }
        };
        t.setAutoCreateRowSorter(true);
        t.setRowHeight(22);
        t.putClientProperty("terminateEditOnFocusLost", true);
        return t;
    }

    private void onUpdate(RobotConnection.Update u) {
        model.update(u);
    }

    /** Team number from {@code .wpilib/wpilib_preferences.json}, or {@code localhost}. */
    private static String defaultTarget() {
        try {
            String prefs = Files.readString(Path.of(".wpilib/wpilib_preferences.json"));
            Matcher m = Pattern.compile("\"teamNumber\"\\s*:\\s*(\\d+)").matcher(prefs);
            if (m.find()) {
                return m.group(1);
            }
        } catch (IOException e) {
            // Fall through
        }
        return "localhost";
    }

    private void updateSourceStatus() {
        if (index.problems.isEmpty()) {
            sourceStatus.setText("");
            sourceStatus.setToolTipText(null);
        } else {
            sourceStatus.setText(index.problems.size() + " source problem(s)");
            sourceStatus.setForeground(Color.RED.darker());
            sourceStatus.setToolTipText(
                "<html>" + String.join("<br>", index.problems) + "</html>");
        }
    }

    private void reload() {
        try {
            index = SourceIndex.load(SOURCE_ROOT);
            model.setIndex(index);
            updateSourceStatus();
        } catch (IOException e) {
            error("Couldn't load source", e);
        }
    }

    private void save() {
        if (table.isEditing()) {
            table.getCellEditor().stopCellEditing();
        }
        reload();
        SourceEditor.Plan plan;
        try {
            plan = SourceEditor.plan(index, model.robotValues());
        } catch (RuntimeException e) {
            error("Couldn't plan the edit; nothing was written", e);
            return;
        }
        StringBuilder msg = new StringBuilder();
        if (plan.isEmpty()) {
            msg.append("Source already matches the robot.\n");
        } else {
            msg.append("These changes will be written:\n\n");
            for (SourceEditor.Change c : plan.changes()) {
                msg.append("  ").append(c).append('\n');
            }
            msg.append("\nFiles: ");
            plan.newText().keySet().forEach(p -> msg.append('\n').append("  ").append(p));
            msg.append('\n');
        }
        if (!plan.skipped().isEmpty()) {
            msg.append("\nNot saved:\n\n");
            plan.skipped().forEach(s -> msg.append("  ").append(s).append('\n'));
        }
        if (plan.isEmpty()) {
            JOptionPane.showMessageDialog(frame, scroll(msg), "Save",
                JOptionPane.INFORMATION_MESSAGE);
            return;
        }
        int choice = JOptionPane.showConfirmDialog(frame, scroll(msg), "Save to source",
            JOptionPane.OK_CANCEL_OPTION, JOptionPane.PLAIN_MESSAGE);
        if (choice != JOptionPane.OK_OPTION) {
            return;
        }
        try {
            SourceEditor.write(index, plan);
        } catch (IOException e) {
            error("Couldn't write source", e);
        }
        reload();
    }

    private void revertSelected() {
        for (int viewRow : table.getSelectedRows()) {
            Row r = model.row(table.convertRowIndexToModel(viewRow));
            Value saved = r.saved.value();
            if (saved != null && r.robot != null && saved.getClass() == r.robot.getClass()) {
                model.send(r, saved);
            }
        }
    }

    private void zeroSwerveOffsets() {
        List<String> encoders = new ArrayList<>();
        Map<String, Double> offsets = new HashMap<>();
        for (Row r : model.rows()) {
            if (SwerveOffsets.isModuleEncoder(r.name)
                && r.key.equals(SwerveOffsets.MAGNET_OFFSET)) {
                encoders.add(r.name);
                if (r.robot instanceof Value.DoubleValue d) {
                    offsets.put(r.name, d.value());
                }
            }
        }
        if (encoders.isEmpty()) {
            JOptionPane.showMessageDialog(frame, "No swerve module encoders found on the robot.");
            return;
        }
        Map<String, Rotation2d> readings = new HashMap<>();
        for (String name : encoders) {
            readings.put(name, awaitRotation(SwerveOffsets.absoluteAngleKey(name)));
        }
        List<String> problems = new ArrayList<>();
        List<SwerveOffsets.Proposal> proposals =
            SwerveOffsets.propose(encoders, offsets::get, readings::get, problems);

        StringBuilder msg = new StringBuilder(
            "Point every wheel straight forward (bevel gears facing the same way) with the robot"
                + " disabled.\nThe new offsets are sent to the robot right away; use Save to"
                + " keep them.\n\n");
        for (SwerveOffsets.Proposal p : proposals) {
            msg.append(String.format("  %s: reads %.4f rot, offset %.6f -> %.6f%n", p.name(),
                p.reading(), p.oldOffset(), p.newOffset()));
        }
        if (!problems.isEmpty()) {
            msg.append("\nSkipped:\n");
            problems.forEach(s -> msg.append("  ").append(s).append('\n'));
        }
        if (proposals.isEmpty()) {
            JOptionPane.showMessageDialog(frame, scroll(msg), "Zero swerve offsets",
                JOptionPane.WARNING_MESSAGE);
            return;
        }
        int choice = JOptionPane.showConfirmDialog(frame, scroll(msg), "Zero swerve offsets",
            JOptionPane.OK_CANCEL_OPTION, JOptionPane.WARNING_MESSAGE);
        if (choice != JOptionPane.OK_OPTION) {
            return;
        }
        for (SwerveOffsets.Proposal p : proposals) {
            Row r = model.find(p.name(), SwerveOffsets.MAGNET_OFFSET);
            model.send(r, new Value.DoubleValue(roundTo(p.newOffset(), 6)));
        }
    }

    /** Wait briefly for a first value: a new subscription has nothing until the server sends. */
    private Rotation2d awaitRotation(String key) {
        for (int i = 0; i < 20; i++) {
            Rotation2d r = robot.loggedRotation(key);
            if (r != null) {
                return r;
            }
            try {
                Thread.sleep(50);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                return null;
            }
        }
        return null;
    }

    private static double roundTo(double v, int places) {
        double scale = Math.pow(10, places);
        return Math.round(v * scale) / scale;
    }

    private static JScrollPane scroll(CharSequence text) {
        JTextArea area = new JTextArea(text.toString());
        area.setEditable(false);
        area.setFont(new Font(Font.MONOSPACED, Font.PLAIN, 12));
        area.setBorder(BorderFactory.createEmptyBorder(4, 4, 4, 4));
        JScrollPane pane = new JScrollPane(area);
        pane.setPreferredSize(new java.awt.Dimension(700,
            Math.min(400, 40 + 16 * text.toString().split("\n").length)));
        return pane;
    }

    private void error(String what, Exception e) {
        JOptionPane.showMessageDialog(frame, what + ":\n" + e.getMessage(), "Tuner",
            JOptionPane.ERROR_MESSAGE);
    }

    /**
     * Entry point. An optional argument sets the team number or host to connect to, e.g.
     * {@code ./gradlew tune --args=localhost} for simulation.
     */
    public static void main(String[] args) {
        String target = args.length > 0 ? args[0] : null;
        SwingUtilities.invokeLater(() -> {
            try {
                new Tuner(target);
            } catch (IOException e) {
                JOptionPane.showMessageDialog(null, "Couldn't load source: " + e.getMessage());
                System.exit(1);
            }
        });
    }

}
