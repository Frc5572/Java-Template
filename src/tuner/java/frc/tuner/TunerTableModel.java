package frc.tuner;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import javax.swing.table.AbstractTableModel;
import frc.tuner.source.SourceIndex;
import frc.tuner.source.SourceIndex.Saved;
import frc.tuner.source.Value;

/**
 * One row per tunable key, showing the robot's live value next to what source says. Editing the
 * Robot column sends the new value to the robot. Must be used on the Swing thread.
 */
public final class TunerTableModel extends AbstractTableModel {

    public static final int NAME = 0;
    public static final int KEY = 1;
    public static final int ROBOT = 2;
    public static final int SOURCE = 3;
    private static final String[] COLUMNS = {"Name", "Key", "Robot", "Source"};

    /** A row. {@code robot} is null until the robot sends a value. */
    public static final class Row {
        public final String name;
        public final String key;
        public final String type;
        public Value robot;
        public Saved saved = new Saved.NoChain();

        Row(String name, String key, String type) {
            this.name = name;
            this.key = key;
            this.type = type;
        }

        /** True if source gives a value and it differs from the robot's. */
        public boolean differs() {
            Value s = saved.value();
            return robot != null && s != null && !s.equals(robot);
        }
    }

    private final List<Row> rows = new ArrayList<>();
    private final RobotConnection robot;
    private SourceIndex index;

    public TunerTableModel(RobotConnection robot, SourceIndex index) {
        this.robot = robot;
        this.index = index;
    }

    /** Add or update a row from the robot. */
    public void update(RobotConnection.Update u) {
        Row row = find(u.name(), u.key());
        if (row == null) {
            row = new Row(u.name(), u.key(), u.type());
            row.saved = index.saved(u.name(), u.key());
            rows.add(row);
            rows.sort(Comparator.comparing((Row r) -> r.name).thenComparing(r -> r.key));
            fireTableDataChanged();
        }
        if (u.value() != null) {
            row.robot = u.value();
            int i = rows.indexOf(row);
            fireTableRowsUpdated(i, i);
        }
    }

    /** Switch to a freshly loaded source index. */
    public void setIndex(SourceIndex index) {
        this.index = index;
        for (Row r : rows) {
            r.saved = index.saved(r.name, r.key);
        }
        fireTableDataChanged();
    }

    /** The row for {@code name}/{@code key}, or null if the robot hasn't sent it. */
    public Row find(String name, String key) {
        for (Row r : rows) {
            if (r.name.equals(name) && r.key.equals(key)) {
                return r;
            }
        }
        return null;
    }

    public Row row(int i) {
        return rows.get(i);
    }

    public List<Row> rows() {
        return List.copyOf(rows);
    }

    /** Robot values grouped by name, then key, for saving. */
    public Map<String, Map<String, Value>> robotValues() {
        Map<String, Map<String, Value>> out = new LinkedHashMap<>();
        for (Row r : rows) {
            if (r.robot != null) {
                out.computeIfAbsent(r.name, n -> new LinkedHashMap<>()).put(r.key, r.robot);
            }
        }
        return out;
    }

    /** Send {@code value} to the robot. The row updates when the robot echoes it back. */
    public void send(Row row, Value value) {
        robot.set(row.name, row.key, value);
        row.robot = value;
        int i = rows.indexOf(row);
        fireTableRowsUpdated(i, i);
    }

    @Override
    public int getRowCount() {
        return rows.size();
    }

    @Override
    public int getColumnCount() {
        return COLUMNS.length;
    }

    @Override
    public String getColumnName(int column) {
        return COLUMNS[column];
    }

    @Override
    public boolean isCellEditable(int row, int column) {
        return column == ROBOT && rows.get(row).robot != null;
    }

    @Override
    public Object getValueAt(int rowIndex, int column) {
        Row r = rows.get(rowIndex);
        return switch (column) {
            case NAME -> r.name;
            case KEY -> r.key;
            case ROBOT -> r.robot;
            default -> describe(r.saved);
        };
    }

    /** Text for the Source column. */
    static String describe(Saved saved) {
        if (saved instanceof Saved.Literal l) {
            return l.value().toJava();
        }
        if (saved instanceof Saved.Default d) {
            return d.value().toJava() + " (default)";
        }
        if (saved instanceof Saved.NotLiteral n) {
            return n.source() + " (not a literal)";
        }
        if (saved instanceof Saved.Unknown) {
            return "(default unknown)";
        }
        return "(not found in source)";
    }

    @Override
    public void setValueAt(Object aValue, int rowIndex, int column) {
        Row r = rows.get(rowIndex);
        Value v = parse(r.robot, aValue);
        if (v != null && !v.equals(r.robot)) {
            send(r, v);
        }
    }

    /** Parse an edited cell into the same type as {@code current}, or null if invalid. */
    static Value parse(Value current, Object edited) {
        if (current instanceof Value.BooleanValue) {
            return edited instanceof Boolean b ? new Value.BooleanValue(b)
                : new Value.BooleanValue(Boolean.parseBoolean(String.valueOf(edited).trim()));
        }
        if (current instanceof Value.DoubleValue) {
            try {
                return new Value.DoubleValue(Double.parseDouble(String.valueOf(edited).trim()));
            } catch (NumberFormatException e) {
                return null;
            }
        }
        return new Value.StringValue(String.valueOf(edited));
    }

}
