package frc.tuner;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;
import javax.swing.table.AbstractTableModel;
import frc.tuner.source.SourceIndex;
import frc.tuner.source.SourceIndex.Saved;
import frc.tuner.source.Value;

/**
 * Tunable keys as a tree: each group name is split on {@code /} into folders, and the group's keys
 * are the leaves. Table rows are the currently visible nodes; collapsing a folder hides everything
 * under it. Editing the Robot column of a key sends the new value to the robot. Must be used on
 * the Swing thread.
 */
public final class TunerTableModel extends AbstractTableModel {

    public static final int NAME = 0;
    public static final int ROBOT = 1;
    public static final int SOURCE = 2;
    private static final String[] COLUMNS = {"Name", "Robot", "Source"};

    /** A table row: either a {@link Folder} or a key ({@link Row}). */
    public sealed interface Node permits Folder, Row {
        /** Text for the Name column. */
        String label();

        /** Nesting level; top-level nodes are 0. */
        int depth();

        /** The enclosing folder, or null at the top level. */
        Folder parent();

        /** True if this key, or any key under this folder, differs from source. */
        boolean differs();
    }

    /** A {@code /}-separated prefix of one or more group names. */
    public static final class Folder implements Node {
        /** Full path, e.g. {@code Swerve/Module0}. */
        public final String path;
        private final String label;
        private final int depth;
        private final Folder parent;
        private final Map<String, Folder> folders = new TreeMap<>();
        private final List<Row> keys = new ArrayList<>();

        Folder(String path, String label, int depth, Folder parent) {
            this.path = path;
            this.label = label;
            this.depth = depth;
            this.parent = parent;
        }

        @Override
        public String label() {
            return label;
        }

        @Override
        public int depth() {
            return depth;
        }

        @Override
        public Folder parent() {
            return parent;
        }

        @Override
        public boolean differs() {
            return keys.stream().anyMatch(Row::differs)
                || folders.values().stream().anyMatch(Folder::differs);
        }

        /** Every key under this folder, at any depth. */
        public List<Row> allKeys() {
            List<Row> out = new ArrayList<>();
            collect(out);
            return out;
        }

        private void collect(List<Row> out) {
            folders.values().forEach(f -> f.collect(out));
            out.addAll(keys);
        }
    }

    /** One tunable key. {@code robot} is null until the robot sends a value. */
    public static final class Row implements Node {
        public final String name;
        public final String key;
        public final String type;
        public Value robot;
        public Saved saved = new Saved.NoChain();
        private Folder parent;

        Row(String name, String key, String type) {
            this.name = name;
            this.key = key;
            this.type = type;
        }

        @Override
        public String label() {
            return key;
        }

        @Override
        public int depth() {
            return parent == null ? 0 : parent.depth + 1;
        }

        @Override
        public Folder parent() {
            return parent;
        }

        /** True if source gives a value and it differs from the robot's. */
        @Override
        public boolean differs() {
            Value s = saved.value();
            return robot != null && s != null && !s.equals(robot);
        }
    }

    private final List<Row> rows = new ArrayList<>();
    private final Set<String> collapsed = new HashSet<>();
    private Folder root = new Folder("", "", -1, null);
    private final List<Node> visible = new ArrayList<>();
    private final RobotConnection robot;
    private SourceIndex index;

    public TunerTableModel(RobotConnection robot, SourceIndex index) {
        this.robot = robot;
        this.index = index;
    }

    /** Add or update a key from the robot. */
    public void update(RobotConnection.Update u) {
        Row row = find(u.name(), u.key());
        if (row == null) {
            row = new Row(u.name(), u.key(), u.type());
            row.saved = index.saved(u.name(), u.key());
            rows.add(row);
            rows.sort(Comparator.comparing((Row r) -> r.name).thenComparing(r -> r.key));
            rebuildTree();
            fireTableDataChanged();
        }
        if (u.value() != null) {
            row.robot = u.value();
            fireChanged(row);
        }
    }

    /** Switch to a freshly loaded source index. */
    public void setIndex(SourceIndex index) {
        this.index = index;
        for (Row r : rows) {
            r.saved = index.saved(r.name, r.key);
        }
        if (!visible.isEmpty()) {
            fireTableRowsUpdated(0, visible.size() - 1);
        }
    }

    /** The key for {@code name}/{@code key}, or null if the robot hasn't sent it. */
    public Row find(String name, String key) {
        for (Row r : rows) {
            if (r.name.equals(name) && r.key.equals(key)) {
                return r;
            }
        }
        return null;
    }

    /** The node shown at table row {@code i}. */
    public Node node(int i) {
        return visible.get(i);
    }

    /** The table row showing {@code node}, or -1 if it's inside a collapsed folder. */
    public int indexOf(Node node) {
        for (int i = 0; i < visible.size(); i++) {
            if (visible.get(i) == node) {
                return i;
            }
        }
        return -1;
    }

    /** Every key, including ones inside collapsed folders. */
    public List<Row> rows() {
        return List.copyOf(rows);
    }

    public boolean isExpanded(Folder f) {
        return !collapsed.contains(f.path);
    }

    /** Expand or collapse {@code f}. Rows before and at {@code f} keep their indices. */
    public void setExpanded(Folder f, boolean expanded) {
        if (isExpanded(f) == expanded) {
            return;
        }
        if (expanded) {
            collapsed.remove(f.path);
        } else {
            collapsed.add(f.path);
        }
        int at = indexOf(f);
        int before = visible.size();
        rebuildVisible();
        if (at < 0) {
            return;
        }
        int delta = visible.size() - before;
        if (delta > 0) {
            fireTableRowsInserted(at + 1, at + delta);
        } else if (delta < 0) {
            fireTableRowsDeleted(at + 1, at - delta);
        }
        fireTableRowsUpdated(at, at);
    }

    /** Expand or collapse every folder. */
    public void setAllExpanded(boolean expanded) {
        collapsed.clear();
        if (!expanded) {
            addFolders(root, collapsed);
        }
        rebuildVisible();
        fireTableDataChanged();
    }

    private static void addFolders(Folder f, Set<String> out) {
        for (Folder child : f.folders.values()) {
            out.add(child.path);
            addFolders(child, out);
        }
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
        fireChanged(row);
    }

    /** Repaint {@code row} and its folders, whose highlighting depends on it. */
    private void fireChanged(Row row) {
        for (Node n = row; n != null; n = n.parent()) {
            int i = indexOf(n);
            if (i >= 0) {
                fireTableRowsUpdated(i, i);
            }
        }
    }

    private void rebuildTree() {
        root = new Folder("", "", -1, null);
        for (Row r : rows) {
            Folder f = root;
            for (String segment : r.name.split("/")) {
                if (segment.isEmpty()) {
                    continue;
                }
                Folder parent = f;
                String path = parent.path.isEmpty() ? segment : parent.path + "/" + segment;
                f = parent.folders.computeIfAbsent(segment,
                    s -> new Folder(path, s, parent.depth + 1, parent));
            }
            r.parent = f == root ? null : f;
            f.keys.add(r);
        }
        rebuildVisible();
    }

    private void rebuildVisible() {
        visible.clear();
        addVisible(root);
    }

    private void addVisible(Folder f) {
        for (Folder child : f.folders.values()) {
            visible.add(child);
            if (isExpanded(child)) {
                addVisible(child);
            }
        }
        visible.addAll(f.keys);
    }

    @Override
    public int getRowCount() {
        return visible.size();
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
        return column == ROBOT && visible.get(row) instanceof Row r && r.robot != null;
    }

    @Override
    public Object getValueAt(int rowIndex, int column) {
        Node n = visible.get(rowIndex);
        if (column == NAME) {
            return n.label();
        }
        if (!(n instanceof Row r)) {
            return null;
        }
        return column == ROBOT ? r.robot : describe(r.saved);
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
        if (!(visible.get(rowIndex) instanceof Row r)) {
            return;
        }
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
