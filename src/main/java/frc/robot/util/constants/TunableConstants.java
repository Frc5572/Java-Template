package frc.robot.util.constants;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import java.util.function.IntSupplier;
import java.util.function.Supplier;
import org.jspecify.annotations.NullMarked;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import edu.wpi.first.networktables.BooleanEntry;
import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringEntry;
import edu.wpi.first.util.function.BooleanConsumer;
import frc.robot.Constants;

/**
 * Base class for constants that can be tuned live over NetworkTables.
 *
 * <p>
 * Subclasses register each tunable field explicitly in their constructor with a getter and setter
 * (no reflection):
 *
 * <pre>{@code
 * public class FooConstants extends TunableConstants<FooConstants> {
 *     public double gain;
 *
 *     @TypeStateBuilder("FooConstantsBuilder")
 *     public FooConstants(@InitField String name, @RequiredField double gain) {
 *         super(name);
 *         this.gain = gain;
 *         addDouble("gain", () -> this.gain, v -> this.gain = v);
 *     }
 * }
 * }</pre>
 *
 * <p>
 * Values are published under {@code /Tunables/<name>/<key>} when {@link Constants#tunable} is set,
 * and logged under {@code Tunables/<name>} every time they are checked so replay reproduces any
 * live edits.
 *
 * <p>
 * Every instance is synced once per loop by {@link #updateAll()}. Consumers watch for changes with
 * a {@link ChangeObserver} from {@link #observe(TunableConstants...)}, so any number of consumers
 * can independently react to the same group.
 *
 * <p>
 * Fields may also be changed from code (e.g. {@code encoder.magnetOffset = 0.25}). The next update
 * publishes the new value to NetworkTables, logs it, and bumps the group's revision. If code and
 * NetworkTables both change a field in the same loop, the code value wins.
 *
 * @param <T> the subclass type
 */
@NullMarked
public abstract class TunableConstants<T extends TunableConstants<T>> implements LoggableInputs {

    private static final String ROOT = "Tunables/";
    private static final List<TunableConstants<?>> ALL = new ArrayList<>();

    private final String name;
    private final List<Field> fields = new ArrayList<>();
    int revisionId = 0;

    /**
     * @param name path for this group of constants, e.g. {@code "Swerve/DriveMotor"}
     */
    protected TunableConstants(String name) {
        this.name = name;
        synchronized (ALL) {
            ALL.add(this);
        }
    }

    /**
     * Sync and log every tunable group. Call once per loop, before anything that observes them
     * (e.g. at the start of {@code robotPeriodic()}).
     */
    public static void updateAll() {
        synchronized (ALL) {
            for (int i = 0; i < ALL.size(); i++) {
                ALL.get(i).periodic();
            }
        }
    }

    /** Name (path) of this group of constants. */
    public String getName() {
        return name;
    }

    /** Register a tunable {@code double} field. */
    protected final void addDouble(String key, DoubleSupplier getter, DoubleConsumer setter) {
        fields.add(new DoubleField(key, getter, setter));
    }

    /** Register a tunable {@code boolean} field. */
    protected final void addBoolean(String key, BooleanSupplier getter, BooleanConsumer setter) {
        fields.add(new BooleanField(key, getter, setter));
    }

    /** Register a tunable {@code String} field. */
    protected final void addString(String key, Supplier<String> getter, Consumer<String> setter) {
        fields.add(new StringField(key, getter, setter));
    }

    /**
     * Sync changes made from code or NetworkTables (or read from the replay log), log the current
     * values, and bump the revision if anything changed. Normally called via {@link #updateAll()}.
     */
    public final void periodic() {
        boolean readNetworkTables = Constants.tunable && !Logger.hasReplaySource();
        boolean isDirty = false;
        for (Field field : fields) {
            if (field.sync(readNetworkTables)) {
                isDirty = true;
            }
        }
        if (isDirty) {
            revisionId++;
        }
        Logger.processInputs(ROOT + name, this);
    }

    @Override
    public final void toLog(LogTable table) {
        for (Field field : fields) {
            field.toLog(table);
        }
    }

    @Override
    public final void fromLog(LogTable table) {
        boolean isDirty = false;
        for (Field field : fields) {
            if (field.fromLog(table)) {
                isDirty = true;
            }
        }
        if (isDirty) {
            revisionId++;
        }
    }

    /**
     * Create an observer that reports when any of {@code constants} changes. Starts clean: changes
     * made before this call are not reported.
     */
    public static ChangeObserver observe(TunableConstants<?>... constants) {
        return new ChangeObserver(Arrays.stream(constants)
            .map(c -> (IntSupplier) () -> c.revisionId).toArray(IntSupplier[]::new));
    }

    private String topic(String key) {
        return "/" + ROOT + name + "/" + key;
    }

    /**
     * One registered field. Each subclass keeps {@code synced}, the value last agreed on by code,
     * NetworkTables, and the log, so a change from any of them can be told apart. Subclasses are
     * per-type so doubles and booleans are never boxed.
     */
    private abstract static class Field {
        protected final String key;

        Field(String key) {
            this.key = key;
        }

        /** Pick up a change from code, then from NetworkTables. Returns true if it changed. */
        abstract boolean sync(boolean readNetworkTables);

        abstract void toLog(LogTable table);

        /** Take the logged value during replay. Returns true if it changed. */
        abstract boolean fromLog(LogTable table);
    }

    private final class DoubleField extends Field {
        private final DoubleSupplier getter;
        private final DoubleConsumer setter;
        private final DoubleEntry nt;
        private double synced;

        DoubleField(String key, DoubleSupplier getter, DoubleConsumer setter) {
            super(key);
            this.getter = getter;
            this.setter = setter;
            this.synced = getter.getAsDouble();
            this.nt = NetworkTableInstance.getDefault().getDoubleTopic(topic(key)).getEntry(synced);
            publish();
        }

        private void publish() {
            if (Constants.tunable) {
                nt.set(synced);
            }
        }

        // Double.compare treats NaN as equal to itself, so a NaN value doesn't read as always
        // dirty.
        private static boolean same(double a, double b) {
            return Double.compare(a, b) == 0;
        }

        @Override
        boolean sync(boolean readNetworkTables) {
            double current = getter.getAsDouble();
            if (!same(current, synced)) {
                synced = current;
                publish();
                return true;
            }
            if (readNetworkTables) {
                double fromNt = nt.get();
                if (!same(fromNt, synced)) {
                    synced = fromNt;
                    setter.accept(fromNt);
                    return true;
                }
            }
            return false;
        }

        @Override
        void toLog(LogTable table) {
            table.put(key, getter.getAsDouble());
        }

        @Override
        boolean fromLog(LogTable table) {
            double logged = table.get(key, getter.getAsDouble());
            if (same(logged, synced)) {
                return false;
            }
            synced = logged;
            setter.accept(logged);
            return true;
        }
    }

    private final class BooleanField extends Field {
        private final BooleanSupplier getter;
        private final BooleanConsumer setter;
        private final BooleanEntry nt;
        private boolean synced;

        BooleanField(String key, BooleanSupplier getter, BooleanConsumer setter) {
            super(key);
            this.getter = getter;
            this.setter = setter;
            this.synced = getter.getAsBoolean();
            this.nt =
                NetworkTableInstance.getDefault().getBooleanTopic(topic(key)).getEntry(synced);
            publish();
        }

        private void publish() {
            if (Constants.tunable) {
                nt.set(synced);
            }
        }

        @Override
        boolean sync(boolean readNetworkTables) {
            boolean current = getter.getAsBoolean();
            if (current != synced) {
                synced = current;
                publish();
                return true;
            }
            if (readNetworkTables) {
                boolean fromNt = nt.get();
                if (fromNt != synced) {
                    synced = fromNt;
                    setter.accept(fromNt);
                    return true;
                }
            }
            return false;
        }

        @Override
        void toLog(LogTable table) {
            table.put(key, getter.getAsBoolean());
        }

        @Override
        boolean fromLog(LogTable table) {
            boolean logged = table.get(key, getter.getAsBoolean());
            if (logged == synced) {
                return false;
            }
            synced = logged;
            setter.accept(logged);
            return true;
        }
    }

    private final class StringField extends Field {
        private final Supplier<String> getter;
        private final Consumer<String> setter;
        private final StringEntry nt;
        private String synced;

        StringField(String key, Supplier<String> getter, Consumer<String> setter) {
            super(key);
            this.getter = getter;
            this.setter = setter;
            this.synced = getter.get();
            this.nt = NetworkTableInstance.getDefault().getStringTopic(topic(key)).getEntry(synced);
            publish();
        }

        private void publish() {
            if (Constants.tunable) {
                nt.set(synced);
            }
        }

        @Override
        boolean sync(boolean readNetworkTables) {
            String current = getter.get();
            if (!Objects.equals(current, synced)) {
                synced = current;
                publish();
                return true;
            }
            if (readNetworkTables) {
                String fromNt = nt.get();
                if (!Objects.equals(fromNt, synced)) {
                    synced = fromNt;
                    setter.accept(fromNt);
                    return true;
                }
            }
            return false;
        }

        @Override
        void toLog(LogTable table) {
            table.put(key, getter.get());
        }

        @Override
        boolean fromLog(LogTable table) {
            String logged = table.get(key, getter.get());
            if (Objects.equals(logged, synced)) {
                return false;
            }
            synced = logged;
            setter.accept(logged);
            return true;
        }
    }

}
