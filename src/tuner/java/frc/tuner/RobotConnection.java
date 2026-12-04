package frc.tuner;

import java.util.EnumSet;
import java.util.HashMap;
import java.util.Map;
import java.util.function.Consumer;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.GenericPublisher;
import edu.wpi.first.networktables.MultiSubscriber;
import edu.wpi.first.networktables.NetworkTableEvent;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTableValue;
import edu.wpi.first.networktables.StructSubscriber;
import frc.tuner.source.Value;

/**
 * NetworkTables client for the robot's {@code /Tunables/} topics (published by
 * {@code TunableConstants}). Listener callbacks run on an NT thread.
 */
public final class RobotConnection implements AutoCloseable {

    /** Prefix that {@code TunableConstants} publishes under. */
    public static final String PREFIX = "/Tunables/";

    /** A tunable topic: its group name, key, and current value (null if not yet received). */
    public record Update(String name, String key, String type, Value value) {
    }

    private final NetworkTableInstance inst = NetworkTableInstance.create();
    private final MultiSubscriber subscriber;
    private final Map<String, GenericPublisher> publishers = new HashMap<>();
    private final Map<String, StructSubscriber<Rotation2d>> rotationSubs = new HashMap<>();

    /**
     * @param onUpdate called with each new topic and value
     * @param onConnection called with true/false when the connection changes
     */
    public RobotConnection(Consumer<Update> onUpdate, Consumer<Boolean> onConnection) {
        inst.startClient4("Tuner");
        subscriber = new MultiSubscriber(inst, new String[] {PREFIX});
        inst.addListener(new String[] {PREFIX}, EnumSet.of(NetworkTableEvent.Kind.kPublish,
            NetworkTableEvent.Kind.kValueAll, NetworkTableEvent.Kind.kImmediate), ev -> {
                if (ev.topicInfo != null) {
                    Update u = toUpdate(ev.topicInfo.name, ev.topicInfo.typeStr, null);
                    if (u != null) {
                        onUpdate.accept(u);
                    }
                } else if (ev.valueData != null) {
                    var topic = ev.valueData.getTopic();
                    Update u = toUpdate(topic.getName(), topic.getTypeString(),
                        ev.valueData.value);
                    if (u != null) {
                        onUpdate.accept(u);
                    }
                }
            });
        inst.addConnectionListener(true, ev -> onConnection.accept(inst.isConnected()));
    }

    /**
     * Connect to {@code target}: a team number (e.g. {@code 5572}) or a host name or address (e.g.
     * {@code localhost} for simulation).
     */
    public void connect(String target) {
        connect(target, NetworkTableInstance.kDefaultPort4);
    }

    /** Like {@link #connect(String)}, but to a server on {@code port} instead of the default. */
    public void connect(String target, int port) {
        String t = target.trim();
        if (t.matches("\\d+")) {
            inst.setServerTeam(Integer.parseInt(t), port);
        } else {
            inst.setServer(t, port);
        }
    }

    private static Update toUpdate(String topic, String type, NetworkTableValue ntValue) {
        if (!topic.startsWith(PREFIX)) {
            return null;
        }
        String rest = topic.substring(PREFIX.length());
        int slash = rest.lastIndexOf('/');
        if (slash <= 0) {
            return null;
        }
        Value value = null;
        if (ntValue != null && ntValue.isValid()) {
            value = switch (ntValue.getType()) {
                case kDouble -> new Value.DoubleValue(ntValue.getDouble());
                case kBoolean -> new Value.BooleanValue(ntValue.getBoolean());
                case kString -> new Value.StringValue(ntValue.getString());
                default -> null;
            };
        }
        return new Update(rest.substring(0, slash), rest.substring(slash + 1), type, value);
    }

    /** Send a new value for {@code name}/{@code key} to the robot. */
    public synchronized void set(String name, String key, Value value) {
        String topic = PREFIX + name + "/" + key;
        String type = value instanceof Value.DoubleValue ? "double"
            : value instanceof Value.BooleanValue ? "boolean" : "string";
        GenericPublisher pub = publishers.computeIfAbsent(topic,
            t -> inst.getTopic(t).genericPublish(type));
        if (value instanceof Value.DoubleValue d) {
            pub.setDouble(d.value());
        } else if (value instanceof Value.BooleanValue b) {
            pub.setBoolean(b.value());
        } else if (value instanceof Value.StringValue s) {
            pub.setString(s.value());
        }
    }

    /** Latest {@code Rotation2d} logged by AdvantageKit at {@code key}, or null if none. */
    public synchronized Rotation2d loggedRotation(String key) {
        StructSubscriber<Rotation2d> sub = rotationSubs.computeIfAbsent(key, k -> inst
            .getStructTopic("/AdvantageKit/" + k, Rotation2d.struct).subscribe(null));
        return sub.get();
    }

    @Override
    public void close() {
        subscriber.close();
        inst.close();
    }

}
