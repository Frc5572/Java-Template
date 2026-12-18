package frc.tuner;

import static org.junit.jupiter.api.Assertions.assertEquals;
import java.io.IOException;
import java.net.ServerSocket;
import java.nio.file.Path;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import edu.wpi.first.networktables.NetworkTableInstance;
import frc.robot.util.constants.ChangeObserver;
import frc.robot.util.constants.PIDConstants;
import frc.robot.util.constants.PIDConstantsBuilder;
import frc.robot.util.constants.TunableConstants;
import frc.tuner.source.Value;

class TunerRobotTest {

    @Test
    void zeroedOffsetCancelsReading() {
        assertEquals(-0.1, SwerveOffsets.zeroedOffset(0.0, 0.1), 1e-12);
        assertEquals(0.0, SwerveOffsets.zeroedOffset(0.25, 0.25), 1e-12);
        // Wraps into [-0.5, 0.5)
        assertEquals(-0.4, SwerveOffsets.zeroedOffset(0.4, -0.2), 1e-12);
        assertEquals(0.3, SwerveOffsets.zeroedOffset(-0.4, 0.3), 1e-12);
        assertEquals("Swerve/Module2/AngleAbsolutePosition",
            SwerveOffsets.absoluteAngleKey("Swerve/Module2/Encoder"));
    }

    private static void await(BooleanSupplier condition, Runnable each) throws Exception {
        for (int i = 0; i < 100; i++) {
            each.run();
            if (condition.getAsBoolean()) {
                return;
            }
            Thread.sleep(20);
        }
        throw new AssertionError("timed out");
    }

    /** A port nothing is listening on, so the test doesn't clash with a running robot sim. */
    private static int freePort() throws IOException {
        try (ServerSocket socket = new ServerSocket(0)) {
            return socket.getLocalPort();
        }
    }

    @Test
    void tunesOverNetworkTables(@TempDir Path dir) throws Exception {
        // TunableConstants always publishes to the default instance, so the "robot" uses it too
        NetworkTableInstance robotNt = NetworkTableInstance.getDefault();
        int port = freePort();
        robotNt.startServer(dir.resolve("networktables.json").toString(), "", 0, port);
        PIDConstants pid = new PIDConstantsBuilder("TunerTest/PID").kP(1.0).finish();
        ChangeObserver observer = TunableConstants.observe(pid);

        Map<String, Value> seen = new ConcurrentHashMap<>();
        try (RobotConnection conn = new RobotConnection(u -> {
            if (u.value() != null) {
                seen.put(u.name() + "/" + u.key(), u.value());
            }
        }, c -> {
        })) {
            conn.connect("localhost", port);
            await(() -> new Value.DoubleValue(1.0).equals(seen.get("TunerTest/PID/kP")), () -> {
            });

            // Tuner -> robot
            conn.set("TunerTest/PID", "kP", new Value.DoubleValue(2.0));
            boolean[] dirty = {false};
            await(() -> dirty[0], () -> {
                pid.periodic();
                observer.ifDirty(() -> dirty[0] = true);
            });
            assertEquals(2.0, pid.kP);

            // Robot code -> tuner
            pid.kD = 0.5;
            await(() -> new Value.DoubleValue(0.5).equals(seen.get("TunerTest/PID/kD")),
                pid::periodic);
        } finally {
            robotNt.stopServer();
        }
    }

}
