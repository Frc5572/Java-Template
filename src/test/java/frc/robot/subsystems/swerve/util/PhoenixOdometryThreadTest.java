package frc.robot.subsystems.swerve.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import java.lang.management.ManagementFactory;
import java.util.concurrent.locks.ReentrantLock;
import org.junit.jupiter.api.Test;
import com.ctre.phoenix6.CANBus;
import frc.robot.subsystems.swerve.util.PhoenixOdometryThread.SampleQueue;

class PhoenixOdometryThreadTest {

    private double genericValue = 0.0;

    @Test
    void samplesQueueInOrderAndDropWhenFull() {
        var thread = new PhoenixOdometryThread(new ReentrantLock(), CANBus.roboRIO());
        SampleQueue generic = thread.registerSignal(() -> genericValue);
        SampleQueue times = thread.makeTimestampQueue();

        for (int i = 0; i < PhoenixOdometryThread.QUEUE_CAPACITY + 5; i++) {
            genericValue = i * 10.0;
            thread.recordSample(100.0 + i, 7.0 + i);
        }
        assertEquals(PhoenixOdometryThread.QUEUE_CAPACITY, generic.size());
        assertEquals(PhoenixOdometryThread.QUEUE_CAPACITY, times.size());
        for (int i = 0; i < generic.size(); i++) {
            assertEquals(i * 10.0, generic.value(i));
            assertEquals(100.0 + i, generic.timestamp(i));
            assertEquals(100.0 + i, times.value(i));
        }
        double[] copied = times.copyValues();
        assertEquals(PhoenixOdometryThread.QUEUE_CAPACITY, copied.length);
        generic.clear();
        times.clear();
        assertEquals(0, generic.size());

        thread.recordSample(200.0, 0.0);
        assertEquals(1, generic.size());
        assertEquals(200.0, times.value(0));
    }

    @Test
    void recordSampleDoesNotAllocate() {
        var thread = new PhoenixOdometryThread(new ReentrantLock(), CANBus.roboRIO());
        SampleQueue[] queues = new SampleQueue[9];
        for (int i = 0; i < queues.length; i++) {
            queues[i] = thread.registerSignal(() -> genericValue);
        }
        SampleQueue times = thread.makeTimestampQueue();

        var mx = (com.sun.management.ThreadMXBean) ManagementFactory.getThreadMXBean();
        @SuppressWarnings("deprecation") // threadId() needs Java 19; the robot runs 17
        long tid = Thread.currentThread().getId();
        long bytes = 0;
        // Second pass is measured, after JIT warm-up.
        for (int pass = 0; pass < 2; pass++) {
            long before = mx.getThreadAllocatedBytes(tid);
            for (int step = 0; step < 200_000; step++) {
                genericValue = step;
                thread.recordSample(step * 0.01, step * 0.01 - 3.0);
                if (step % 5 == 4) {
                    for (SampleQueue q : queues) {
                        q.clear();
                    }
                    times.clear();
                }
            }
            bytes = mx.getThreadAllocatedBytes(tid) - before;
        }
        // Allow a little slack for the measurement itself.
        assertEquals(0, bytes, 1024, "bytes allocated over 200k samples");
    }

    @Test
    void latencyCompensationMatchesCtre() {
        // value + slope * age
        assertEquals(1.0 + 2.0 * 0.05,
            LatencyCompensation.compensate(1.0, 2.0, 10.0, 10.05), 1e-12);
        // age capped at 0.3 s
        assertEquals(1.0 + 2.0 * 0.3, LatencyCompensation.compensate(1.0, 2.0, 10.0, 12.0),
            1e-12);
        // missing slopes/timestamps (old logs) fall back to the raw value
        assertEquals(5.0, LatencyCompensation.compensate(new double[] {5.0}, new double[0],
            new double[0], new double[] {1.0}, 0));
        assertEquals(5.0 + 1.0 * 0.01, LatencyCompensation.compensate(new double[] {5.0},
            new double[] {1.0}, new double[] {0.99}, new double[] {1.0}, 0), 1e-12);
    }
}
