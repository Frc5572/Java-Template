package frc.robot.subsystems.swerve.util;

import java.util.Arrays;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.DoubleSupplier;
import org.jspecify.annotations.NullMarked;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.SignalBatch;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import edu.wpi.first.wpilibj.RobotController;
import frc.robot.Constants;

/**
 * Background thread responsible for sampling odometry-related signals at a higher frequency than
 * the main robot loop.
 *
 * <p>
 * This thread only samples. It does no estimation: every sample is pushed into a
 * {@link SampleQueue}, and the main loop drains the queues into AdvantageKit inputs and runs the
 * math there, so replay re-runs it.
 *
 * <p>
 * Two categories of signals may be registered:
 * <ul>
 * <li><b>Phoenix signals</b> - {@link StatusSignal} instances that can be synchronized and
 * timestamped by the CTRE Phoenix framework</li>
 * <li><b>Generic signals</b> - arbitrary {@link DoubleSupplier}s sampled at the same rate as
 * Phoenix signals</li>
 * </ul>
 *
 * <h2>Timestamps</h2> All times are FPGA seconds. Each sample cycle records:
 * <ul>
 * <li>the <b>sample time</b> (when this thread read the signals), into every queue made with
 * {@link #makeTimestampQueue()};</li>
 * <li>for each Phoenix signal, the signal's own timestamp (when the device measured it), as that
 * queue's {@linkplain SampleQueue#timestamp(int) timestamp}. Generic signals use the sample
 * time.</li>
 * </ul>
 * The main loop can then latency-compensate each value to the sample time (see
 * {@link LatencyCompensation}), the same way CTRE's swerve odometry does.
 *
 * <h2>Allocation</h2> After {@link #start()}, the sampling loop does not allocate: values go into
 * primitive ring buffers, Phoenix signals are read with a preallocated {@link SignalBatch}, and
 * registered signals live in arrays. The one exception is contention on the shared odometry lock,
 * where {@link ReentrantLock} may allocate a small wait-queue node.
 *
 * <p>
 * If running on a CAN-FD network, Phoenix signals are synchronized using
 * {@link SignalBatch#waitForAll(double)} with a timeout of two periods, allowing all signals to be
 * sampled at nearly the same timestamp. On non-CAN-FD networks, the thread sleeps for the
 * configured odometry period and refreshes signals without blocking.
 *
 * <p>
 * The thread runs as a daemon and will terminate automatically when the JVM exits.
 */
@NullMarked
public class PhoenixOdometryThread extends Thread {

    /** Samples each queue holds before new samples are dropped. */
    public static final int QUEUE_CAPACITY = 20;

    private static final AtomicInteger THREAD_IDS = new AtomicInteger();

    /**
     * Fixed-capacity queue of samples, each a value and an FPGA timestamp in seconds.
     *
     * <p>
     * Written by the odometry thread and read by the main loop, both while holding the odometry
     * lock. Reading methods must only be called while holding that lock. When full, new samples
     * are dropped (every queue is written in the same cycle, so they all drop together).
     */
    @NullMarked
    public static final class SampleQueue {
        private final double[] values = new double[QUEUE_CAPACITY];
        private final double[] timestamps = new double[QUEUE_CAPACITY];
        private int size = 0;

        SampleQueue() {}

        void offer(double value, double timestamp) {
            if (size == QUEUE_CAPACITY) {
                return;
            }
            values[size] = value;
            timestamps[size] = timestamp;
            size++;
        }

        /** Number of queued samples. */
        public int size() {
            return size;
        }

        /** Value of the {@code i}th oldest queued sample. */
        public double value(int i) {
            return values[i];
        }

        /** Timestamp (FPGA seconds) of the {@code i}th oldest queued sample. */
        public double timestamp(int i) {
            return timestamps[i];
        }

        /** Removes every queued sample. */
        public void clear() {
            size = 0;
        }

        /** Copies the queued values into a new array, oldest first. */
        public double[] copyValues() {
            return Arrays.copyOf(values, size);
        }

        /** Copies the queued timestamps into a new array, oldest first. */
        public double[] copyTimestamps() {
            return Arrays.copyOf(timestamps, size);
        }
    }

    /** Lock shared with odometry consumers to ensure consistent sampling */
    private final Lock odometryLock;

    /** Lock protecting signal registration and Phoenix signal refresh */
    private final Lock signalsLock = new ReentrantLock();

    private final CANBus canBus;

    /** Registered Phoenix status signals */
    private BaseStatusSignal[] phoenixSignals = new BaseStatusSignal[0];
    /** Batch used to wait on / refresh {@link #phoenixSignals} without allocating */
    private SignalBatch phoenixBatch;
    /** Registered non-Phoenix signal suppliers */
    private DoubleSupplier[] genericSignals = new DoubleSupplier[0];
    /** Output queues corresponding to Phoenix signals */
    private SampleQueue[] phoenixQueues = new SampleQueue[0];
    /** Output queues corresponding to generic signals */
    private SampleQueue[] genericQueues = new SampleQueue[0];
    /** Queues receiving the sample time of each cycle */
    private SampleQueue[] timestampQueues = new SampleQueue[0];

    /** Whether the served CAN bus supports CAN-FD synchronization */
    private final boolean isCANFD;

    /**
     * Creates a new odometry sampling thread.
     *
     * @param odometryLock lock shared with consumers to ensure that sampled values and timestamps
     *        are read atomically
     * @param canBus CAN bus whose signals are sampled by this thread
     */
    public PhoenixOdometryThread(Lock odometryLock, CANBus canBus) {
        this.odometryLock = odometryLock;
        this.canBus = canBus;
        this.isCANFD = canBus.isNetworkFD();
        this.phoenixBatch = new SignalBatch(canBus);
        this.setName("PhoenixOdometryThread-" + THREAD_IDS.incrementAndGet() + canBus);
        this.setDaemon(true);
    }

    /**
     * Starts the thread if at least one signal has been registered.
     *
     * <p>
     * This prevents spawning an idle background thread when no signals are being sampled.
     */
    @Override
    public synchronized void start() {
        // Only start the thread if stuff is actually registered.
        if (phoenixQueues.length > 0 || genericQueues.length > 0) {
            super.start();
        }
    }

    private static <T> T[] append(T[] array, T item) {
        T[] out = Arrays.copyOf(array, array.length + 1);
        out[array.length] = item;
        return out;
    }

    /**
     * Registers a Phoenix {@link StatusSignal} to be sampled by the thread.
     *
     * <p>
     * The returned queue receives one sample per odometry tick: the signal value and the signal's
     * own timestamp converted to FPGA seconds. Pass a {@linkplain StatusSignal#clone() clone} if
     * the main loop also refreshes the same signal object.
     *
     * <p>
     * This method is thread-safe and may be called before the thread starts.
     *
     * @param signal Phoenix status signal to sample
     * @return queue containing sampled signal values
     */
    public SampleQueue registerSignal(StatusSignal<?> signal) {
        SampleQueue queue = new SampleQueue();
        signalsLock.lock();
        odometryLock.lock();
        try {
            phoenixSignals = append(phoenixSignals, signal);
            phoenixBatch = new SignalBatch(canBus, phoenixSignals);
            phoenixQueues = append(phoenixQueues, queue);
        } finally {
            odometryLock.unlock();
            signalsLock.unlock();
        }
        return queue;
    }

    /**
     * Registers a generic value supplier to be sampled at the odometry rate.
     *
     * <p>
     * This is useful for signals not managed by Phoenix (e.g., WPILib sensors or computed values).
     * Samples are timestamped with the sample time. The supplier runs on the odometry thread, so
     * it should not allocate.
     *
     * @param signal supplier producing the value to sample
     * @return queue containing sampled values
     */
    public SampleQueue registerSignal(DoubleSupplier signal) {
        SampleQueue queue = new SampleQueue();
        signalsLock.lock();
        odometryLock.lock();
        try {
            genericSignals = append(genericSignals, signal);
            genericQueues = append(genericQueues, queue);
        } finally {
            odometryLock.unlock();
            signalsLock.unlock();
        }
        return queue;
    }

    /**
     * Creates a queue that receives the sample time (FPGA seconds) of each sampling cycle as its
     * {@linkplain SampleQueue#value(int) values}.
     *
     * @return queue of sample times (seconds)
     */
    public SampleQueue makeTimestampQueue() {
        SampleQueue queue = new SampleQueue();
        odometryLock.lock();
        try {
            timestampQueues = append(timestampQueues, queue);
        } finally {
            odometryLock.unlock();
        }
        return queue;
    }

    /**
     * Main sampling loop.
     *
     * <p>
     * The thread runs indefinitely, sampling all registered signals at
     * {@code Constants.Swerve.odometryFrequency}.
     *
     * <p>
     * Sampling behavior differs depending on CAN capabilities:
     * <ul>
     * <li><b>CAN-FD:</b> waits for all Phoenix signals to update together</li>
     * <li><b>Non-CAN-FD:</b> sleeps for the target period and refreshes without blocking</li>
     * </ul>
     *
     * <p>
     * All sampled values and timestamps are enqueued atomically under the odometry lock to ensure
     * consistency for consumers. A cycle whose Phoenix read fails is skipped.
     */
    @Override
    public void run() {
        final double fdTimeout = 2.0 / Constants.Swerve.odometryFrequency;
        final long sleepMillis = (long) (1000.0 / Constants.Swerve.odometryFrequency);

        while (true) {
            StatusCode status = StatusCode.OK;
            signalsLock.lock();
            try {
                if (isCANFD && phoenixBatch.size() > 0) {
                    status = phoenixBatch.waitForAll(fdTimeout);
                } else {
                    Thread.sleep(sleepMillis);
                    status = phoenixBatch.waitForAll(0.0);
                }
            } catch (InterruptedException e) {
                e.printStackTrace();
            } finally {
                signalsLock.unlock();
            }

            if (!status.isOK()) {
                continue;
            }

            odometryLock.lock();
            try {
                // Read both clocks back to back so Phoenix timestamps convert to FPGA time.
                double phoenixNow = Utils.getCurrentTimeSeconds();
                double fpgaNow = RobotController.getFPGATime() / 1e6;
                recordSample(fpgaNow, phoenixNow);
            } finally {
                odometryLock.unlock();
            }
        }
    }

    /**
     * Pushes one cycle of samples into the queues. Caller holds the odometry lock.
     *
     * @param fpgaNow sample time, FPGA seconds
     * @param phoenixNow the same instant in Phoenix's time base
     *        ({@link Utils#getCurrentTimeSeconds()})
     */
    void recordSample(double fpgaNow, double phoenixNow) {
        final double phoenixToFpga = fpgaNow - phoenixNow;
        final BaseStatusSignal[] signals = phoenixSignals;
        final SampleQueue[] queues = phoenixQueues;
        for (int i = 0; i < signals.length; i++) {
            BaseStatusSignal signal = signals[i];
            queues[i].offer(signal.getValueAsDouble(),
                signal.getTimestamp().getTime() + phoenixToFpga);
        }
        final DoubleSupplier[] generic = genericSignals;
        final SampleQueue[] genericQs = genericQueues;
        for (int i = 0; i < generic.length; i++) {
            genericQs[i].offer(generic[i].getAsDouble(), fpgaNow);
        }
        final SampleQueue[] timeQs = timestampQueues;
        for (int i = 0; i < timeQs.length; i++) {
            timeQs[i].offer(fpgaNow, fpgaNow);
        }
    }

}
