package com.ctre.phoenix6;

import java.util.Arrays;
import org.jspecify.annotations.NullMarked;
import com.ctre.phoenix6.Timestamp.TimestampSource;
import com.ctre.phoenix6.jni.StatusSignalJNI;

/**
 * Allocation-free version of {@link BaseStatusSignal#waitForAll(double, BaseStatusSignal...)}.
 *
 * <p>
 * CTRE's {@code waitForAllImpl} allocates a list wrapper and a {@code StatusSignalJNI[]} on every
 * call, and {@link StatusCode#valueOf(int)} boxes its argument for codes outside the small-integer
 * cache. This class builds the array once, repeats the same JNI call and post-processing, and
 * looks status codes up in a sorted table.
 *
 * <p>
 * <b>Caveat:</b> it sits in CTRE's package so it can write the signals' package-private and
 * protected state ({@code jni}, {@code baseValue}, {@code error}, {@code timestamps},
 * {@code updateUnits}). That works on the classpath, which is how WPILib runs robot code. It
 * mirrors Phoenix 6 v26.1.3 internals. Phoenix 26.3.x changed {@code JNI_WaitForAll} to take the
 * network as UTF-8 bytes, so this file stops compiling on upgrade, which is the cue to re-check it
 * against {@code BaseStatusSignal.waitForAllImpl}. Unlike CTRE's version it skips the
 * firmware-version check and per-signal error reporting; do one normal {@code waitForAll} at
 * startup to get those.
 */
@NullMarked
public final class SignalBatch {

    private static final int[] CODE_VALUES;
    private static final StatusCode[] CODES;

    static {
        StatusCode[] all = StatusCode.values().clone();
        Arrays.sort(all, (a, b) -> Integer.compare(a.value, b.value));
        CODES = all;
        CODE_VALUES = new int[all.length];
        for (int i = 0; i < all.length; i++) {
            CODE_VALUES[i] = all[i].value;
        }
    }

    /** Allocation-free {@link StatusCode#valueOf(int)}. */
    static StatusCode statusOf(int value) {
        int idx = Arrays.binarySearch(CODE_VALUES, value);
        return idx >= 0 ? CODES[idx] : CODES[0];
    }

    private final BaseStatusSignal[] signals;
    private final StatusSignalJNI[] jni;
    private final String network;

    /**
     * Creates a batch of signals to wait on together.
     *
     * @param canBus the bus every signal is on
     * @param signals signals to wait on together
     */
    public SignalBatch(CANBus canBus, BaseStatusSignal... signals) {
        this.signals = signals.clone();
        this.jni = new StatusSignalJNI[this.signals.length];
        for (int i = 0; i < this.signals.length; i++) {
            this.jni[i] = this.signals[i].jni;
        }
        this.network = canBus.getName();
    }

    /** Number of signals in the batch. */
    public int size() {
        return signals.length;
    }

    /**
     * Waits up to {@code timeoutSeconds} for new data on every signal. A timeout of 0 refreshes
     * without blocking.
     *
     * @return status of the wait ({@link StatusCode#OK} if every signal got data)
     */
    public StatusCode waitForAll(double timeoutSeconds) {
        if (signals.length == 0) {
            return StatusCode.OK;
        }
        int err = StatusSignalJNI.JNI_WaitForAll(network, timeoutSeconds, jni);
        for (int i = 0; i < signals.length; i++) {
            BaseStatusSignal sig = signals[i];
            StatusSignalJNI j = jni[i];
            sig.error = statusOf(j.statusCode);
            sig.baseValue = j.value;
            sig.timestamps.update(j.swtimeStampSeconds, TimestampSource.System, true,
                j.hwtimeStampSeconds, TimestampSource.CANivore, true, j.ecutimeStampSeconds,
                TimestampSource.Device, j.ecutimeStampSeconds != 0.0);
            sig.updateUnits(j.unitsKey);
        }
        return statusOf(err);
    }
}
