package frc.robot.util.constants;

import java.util.function.IntSupplier;

/**
 * Independently observes changes to one or more revision numbers.
 *
 * <p>
 * Intended for use from a single thread.
 */
public final class ChangeObserver {

    private final IntSupplier[] revisionSuppliers;
    private final int[] revisions;
    private final int[] newRevisions;

    /**
     * @param revisionSuppliers sources of revision numbers to watch; their current values are taken
     *        as the clean baseline
     */
    public ChangeObserver(IntSupplier... revisionSuppliers) {
        this.revisionSuppliers = revisionSuppliers.clone();
        this.revisions = new int[revisionSuppliers.length];
        this.newRevisions = new int[revisionSuppliers.length];

        for (int i = 0; i < revisions.length; i++) {
            revisions[i] = this.revisionSuppliers[i].getAsInt();
        }
    }

    /**
     * Runs the action once if any observed revision has changed since construction or the last
     * successfully handled change.
     */
    public void ifDirty(Runnable onDirty) {
        boolean dirty = false;

        for (int i = 0; i < revisions.length; i++) {
            newRevisions[i] = revisionSuppliers[i].getAsInt();
            dirty |= newRevisions[i] != revisions[i];
        }

        if (dirty) {
            onDirty.run();
            System.arraycopy(newRevisions, 0, revisions, 0, revisions.length);
        }
    }
}
