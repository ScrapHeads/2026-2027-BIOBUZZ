package org.firstinspires.ftc.teamcode.util.tuning;

import static org.firstinspires.ftc.teamcode.config.FlywheelTurretAutoTuneConfig.*;

/** Observes Dashboard value changes without writing back to its editable request field. */
public final class AutoTuneCommandGate {
    private int lastCode;
    private boolean previousA = true;

    /** Ignore inherited/pre-START requests and held buttons; never mutate Dashboard's value. */
    public void synchronize(boolean a) {
        lastCode = REQUEST;
        previousA = a;
    }

    public Action poll(boolean a, boolean b, boolean busy) {
        int code = REQUEST;
        boolean changed = code != lastCode;
        boolean pressedA = a && !previousA;
        lastCode = code;
        previousA = a;
        if (b || code == Action.STOP.requestCode) return Action.STOP;
        // Track changes even while busy, so no command or held A press queues a later run.
        if (busy) return Action.NONE;
        if (pressedA) return Action.RUN_ALL;
        return changed ? Action.fromRequest(code) : Action.NONE;
    }
}
