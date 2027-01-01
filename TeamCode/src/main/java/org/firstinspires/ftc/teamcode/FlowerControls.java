package org.firstinspires.ftc.teamcode;

/** Continuous positional sweep while A is held, with immediate return home on release. */
final class FlowerControls {
    private final double home;
    private final double sweepStart;
    private final double sweepEnd;
    private final double secondsEachWay;
    private boolean active;
    private boolean releaseRequired;
    private double startedAt;

    FlowerControls(double home, double sweepStart, double sweepEnd, double secondsEachWay) {
        if (!validPosition(home) || !validPosition(sweepStart) || !validPosition(sweepEnd)
                || sweepStart >= sweepEnd
                || !Double.isFinite(secondsEachWay) || secondsEachWay <= 0) {
            throw new IllegalArgumentException("Invalid flower positions or sweep duration.");
        }
        this.home = home;
        this.sweepStart = sweepStart;
        this.sweepEnd = sweepEnd;
        this.secondsEachWay = secondsEachWay;
    }

    void reset() {
        active = false;
        releaseRequired = false;
    }

    double update(boolean buttonHeld, boolean stopAll, double nowSeconds) {
        if (stopAll) {
            active = false;
            releaseRequired = buttonHeld;
            return home;
        }
        if (!buttonHeld) {
            reset();
            return home;
        }
        if (releaseRequired) {
            return home;
        }
        if (!Double.isFinite(nowSeconds) || nowSeconds < 0) {
            active = false;
            releaseRequired = true;
            return home;
        }
        if (!active) {
            active = true;
            startedAt = nowSeconds;
        }
        if (nowSeconds < startedAt) {
            active = false;
            releaseRequired = true;
            return home;
        }

        // One smooth trip out and back per cycle; never return home while A stays held.
        double elapsed = nowSeconds - startedAt;
        double phase = (elapsed % (2 * secondsEachWay)) / secondsEachWay;
        double fraction = 0.5 - 0.5 * Math.cos(Math.PI * phase);
        return sweepStart + (sweepEnd - sweepStart) * fraction;
    }

    private static boolean validPosition(double position) {
        return Double.isFinite(position) && position >= 0 && position <= 1;
    }
}
