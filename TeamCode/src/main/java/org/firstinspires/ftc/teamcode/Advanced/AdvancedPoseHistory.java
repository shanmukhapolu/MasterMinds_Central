package org.firstinspires.ftc.teamcode.Advanced;

/**
 * Fixed-size history of Pedro field poses and turret encoder angles.
 *
 * Vision frames are delayed relative to the control loop. A detection must be
 * transformed with the pose and turret angle from the frame-acquisition time,
 * not the values read when the detection is finally processed.
 *
 * All timestamps use System.nanoTime(). All angles are radians except the
 * turret angle, which is stored in degrees.
 */
public final class AdvancedPoseHistory {
    private static final int CAPACITY = 256;

    public static final class Sample {
        public final long nanoTime;
        public final double x;
        public final double y;
        public final double headingRad;
        public final double turretAngleDeg;

        private Sample(long nanoTime, double x, double y,
                       double headingRad, double turretAngleDeg) {
            this.nanoTime = nanoTime;
            this.x = x;
            this.y = y;
            this.headingRad = headingRad;
            this.turretAngleDeg = turretAngleDeg;
        }
    }

    private final long[] times = new long[CAPACITY];
    private final double[] xs = new double[CAPACITY];
    private final double[] ys = new double[CAPACITY];
    private final double[] headings = new double[CAPACITY];
    private final double[] turretAngles = new double[CAPACITY];

    private int next;
    private int count;

    public void clear() {
        next = 0;
        count = 0;
    }

    public void add(long nanoTime, double x, double y,
                    double headingRad, double turretAngleDeg) {
        times[next] = nanoTime;
        xs[next] = x;
        ys[next] = y;
        headings[next] = headingRad;
        turretAngles[next] = turretAngleDeg;

        next = (next + 1) % CAPACITY;
        if (count < CAPACITY) count++;
    }

    /**
     * Interpolates a sample at the requested capture time.
     * Returns null when the requested time is outside the retained history.
     */
    public Sample sampleAt(long requestedTime) {
        if (count < 2) return null;

        int oldest = (next - count + CAPACITY) % CAPACITY;
        int newest = (next - 1 + CAPACITY) % CAPACITY;

        if (requestedTime < times[oldest] || requestedTime > times[newest]) {
            return null;
        }

        int older = oldest;
        for (int k = 1; k < count; k++) {
            int newer = (oldest + k) % CAPACITY;
            if (times[newer] >= requestedTime) {
                long span = times[newer] - times[older];
                if (span <= 0) {
                    return new Sample(times[newer], xs[newer], ys[newer],
                            headings[newer], turretAngles[newer]);
                }

                double t = (double) (requestedTime - times[older]) / (double) span;
                double dh = wrapRadians(headings[newer] - headings[older]);

                return new Sample(
                        requestedTime,
                        lerp(xs[older], xs[newer], t),
                        lerp(ys[older], ys[newer], t),
                        wrapRadians(headings[older] + dh * t),
                        lerp(turretAngles[older], turretAngles[newer], t)
                );
            }
            older = newer;
        }

        return null;
    }

    public int size() {
        return count;
    }

    private static double lerp(double a, double b, double t) {
        return a + (b - a) * t;
    }

    private static double wrapRadians(double angle) {
        while (angle > Math.PI) angle -= 2.0 * Math.PI;
        while (angle < -Math.PI) angle += 2.0 * Math.PI;
        return angle;
    }
}
