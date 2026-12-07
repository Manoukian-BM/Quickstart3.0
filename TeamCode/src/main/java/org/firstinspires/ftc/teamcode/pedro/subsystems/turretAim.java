package org.firstinspires.ftc.teamcode.pedro.subsystems;

public final class turretAim {
    private static final double TWO_PI = 2.0 * Math.PI;

    private turretAim() {
    }

    /**
     * Predicts a robot pose over the lead time and returns the turret angle for a fixed field target.
     * Positions and linear velocities use inches and inches per second in the field frame;
     * angular values use radians and radians per second. Pivot offsets are in the robot frame.
     */
    public static double calculateTargetAngleRadians(
            double robotX,
            double robotY,
            double robotHeading,
            double velocityX,
            double velocityY,
            double angularVelocity,
            double targetX,
            double targetY,
            double turretPivotOffsetX,
            double turretPivotOffsetY,
            double leadTimeSeconds,
            double turretZeroOffsetRadians
    ) {
        requireFinite(
                robotX, robotY, robotHeading, velocityX, velocityY, angularVelocity,
                targetX, targetY, turretPivotOffsetX, turretPivotOffsetY,
                leadTimeSeconds, turretZeroOffsetRadians
        );
        if (leadTimeSeconds < 0.0) {
            throw new IllegalArgumentException("Lead time cannot be negative.");
        }

        double AngFuturo = robotHeading + angularVelocity * leadTimeSeconds;;
        double futureRobotX = robotX + velocityX * leadTimeSeconds;
        double futureRobotY = robotY + velocityY * leadTimeSeconds;

        double cosHeading = Math.cos(AngFuturo);
        double sinHeading = Math.sin(AngFuturo);
        double futurePivotX = futureRobotX
                + cosHeading * turretPivotOffsetX
                - sinHeading * turretPivotOffsetY;
        double futurePivotY = futureRobotY
                + sinHeading * turretPivotOffsetX
                + cosHeading * turretPivotOffsetY;

        double targetBearing = Math.atan2(targetY - futurePivotY, targetX - futurePivotX);
        return wrapRadians(targetBearing - AngFuturo - turretZeroOffsetRadians);
    }

    public static double wrapRadians(double angle) {
        requireFinite(angle);
        return Math.IEEEremainder(angle, TWO_PI);
    }

    private static void requireFinite(double... values) {
        for (double value : values) {
            if (Double.isNaN(value) || Double.isInfinite(value)) {
                throw new IllegalArgumentException("Turret aiming inputs must be finite.");
            }
        }
    }
}
