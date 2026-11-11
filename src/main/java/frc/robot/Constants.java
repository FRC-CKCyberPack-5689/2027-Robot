package frc.robot;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Translation2d;

public final class Constants {
    public static class DriveConstants {
        public static final double WHEEL_RADIUS = 0.0508;

        public static final double MAX_SPEED = 3.0; // 3 meters per second
        public static final double MAX_ANGULAR_VELOCITY = Math.PI;
        public static final double MAX_ANGULAR_ACCELERATION = 2 * Math.PI;

        public static final int ENCODER_RESOLUTION = 4096;

        public static final double DRIVE_FEED_STATIC_GAIN = 1;
        public static final double DRIVE_FEED_VELOCITY_GAIN = 3;
        public static final double STEER_FEED_STATIC_GAIN = 1;
        public static final double STEER_FEED_VELOCITY_GAIN = 0.5;

        public static final Translation2d FRONT_LEFT_WHEEL_LOCATION = new Translation2d(0.381, 0.381);
        public static final Translation2d FRONT_RIGHT_WHEEL_LOCATION = new Translation2d(0.381, -0.381);
        public static final Translation2d BACK_LEFT_WHEEL_LOCATION = new Translation2d(-0.381, 0.381);
        public static final Translation2d BACK_RIGHT_WHEEL_LOCATION = new Translation2d(-0.381, -0.381);
    }

    public static class FieldConstants {
        public static final int DRIVER_CONTROLLER_PORT = 0;

        // Slew rate limiters to make joystick inputs more gentle; 1/3 sec from 0 to 1.
        public static final SlewRateLimiter SPEED_X_LIMITER = new SlewRateLimiter(3);
        public static final SlewRateLimiter SPEED_Y_LIMITER = new SlewRateLimiter(3);
        public static final SlewRateLimiter ROTATION = new SlewRateLimiter(3);

        // Deadbanding to prevent joystick drift
        public static final double DEADBAND = 0.03;
    }
}
