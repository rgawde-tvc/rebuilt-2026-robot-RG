package frc.robot;

import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.apriltag.AprilTagFields;

public final class Constants {
    public static final class Toggles {
        public static final boolean DRIVEBASE_ENABLED = true;
        public static final boolean INTAKE_ENABLED    = true;
        public static final boolean SPINDEXER_ENABLED = true;
        public static final boolean FEEDER_ENABLED    = true;
        public static final boolean TURRET_ENABLED    = true;
        public static final boolean SHOOTER_ENABLED   = true;
        public static final boolean HOOD_ENABLED      = true;
        public static final boolean USE_ODOMETRY      = true; 
        public static final boolean USE_VISION        = true; 
    }

    public static final class Intake {
        public static final int PIVOT_ID = 9; public static final int ROLLER_ID = 10;
        public static final double RETRACTED_ANGLE_DEG = 0.0; public static final double DEPLOYED_ANGLE_DEG = 115.0;
        public static final double DEPLOY_GEAR_RATIO = 103.5; public static final double ROLLER_GEAR_RATIO = 4.0 / 3.0;
    }

    public static final class Spindexer {
        public static final int MOTOR_ID = 11; public static final double GEAR_RATIO = 3.0;
    }

    public static final class Launcher {
        public static final int FEEDER_ID = 12; public static final double FEEDER_GEAR_RATIO = 3.0;
        public static final int HOOD_ID = 13; public static final double HOOD_MIN_ANGLE_DEG = 17.15; public static final double HOOD_MAX_ANGLE_DEG = 90.0; public static final double HOOD_PULLEY_RATIO = 48.0 / 18.0;
        public static final int RIGHT_SHOOTER_ID = 14; public static final int LEFT_SHOOTER_ID = 15;
        public static final int TURRET_ID = 16; public static final double ENCODER_RATIO = 85.0 / 10.0;
        public static final double TURRET_X_OFFSET_METERS = Units.inchesToMeters(-4.500); public static final double TURRET_Y_OFFSET_METERS = Units.inchesToMeters(-4.216739);
    }

    public static final class Vision {
        public static final AprilTagFields APRIL_TAG_FIELD = AprilTagFields.k2026RebuiltWelded;
        public static final double MAX_AMBIGUITY = 0.2;
        
        private static final double TRIPLE_CAMERAS_HEIGHT = Units.inchesToMeters(20.5);

        public static final Transform3d INTAKE_CAMERA_TRANSFORM =
                new Transform3d(
                        new Translation3d(Units.inchesToMeters(-0.483014), Units.inchesToMeters(-10.733014), TRIPLE_CAMERAS_HEIGHT),
                        new Rotation3d(0.0, 0.0, Math.toRadians(45)));

        public static final Transform3d RIGHT_CAMERA_TRANSFORM =
                new Transform3d(
                        new Translation3d(Units.inchesToMeters(-1.121457), Units.inchesToMeters(-13.115717), TRIPLE_CAMERAS_HEIGHT),
                        new Rotation3d(0.0, 0.0, Math.toRadians(45 - 120)));

        public static final Transform3d BACK_CAMERA_TRANSFORM =
                new Transform3d(
                        new Translation3d(Units.inchesToMeters(-2.865717), Units.inchesToMeters(-11.371457), TRIPLE_CAMERAS_HEIGHT),
                        new Rotation3d(0.0, 0.0, Math.toRadians(45 + 120)));
    }
}