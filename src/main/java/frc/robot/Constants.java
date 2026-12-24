package frc.robot;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;

public final class Constants {
  private Constants() {}

  public static final class Drive {
    public static final int LEFT_CAN_ID = 1;
    public static final int RIGHT_CAN_ID = 2;
    public static final boolean LEFT_INVERTED = false;
    public static final boolean RIGHT_INVERTED = true;

    // Starting estimate for a common AndyMark Toughbox Mini setup. Count motor turns per wheel turn.
    public static final double GEAR_RATIO = 10.71;
    public static final double WHEEL_DIAMETER_METERS = Units.inchesToMeters(6.0);
    public static final double TRACK_WIDTH_METERS = Units.inchesToMeters(24.0);
    public static final double METERS_PER_MOTOR_ROTATION =
        Math.PI * WHEEL_DIAMETER_METERS / GEAR_RATIO;
    public static final double METERS_PER_SECOND_PER_RPM = METERS_PER_MOTOR_ROTATION / 60.0;

    public static final int CURRENT_LIMIT_AMPS = 50;
    public static final double MAX_SPEED_METERS_PER_SECOND = 3.0;
    public static final double MAX_ANGULAR_SPEED_RADIANS_PER_SECOND = 5.0;
    public static final double ARCADE_DEADBAND = 0.08;
    public static final double TELEOP_SLEW_RATE = 3.0;

    // Characterize these with WPILib SysId before accurate path following.
    public static final double KS_VOLTS = 0.20;
    public static final double KV_VOLT_SECONDS_PER_METER = 2.4;
    public static final double KA_VOLT_SECONDS_SQUARED_PER_METER = 0.30;
    public static final double WHEEL_VELOCITY_KP = 2.0;
  }

  public static final class Operator {
    public static final int DRIVER_PORT = 0;
    public static final int OPERATOR_PORT = 1;
  }

  public static final class Intake {
    public static final int PIVOT_ID = 3, ROLLER_ID = 4;
    public static final boolean PIVOT_CLOCKWISE_POSITIVE = false;
    public static final boolean ROLLER_CLOCKWISE_POSITIVE = false;

    // Commissioning values only. Zero is a repeatable physical reference near stow.
    public static final double STOW_ROTATIONS = 0.0;
    public static final double DEPLOY_ROTATIONS = 1.0;
    public static final double INTAKE_RPM = 1200;
    public static final double EJECT_RPM = -900;

    public static final double TRAVEL_LIMIT_ROTATIONS = 1.1;
    public static final double CRUISE_RPS = 0.6, ACCEL_RPS2 = 1.2;
    public static final double PIVOT_KP = 8.0;
    public static final double ROLLER_KV = 0.12, ROLLER_KP = 0.15;
    public static final double AUTO_ROLLER_SECONDS = 2.0;
  }

  public static final class Vision {
    public static final String CAMERA_NAME = "OV9281";
    // Robot center -> camera. Measure and replace all six values.
    public static final Transform3d ROBOT_TO_CAMERA =
        new Transform3d(
            new Translation3d(Units.inchesToMeters(10), 0, Units.inchesToMeters(18)),
            new Rotation3d(0, Units.degreesToRadians(-15), 0));
    public static final Matrix<N3, N1> SINGLE_TAG_STD_DEVS = VecBuilder.fill(0.9, 0.9, 1.8);
    public static final Matrix<N3, N1> MULTI_TAG_STD_DEVS = VecBuilder.fill(0.35, 0.35, 0.7);
    public static final double MAX_AMBIGUITY = 0.25;
    public static final double MAX_TAG_DISTANCE_METERS = 6.0;
  }

  public static final class Auto {
    public static final double RAMSETE_B = 2.0;
    public static final double RAMSETE_ZETA = 0.7;
    public static final double DRIVE_TO_POSE_XY_TOLERANCE_METERS = 0.08;
    public static final double DRIVE_TO_POSE_HEADING_TOLERANCE_DEGREES = 4.0;

    // Example blue-origin target poses. Replace/add poses for your game task.
    public static final Pose2d EXAMPLE_TARGET_BLUE =
        new Pose2d(2.0, 2.0, Rotation2d.fromDegrees(0));
  }
}
