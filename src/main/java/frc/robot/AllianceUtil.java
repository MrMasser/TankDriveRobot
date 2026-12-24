package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public final class AllianceUtil {
  private static final AprilTagFieldLayout FIELD =
      AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);
  private AllianceUtil() {}

  public static DriverStation.Alliance getAllianceOrBlue() {
    var alliance = DriverStation.getAlliance();
    SmartDashboard.putString("Alliance/Status", alliance.map(Enum::name).orElse("Unknown (using blue)"));
    return alliance.orElse(DriverStation.Alliance.Blue);
  }

  /** Input poses use the WPILib blue-origin coordinate system. */
  public static Pose2d forAlliance(Pose2d bluePose) {
    if (getAllianceOrBlue() != DriverStation.Alliance.Red) return bluePose;
    return new Pose2d(
        FIELD.getFieldLength() - bluePose.getX(),
        bluePose.getY(),
        bluePose.getRotation().plus(Rotation2d.kPi));
  }
}
