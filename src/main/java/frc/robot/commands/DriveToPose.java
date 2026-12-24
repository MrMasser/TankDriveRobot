package frc.robot.commands;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.Drivetrain;
import java.util.function.Supplier;

public class DriveToPose extends Command {
  private final Drivetrain drivetrain;
  private final Supplier<Pose2d> targetSupplier;
  private final PIDController distanceController = new PIDController(1.8, 0, 0);
  private final ProfiledPIDController headingController = new ProfiledPIDController(
      4.0, 0, 0, new TrapezoidProfile.Constraints(4.0, 8.0));

  public DriveToPose(Drivetrain drivetrain, Supplier<Pose2d> targetSupplier) {
    this.drivetrain = drivetrain;
    this.targetSupplier = targetSupplier;
    headingController.enableContinuousInput(-Math.PI, Math.PI);
    addRequirements(drivetrain);
  }

  @Override
  public void execute() {
    Pose2d current = drivetrain.getPose();
    Pose2d target = targetSupplier.get();
    var delta = target.getTranslation().minus(current.getTranslation());
    double distance = delta.getNorm();
    double travelHeading = Math.atan2(delta.getY(), delta.getX());
    double forward = distanceController.calculate(0, distance);
    double turnGoal = distance > 0.20 ? travelHeading : target.getRotation().getRadians();
    double omega = headingController.calculate(current.getRotation().getRadians(), turnGoal);
    drivetrain.driveRobotRelative(new edu.wpi.first.math.kinematics.ChassisSpeeds(forward, 0, omega));
  }

  @Override
  public boolean isFinished() {
    Pose2d error = targetSupplier.get().relativeTo(drivetrain.getPose());
    return error.getTranslation().getNorm() < Constants.Auto.DRIVE_TO_POSE_XY_TOLERANCE_METERS
        && Math.abs(error.getRotation().getDegrees()) < Constants.Auto.DRIVE_TO_POSE_HEADING_TOLERANCE_DEGREES;
  }

  @Override
  public void end(boolean interrupted) { drivetrain.stop(); }
}
