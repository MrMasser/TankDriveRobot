package frc.robot;

import choreo.auto.AutoChooser;
import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.DriveToPose;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Vision;

public class RobotContainer {
  private final Drivetrain drivetrain = new Drivetrain();
  private final Vision vision = new Vision(drivetrain);
  private final CommandXboxController controller = new CommandXboxController(Constants.Operator.DRIVER_PORT);
  private final SlewRateLimiter forwardLimiter = new SlewRateLimiter(Constants.Drive.TELEOP_SLEW_RATE);
  private final SlewRateLimiter turnLimiter = new SlewRateLimiter(Constants.Drive.TELEOP_SLEW_RATE);
  private final AutoFactory autoFactory = new AutoFactory(
      drivetrain::getPose, drivetrain::resetPose, drivetrain::followTrajectory,
      true, drivetrain);
  private final AutoChooser autoChooser = new AutoChooser();

  public RobotContainer() {
    configureBindings();
    drivetrain.setDefaultCommand(drivetrain.run(() -> {
      double forward = -MathUtil.applyDeadband(controller.getLeftY(), Constants.Drive.ARCADE_DEADBAND);
      double turn = -MathUtil.applyDeadband(controller.getRightX(), Constants.Drive.ARCADE_DEADBAND);
      drivetrain.arcadeDrive(forwardLimiter.calculate(forward), turnLimiter.calculate(turn));
    }));

    autoChooser.addRoutine("Example Choreo Path", this::exampleRoutine);
    SmartDashboard.putData("Autonomous", autoChooser);
  }

  private void configureBindings() {
    controller.back().onTrue(Commands.runOnce(drivetrain::zeroHeading, drivetrain).ignoringDisable(true));
    controller.a().whileTrue(new DriveToPose(
        drivetrain, () -> AllianceUtil.forAlliance(Constants.Auto.EXAMPLE_TARGET_BLUE)));
    controller.b().whileTrue(new DriveToPose(
        drivetrain, () -> vision.getTagPose(1).orElse(drivetrain.getPose())));
  }

  private AutoRoutine exampleRoutine() {
    AutoRoutine routine = autoFactory.newRoutine("Example Choreo Path");
    AutoTrajectory trajectory = routine.trajectory("ExamplePath");
    routine.active().onTrue(trajectory.resetOdometry().andThen(trajectory.cmd()));
    return routine;
  }

  public Command getAutonomousCommand() { return autoChooser.selectedCommand(); }
  public Drivetrain getDrivetrain() { return drivetrain; }
}
