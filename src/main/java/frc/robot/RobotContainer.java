package frc.robot;

import choreo.auto.AutoChooser;
import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.IntakePivot;
import frc.robot.subsystems.IntakeRoller;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.DriveToPose;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Vision;

public class RobotContainer {
  private final Drivetrain drivetrain = new Drivetrain();
  private final IntakePivot pivot = new IntakePivot();
  private final IntakeRoller roller = new IntakeRoller();
  private final CommandXboxController operator =
      new CommandXboxController(Constants.Operator.OPERATOR_PORT);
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

    autoFactory.bind("DeployIntake", pivot.deploy())
        .bind("StowIntake", pivot.stow())
        .bind("IntakeIn", roller.autoRun(Constants.Intake.INTAKE_RPM))
        .bind("IntakeOut", roller.autoRun(Constants.Intake.EJECT_RPM))
        .bind("StopRoller", roller.runOnce(roller::stop));
    autoChooser.addRoutine("Example Choreo Path", this::exampleRoutine);
    SmartDashboard.putData("Autonomous", autoChooser);
  }

  private void configureBindings() {
    Trigger connected = new Trigger(() -> DriverStation.isJoystickConnected(Constants.Operator.OPERATOR_PORT));
    Trigger manual = connected.and(DriverStation::isTeleopEnabled);
    Trigger down = operator.a(), up = operator.y();
    Trigger in = operator.rightBumper(), out = operator.leftBumper();
    manual.and(down).and(up.negate()).onTrue(pivot.deploy());
    manual.and(up).and(down.negate()).onTrue(pivot.stow());
    manual.and(in).and(out.negate()).whileTrue(roller.spin(Constants.Intake.INTAKE_RPM));
    manual.and(out).and(in.negate()).whileTrue(roller.spin(Constants.Intake.EJECT_RPM));
    connected.and(DriverStation::isDisabled).and(operator.back()).and(operator.start())
        .debounce(1.0).onTrue(pivot.referenceAtStow());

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
  public void stopIntake() {
    pivot.stop();
    roller.stop();
  }
  public Drivetrain getDrivetrain() { return drivetrain; }
}
