package frc.robot.subsystems;

import static frc.robot.Constants.Intake.*;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/** Kraken X44. The integrated sensor cannot establish the arm's absolute angle at boot. */
public final class IntakePivot extends SubsystemBase {
  private final TalonFX motor = new TalonFX(PIVOT_ID);
  private final MotionMagicVoltage request = new MotionMagicVoltage(0);
  private final boolean configured;
  private boolean referenced;
  private boolean holding;

  public IntakePivot() {
    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.MotorOutput.Inverted = PIVOT_CLOCKWISE_POSITIVE
        ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.StatorCurrentLimit = 25;
    config.Voltage.PeakForwardVoltage = 3;
    config.Voltage.PeakReverseVoltage = -3;
    config.MotionMagic.MotionMagicCruiseVelocity = CRUISE_RPS;
    config.MotionMagic.MotionMagicAcceleration = ACCEL_RPS2;
    config.Slot0.kP = PIVOT_KP;
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = 0;
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = TRAVEL_LIMIT_ROTATIONS;
    configured = STOW_ROTATIONS >= 0 && STOW_ROTATIONS < DEPLOY_ROTATIONS
        && DEPLOY_ROTATIONS <= TRAVEL_LIMIT_ROTATIONS && motor.getConfigurator().apply(config).isOK();
    SmartDashboard.putBoolean("Intake/PivotConfigured", configured);
  }

  public Command referenceAtStow() {
    return runOnce(() -> {
      if (!DriverStation.isDisabled()) return;
      stop();
      referenced = configured && motor.setPosition(0).isOK();
    }).ignoringDisable(true);
  }

  private Command move(double rotations) {
    return runOnce(() -> {
      if (!referenced) {
        DriverStation.reportWarning("Intake pivot needs disabled stow calibration", false);
        return;
      }
      request.withPosition(rotations);
      holding = true;
    });
  }

  public Command deploy() { return move(DEPLOY_ROTATIONS); }
  public Command stow() { return move(STOW_ROTATIONS); }

  public void stop() {
    holding = false;
    motor.stopMotor();
  }

  @Override
  public void periodic() {
    var position = motor.getPosition();
    if (motor.hasResetOccurred() || !position.getStatus().isOK()) referenced = false;
    if (holding && (!referenced || !DriverStation.isEnabled() || DriverStation.isTest())) stop();
    if (holding && !motor.setControl(request).isOK()) {
      referenced = false;
      stop();
    }
    SmartDashboard.putBoolean("Intake/Referenced", referenced);
    SmartDashboard.putNumber("Intake/PivotRotations", position.getValueAsDouble());
    SmartDashboard.putBoolean("Intake/Holding", holding);
  }
}
