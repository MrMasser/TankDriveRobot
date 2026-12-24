package frc.robot.subsystems;

import static frc.robot.Constants.Intake.*;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/** Kraken X60 velocity loop. Phoenix uses rotor rotations per second. */
public final class IntakeRoller extends SubsystemBase {
  private final TalonFX motor = new TalonFX(ROLLER_ID);
  private final VelocityVoltage request = new VelocityVoltage(0);
  private final boolean configured;

  public IntakeRoller() {
    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted = ROLLER_CLOCKWISE_POSITIVE
        ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.StatorCurrentLimit = 35;
    config.Slot0.kV = ROLLER_KV;
    config.Slot0.kP = ROLLER_KP;
    configured = motor.getConfigurator().apply(config).isOK();
    SmartDashboard.putBoolean("Intake/RollerConfigured", configured);
  }

  public Command spin(double rpm) {
    return runEnd(() -> {
      if (!configured || !motor.setControl(request.withVelocity(rpm / 60.0)).isOK()) stop();
    }, this::stop);
  }

  public Command autoRun(double rpm) {
    return spin(rpm).onlyWhile(DriverStation::isAutonomousEnabled).withTimeout(AUTO_ROLLER_SECONDS);
  }

  public void stop() { motor.stopMotor(); }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Intake/RollerRPM", motor.getVelocity().getValueAsDouble() * 60);
  }
}
