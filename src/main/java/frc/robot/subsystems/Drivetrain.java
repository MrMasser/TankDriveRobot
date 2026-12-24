package frc.robot.subsystems;

import static frc.robot.Constants.Drive.*;

import choreo.trajectory.DifferentialSample;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.RamseteController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.estimator.DifferentialDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelPositions;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelSpeeds;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.ADIS16470_IMU;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Drivetrain extends SubsystemBase {
  private final SparkMax leftMotor = new SparkMax(LEFT_CAN_ID, MotorType.kBrushless);
  private final SparkMax rightMotor = new SparkMax(RIGHT_CAN_ID, MotorType.kBrushless);
  private final RelativeEncoder leftEncoder = leftMotor.getEncoder();
  private final RelativeEncoder rightEncoder = rightMotor.getEncoder();
  private final DifferentialDrive differentialDrive = new DifferentialDrive(leftMotor::set, rightMotor::set);

  // Assumption: ADIS16470 plugged into the roboRIO MXP SPI port. Change class if hardware is ADIS16448.
  private final ADIS16470_IMU imu = new ADIS16470_IMU();
  private final DifferentialDriveKinematics kinematics = new DifferentialDriveKinematics(TRACK_WIDTH_METERS);
  private final DifferentialDrivePoseEstimator poseEstimator;
  private final Field2d field = new Field2d();

  private final RamseteController ramsete = new RamseteController(Constants.Auto.RAMSETE_B, Constants.Auto.RAMSETE_ZETA);
  private final SimpleMotorFeedforward feedforward =
      new SimpleMotorFeedforward(KS_VOLTS, KV_VOLT_SECONDS_PER_METER, KA_VOLT_SECONDS_SQUARED_PER_METER);
  private final PIDController leftVelocityController = new PIDController(WHEEL_VELOCITY_KP, 0, 0);
  private final PIDController rightVelocityController = new PIDController(WHEEL_VELOCITY_KP, 0, 0);

  public Drivetrain() {
    SparkMaxConfig leftConfig = new SparkMaxConfig();
    leftConfig.inverted(LEFT_INVERTED).idleMode(IdleMode.kBrake).smartCurrentLimit(CURRENT_LIMIT_AMPS);
    leftConfig.encoder.positionConversionFactor(METERS_PER_MOTOR_ROTATION)
        .velocityConversionFactor(METERS_PER_SECOND_PER_RPM);
    SparkMaxConfig rightConfig = new SparkMaxConfig();
    rightConfig.inverted(RIGHT_INVERTED).idleMode(IdleMode.kBrake).smartCurrentLimit(CURRENT_LIMIT_AMPS);
    rightConfig.encoder.positionConversionFactor(METERS_PER_MOTOR_ROTATION)
        .velocityConversionFactor(METERS_PER_SECOND_PER_RPM);
    leftMotor.configure(leftConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    rightMotor.configure(rightConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    leftEncoder.setPosition(0);
    rightEncoder.setPosition(0);
    poseEstimator = new DifferentialDrivePoseEstimator(
        kinematics, getHeading(), leftEncoder.getPosition(), rightEncoder.getPosition(), new Pose2d());
    SmartDashboard.putData("Field", field);
  }

  public void arcadeDrive(double forward, double rotation) {
    differentialDrive.arcadeDrive(forward, rotation, true);
  }

  public void driveRobotRelative(ChassisSpeeds speeds) {
    setWheelSpeeds(kinematics.toWheelSpeeds(speeds));
  }

  public void setWheelSpeeds(DifferentialDriveWheelSpeeds target) {
    var measured = getWheelSpeeds();
    double leftVolts = feedforward.calculate(target.leftMetersPerSecond)
        + leftVelocityController.calculate(measured.leftMetersPerSecond, target.leftMetersPerSecond);
    double rightVolts = feedforward.calculate(target.rightMetersPerSecond)
        + rightVelocityController.calculate(measured.rightMetersPerSecond, target.rightMetersPerSecond);
    tankDriveVolts(leftVolts, rightVolts);
  }

  public void followTrajectory(DifferentialSample sample) {
    ChassisSpeeds target = ramsete.calculate(
        getPose(), new Pose2d(sample.x, sample.y, Rotation2d.fromRadians(sample.heading)),
        (sample.vl + sample.vr) / 2.0, sample.omega);
    setWheelSpeeds(kinematics.toWheelSpeeds(target));
  }

  public void tankDriveVolts(double leftVolts, double rightVolts) {
    leftMotor.setVoltage(leftVolts);
    rightMotor.setVoltage(rightVolts);
    differentialDrive.feed();
  }

  public void stop() { tankDriveVolts(0, 0); }

  public Pose2d getPose() { return poseEstimator.getEstimatedPosition(); }
  public Rotation2d getHeading() { return Rotation2d.fromDegrees(-imu.getAngle()); }
  public DifferentialDriveKinematics getKinematics() { return kinematics; }
  public DifferentialDriveWheelSpeeds getWheelSpeeds() {
    return new DifferentialDriveWheelSpeeds(leftEncoder.getVelocity(), rightEncoder.getVelocity());
  }
  public DifferentialDriveWheelPositions getWheelPositions() {
    return new DifferentialDriveWheelPositions(leftEncoder.getPosition(), rightEncoder.getPosition());
  }

  public void resetPose(Pose2d pose) {
    poseEstimator.resetPosition(getHeading(), getWheelPositions(), pose);
  }

  public void zeroHeading() {
    imu.reset();
    resetPose(new Pose2d(getPose().getTranslation(), new Rotation2d()));
  }

  public void addVisionMeasurement(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
    poseEstimator.addVisionMeasurement(pose, timestampSeconds, stdDevs);
  }

  @Override
  public void periodic() {
    poseEstimator.update(getHeading(), getWheelPositions());
    field.setRobotPose(getPose());
    SmartDashboard.putNumber("Drive/LeftMeters", leftEncoder.getPosition());
    SmartDashboard.putNumber("Drive/RightMeters", rightEncoder.getPosition());
    SmartDashboard.putNumber("Drive/HeadingDeg", getHeading().getDegrees());
    SmartDashboard.putBoolean("Drive/IMUConnected", imu.isConnected());
    SmartDashboard.putString("Alliance/Raw", DriverStation.getAlliance().map(Enum::name).orElse("Unknown"));
  }
}
