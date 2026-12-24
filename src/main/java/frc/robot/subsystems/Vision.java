package frc.robot.subsystems;

import static frc.robot.Constants.Vision.*;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.Optional;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;

public class Vision extends SubsystemBase {
  private final Drivetrain drivetrain;
  private final PhotonCamera camera = new PhotonCamera(CAMERA_NAME);
  private final AprilTagFieldLayout fieldLayout;
  private final PhotonPoseEstimator poseEstimator;

  public Vision(Drivetrain drivetrain) {
    this.drivetrain = drivetrain;
    fieldLayout = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);
    poseEstimator = new PhotonPoseEstimator(
        fieldLayout, PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR, ROBOT_TO_CAMERA);
    poseEstimator.setMultiTagFallbackStrategy(PoseStrategy.LOWEST_AMBIGUITY);
  }

  public AprilTagFieldLayout getFieldLayout() { return fieldLayout; }

  public Optional<Pose2d> getTagPose(int id) {
    return fieldLayout.getTagPose(id).map(pose3d -> pose3d.toPose2d());
  }

  @Override
  public void periodic() {
    SmartDashboard.putBoolean("Vision/CameraConnected", camera.isConnected());
    for (var result : camera.getAllUnreadResults()) {
      Optional<EstimatedRobotPose> estimate = poseEstimator.update(result);
      if (estimate.isEmpty() || result.getTargets().isEmpty()) continue;

      var targets = result.getTargets();
      double averageDistance = targets.stream()
          .mapToDouble(t -> t.getBestCameraToTarget().getTranslation().getNorm())
          .average().orElse(Double.POSITIVE_INFINITY);
      boolean ambiguityOk = targets.size() > 1
          || targets.get(0).getPoseAmbiguity() < 0
          || targets.get(0).getPoseAmbiguity() <= MAX_AMBIGUITY;
      if (!ambiguityOk || averageDistance > MAX_TAG_DISTANCE_METERS) continue;

      Matrix<N3, N1> stdDevs = targets.size() > 1 ? MULTI_TAG_STD_DEVS : SINGLE_TAG_STD_DEVS;
      double scale = Math.max(1.0, averageDistance * averageDistance / 4.0);
      stdDevs = VecBuilder.fill(stdDevs.get(0, 0) * scale, stdDevs.get(1, 0) * scale, stdDevs.get(2, 0) * scale);
      var est = estimate.get();
      drivetrain.addVisionMeasurement(est.estimatedPose.toPose2d(), est.timestampSeconds, stdDevs);
      SmartDashboard.putNumber("Vision/TagCount", targets.size());
      SmartDashboard.putNumber("Vision/AverageDistanceMeters", averageDistance);
    }
  }
}
