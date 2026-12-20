package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.Swerve;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.StructPublisher;
import java.util.function.DoubleSupplier;

public class Drivetrain extends SubsystemBase {
  private static final double T = Swerve.HALF_TRACK_M;

  private final SwerveModule[] modules = new SwerveModule[4];
  // Order MUST match MODULE_IDS: FL, FR, BL, BR  (+x forward, +y left)
  private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(
      new Translation2d(+T, +T), new Translation2d(+T, -T),
      new Translation2d(-T, +T), new Translation2d(-T, -T));

  private final Pigeon2 gyro = new Pigeon2(Swerve.GYRO_ID);
  private final SwerveDrivePoseEstimator poseEstimator;

  private final Field2d field = new Field2d();
  private final StructArrayPublisher<SwerveModuleState> statesPub =
      NetworkTableInstance.getDefault()
          .getStructArrayTopic("SwerveStates", SwerveModuleState.struct).publish();
  private final StructPublisher<Pose2d> posePub =
    NetworkTableInstance.getDefault().getStructTopic("RobotPose", Pose2d.struct).publish();
  private final StructPublisher<Rotation2d> rotationPub =
      NetworkTableInstance.getDefault().getStructTopic("RobotRotation", Rotation2d.struct).publish();
  private final StructArrayPublisher<SwerveModuleState> targetsPub =
      NetworkTableInstance.getDefault()
          .getStructArrayTopic("SwerveTargets", SwerveModuleState.struct).publish();

  private double simYawDeg = 0;

  public Drivetrain() {
    for (int i = 0; i < 4; i++) {
      modules[i] = new SwerveModule(Swerve.MODULE_IDS[i][0], Swerve.MODULE_IDS[i][1]);
    }
    poseEstimator = new SwerveDrivePoseEstimator(
        kinematics, gyro.getRotation2d(), getModulePositions(), new Pose2d());
    SmartDashboard.putData("Field", field);
  }

  public void drive(ChassisSpeeds robotRelative) {
    var speeds = ChassisSpeeds.discretize(robotRelative, 0.02);
    var states = kinematics.toSwerveModuleStates(speeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(states, Swerve.MAX_SPEED_MPS);
    targetsPub.set(states);   // <-- add this line
    for (int i = 0; i < 4; i++) {
      modules[i].setDesiredState(states[i]);
    }
    SwerveDriveKinematics.desaturateWheelSpeeds(
    states, Swerve.MAX_SPEED_MPS * speedScale.getAsDouble());
  }

  /** Field-relative drive: +x is away from the driver station. */
  public void driveFieldRelative(ChassisSpeeds fieldRelative) {
    drive(ChassisSpeeds.fromFieldRelativeSpeeds(fieldRelative, getPose().getRotation()));
  }

  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  public void resetPose(Pose2d pose) {
    poseEstimator.resetPosition(gyro.getRotation2d(), getModulePositions(), pose);
  }

  /** Makes the robot's current facing the new "forward". */
  public void zeroHeading() {
    resetPose(new Pose2d(getPose().getTranslation(), new edu.wpi.first.math.geometry.Rotation2d()));
  }

  public SwerveModulePosition[] getModulePositions() {
    var p = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) p[i] = modules[i].getPosition();
    return p;
  }

  public SwerveModuleState[] getModuleStates() {
    var s = new SwerveModuleState[4];
    for (int i = 0; i < 4; i++) s[i] = modules[i].getState();
    return s;
  }

  @Override
  public void periodic() {
    poseEstimator.update(gyro.getRotation2d(), getModulePositions());
    field.setRobotPose(getPose());
    statesPub.set(getModuleStates());
    posePub.set(getPose());                       // <-- add
    rotationPub.set(getPose().getRotation());     // <-- add
  }

  @Override
  public void simulationPeriodic() {
    for (var m : modules) m.simulationPeriodic();
    // fake gyro: integrate the rotation speed the modules are actually producing
    double omega = kinematics.toChassisSpeeds(getModuleStates()).omegaRadiansPerSecond;
    simYawDeg += Math.toDegrees(omega) * 0.02;
    gyro.getSimState().setRawYaw(simYawDeg);
  }
  private DoubleSupplier speedScale = () -> 1.0;

  public void setSpeedScale(DoubleSupplier scale) {
    speedScale = scale;
  }
}