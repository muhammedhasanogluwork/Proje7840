package frc.robot.autos;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.ScoreSequence;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.Elevator.Setpoint;

public final class Autos {
  // Placeholder blue-side poses in meters. Replace them with real field positions.
  private static final Pose2d START = new Pose2d(1.0, 2.0, Rotation2d.fromDegrees(0));
  private static final Pose2d SCORE_POSE = new Pose2d(2.5, 2.0, Rotation2d.fromDegrees(0));
  private static final Pose2d LEAVE_POSE = new Pose2d(3.5, 3.5, Rotation2d.fromDegrees(0));

  private static final double DRIVE_TIMEOUT_S = 5.0;
  private static final double SCORE_TIMEOUT_S = 8.0;

  private Autos() {}

  public static Command doNothing() {
    return Commands.none().withName("Do Nothing");
  }

  /** Drive out of the starting area. */
  public static Command leave(Drivetrain drivetrain) {
    return Commands.sequence(
            Commands.runOnce(() -> drivetrain.resetPose(START), drivetrain),
            DriveCommands.driveToPose(drivetrain, LEAVE_POSE).withTimeout(DRIVE_TIMEOUT_S))
        .withName("Auto Leave");
  }

  /** Score one piece, then drive out of the starting area. */
  public static Command scoreOne(Drivetrain drivetrain, Elevator elevator) {
    return Commands.sequence(
            Commands.runOnce(() -> drivetrain.resetPose(START), drivetrain),
            ScoreSequence.score(drivetrain, elevator, SCORE_POSE, Setpoint.HIGH)
                .withTimeout(SCORE_TIMEOUT_S),
            DriveCommands.driveToPose(drivetrain, LEAVE_POSE).withTimeout(DRIVE_TIMEOUT_S))
        .withName("Auto Score One");
  }
}