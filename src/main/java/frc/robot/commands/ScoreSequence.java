package frc.robot.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.Elevator.Setpoint;

public final class ScoreSequence {
  /** Start raising the elevator once the robot is this close to the scoring pose. */
  private static final double RAISE_DISTANCE_M = 1.0;
  private static final double SCORE_TIME_S = 0.4;   // placeholder for a real end effector

  private ScoreSequence() {}

  public static Command score(
      Drivetrain drivetrain, Elevator elevator, Pose2d scorePose, Setpoint height) {

    Command align = DriveCommands.driveToPose(drivetrain, scorePose);

    Command raiseWhenClose =
        Commands.waitUntil(
                () ->
                    drivetrain.getPose().getTranslation().getDistance(scorePose.getTranslation())
                        < RAISE_DISTANCE_M)
            .andThen(ElevatorCommands.goTo(elevator, height));

    // TODO: replace with the real end effector subsystem command
    Command release =
        Commands.runOnce(() -> System.out.println("SCORE at " + height.name()))
            .andThen(Commands.waitSeconds(SCORE_TIME_S));

    return Commands.sequence(
            Commands.parallel(align, raiseWhenClose),
            release,
            ElevatorCommands.goTo(elevator, Setpoint.STOW))
        // if the driver cancels midway, still bring the elevator down
        .finallyDo(
            interrupted -> {
              if (interrupted) {
                elevator.setHeight(Setpoint.STOW.meters);
              }
            })
        .withName("ScoreSequence");
  }
}