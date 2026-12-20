package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.Elevator.Setpoint;

public final class ElevatorCommands {
  private ElevatorCommands() {}

  /** Moves to a setpoint and finishes when there (or after a timeout). */
  public static Command goTo(Elevator elevator, Setpoint setpoint) {
    return Commands.runOnce(() -> elevator.setHeight(setpoint.meters), elevator)
        .andThen(Commands.waitUntil(elevator::atTarget))
        .withTimeout(ElevatorConstants.MOVE_TIMEOUT_S)
        .withName("Elevator " + setpoint.name());
  }

  /** Default command: keeps re-sending the current target so the elevator holds its height. */
  public static Command hold(Elevator elevator) {
    return Commands.run(() -> elevator.setHeight(elevator.getTarget()), elevator)
        .withName("Elevator Hold");
  }
}