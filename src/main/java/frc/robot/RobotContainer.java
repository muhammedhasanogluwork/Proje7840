package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.ElevatorCommands;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.Elevator.Setpoint;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.commands.ScoreSequence;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.autos.Autos;

public class RobotContainer {
  private final Drivetrain drivetrain = new Drivetrain();
  private final SendableChooser<Command> autoChooser = new SendableChooser<>();
  private final Elevator elevator = new Elevator();
  private final CommandXboxController driver =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  public RobotContainer() {
    autoChooser.setDefaultOption("Do Nothing", Autos.doNothing());
    autoChooser.addOption("Leave", Autos.leave(drivetrain));
    autoChooser.addOption("Score One", Autos.scoreOne(drivetrain, elevator));
    SmartDashboard.putData("Auto Chooser", autoChooser);
    configureBindings();
  }

  private void configureBindings() {
    drivetrain.setSpeedScale(elevator::getDriveSpeedScale);

    drivetrain.setDefaultCommand(
        DriveCommands.joystickDrive(
            drivetrain,
            () -> -driver.getLeftY(),
            () -> -driver.getLeftX(),
            () -> -driver.getRightX()));

    elevator.setDefaultCommand(ElevatorCommands.hold(elevator));

    driver.start().onTrue(Commands.runOnce(drivetrain::zeroHeading));

    driver.a().onTrue(ElevatorCommands.goTo(elevator, Setpoint.STOW));
    driver.b().onTrue(ElevatorCommands.goTo(elevator, Setpoint.LOW));
    driver.x().onTrue(ElevatorCommands.goTo(elevator, Setpoint.MID));
    driver.y().onTrue(ElevatorCommands.goTo(elevator, Setpoint.HIGH));
    driver.rightBumper().whileTrue(
    ScoreSequence.score(
        drivetrain, elevator, new Pose2d(2.0, 2.0, Rotation2d.fromDegrees(0)), Setpoint.HIGH));
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }
}