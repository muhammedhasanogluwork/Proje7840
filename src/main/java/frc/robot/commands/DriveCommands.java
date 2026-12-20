package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.Swerve;
import frc.robot.subsystems.Drivetrain;
import java.util.function.DoubleSupplier;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;

public final class DriveCommands {
  private static final double DEADBAND = 0.1;

  private DriveCommands() {}

  /** Deadband, then square the input (keeping its sign) for finer control at low speeds. */
  private static double shape(double value) {
    double v = MathUtil.applyDeadband(value, DEADBAND);
    return Math.copySign(v * v, v);
  }

  public static Command joystickDrive(
      Drivetrain drivetrain,
      DoubleSupplier forward,
      DoubleSupplier left,
      DoubleSupplier rotateCCW) {
    return Commands.run(
        () -> {
          double vx = shape(forward.getAsDouble()) * Swerve.MAX_SPEED_MPS;
          double vy = shape(left.getAsDouble()) * Swerve.MAX_SPEED_MPS;
          double omega = shape(rotateCCW.getAsDouble()) * Swerve.MAX_ANGULAR_RAD_PER_SEC;
          drivetrain.driveFieldRelative(new ChassisSpeeds(vx, vy, omega));
        },
        drivetrain);
  }
    /** Drives to a field pose with profiled PID on x, y and heading. Ends when at the goal. */
  public static Command driveToPose(Drivetrain drivetrain, Pose2d target) {
    var xCtrl = new ProfiledPIDController(3.0, 0, 0, new TrapezoidProfile.Constraints(3.0, 3.0));
    var yCtrl = new ProfiledPIDController(3.0, 0, 0, new TrapezoidProfile.Constraints(3.0, 3.0));
    var thetaCtrl = new ProfiledPIDController(
        4.0, 0, 0, new TrapezoidProfile.Constraints(2 * Math.PI, 4 * Math.PI));
    thetaCtrl.enableContinuousInput(-Math.PI, Math.PI);
    xCtrl.setTolerance(0.03);
    yCtrl.setTolerance(0.03);
    thetaCtrl.setTolerance(Math.toRadians(2));

    return Commands.runOnce(
            () -> {
              var p = drivetrain.getPose();
              xCtrl.reset(p.getX());
              yCtrl.reset(p.getY());
              thetaCtrl.reset(p.getRotation().getRadians());
            },
            drivetrain)
        .andThen(
            Commands.run(
                    () -> {
                      var p = drivetrain.getPose();
                      double vx = xCtrl.calculate(p.getX(), target.getX())
                          + xCtrl.getSetpoint().velocity;
                      double vy = yCtrl.calculate(p.getY(), target.getY())
                          + yCtrl.getSetpoint().velocity;
                      double omega = thetaCtrl.calculate(
                              p.getRotation().getRadians(), target.getRotation().getRadians())
                          + thetaCtrl.getSetpoint().velocity;
                      drivetrain.driveFieldRelative(new ChassisSpeeds(vx, vy, omega));
                    },
                    drivetrain)
                .until(() -> xCtrl.atGoal() && yCtrl.atGoal() && thetaCtrl.atGoal()))
        .finallyDo(() -> drivetrain.drive(new ChassisSpeeds()))
        .withName("DriveToPose");
  }
}