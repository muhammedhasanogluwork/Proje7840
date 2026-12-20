package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class SwerveModule {
  // --- placeholder module constants (move these to Constants.java later) ---
  private static final double DRIVE_RATIO = 6.75;
  private static final double STEER_RATIO = 150.0 / 7.0;
  private static final double WHEEL_CIRC_M = 2 * Math.PI * Units.inchesToMeters(2.0);

  private final TalonFX drive, steer;
  private final VelocityVoltage driveReq = new VelocityVoltage(0);
  private final PositionVoltage steerReq = new PositionVoltage(0);

  private final DCMotorSim driveSim = new DCMotorSim(
      LinearSystemId.createDCMotorSystem(DCMotor.getKrakenX60(1), 0.025, DRIVE_RATIO),
      DCMotor.getKrakenX60(1));
  private final DCMotorSim steerSim = new DCMotorSim(
      LinearSystemId.createDCMotorSystem(DCMotor.getKrakenX60(1), 0.004, STEER_RATIO),
      DCMotor.getKrakenX60(1));

  public SwerveModule(int driveId, int steerId) {
    drive = new TalonFX(driveId);
    steer = new TalonFX(steerId);

    var d = new TalonFXConfiguration();
    d.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    d.Feedback.SensorToMechanismRatio = DRIVE_RATIO;   // units: wheel rotations
    d.Slot0.kV = 0.8;   // ~12 V / free wheel speed in rps; tune in sim
    d.Slot0.kP = 0.1;
    d.CurrentLimits.StatorCurrentLimit = 80;
    d.CurrentLimits.StatorCurrentLimitEnable = true;
    drive.getConfigurator().apply(d);

    var s = new TalonFXConfiguration();
    s.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    s.Feedback.SensorToMechanismRatio = STEER_RATIO;   // units: module rotations
    s.ClosedLoopGeneral.ContinuousWrap = true;
    s.Slot0.kP = 40;
    s.Slot0.kD = 0.5;
    steer.getConfigurator().apply(s);
  }

  private Rotation2d angle() {
    return Rotation2d.fromRotations(steer.getPosition().getValueAsDouble());
  }

  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(
        drive.getPosition().getValueAsDouble() * WHEEL_CIRC_M, angle());
  }

  public SwerveModuleState getState() {
    return new SwerveModuleState(
        drive.getVelocity().getValueAsDouble() * WHEEL_CIRC_M, angle());
  }

  public void setDesiredState(SwerveModuleState state) {
    state.optimize(angle());      // flip instead of rotating >90 degrees
    state.cosineScale(angle());   // slow down while the wheel is still turning
    steer.setControl(steerReq.withPosition(state.angle.getRotations()));
    drive.setControl(driveReq.withVelocity(state.speedMetersPerSecond / WHEEL_CIRC_M));
  }

  public void simulationPeriodic() {
    var ds = drive.getSimState();
    var ss = steer.getSimState();
    ds.setSupplyVoltage(RobotController.getBatteryVoltage());
    ss.setSupplyVoltage(RobotController.getBatteryVoltage());

    driveSim.setInputVoltage(ds.getMotorVoltage());
    steerSim.setInputVoltage(ss.getMotorVoltage());
    driveSim.update(0.02);
    steerSim.update(0.02);

    ds.setRawRotorPosition(Units.radiansToRotations(driveSim.getAngularPositionRad()) * DRIVE_RATIO);
    ds.setRotorVelocity(Units.radiansToRotations(driveSim.getAngularVelocityRadPerSec()) * DRIVE_RATIO);
    ss.setRawRotorPosition(Units.radiansToRotations(steerSim.getAngularPositionRad()) * STEER_RATIO);
    ss.setRotorVelocity(Units.radiansToRotations(steerSim.getAngularVelocityRadPerSec()) * STEER_RATIO);
  }
}