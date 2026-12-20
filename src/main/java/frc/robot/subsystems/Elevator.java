package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ElevatorConstants;

public class Elevator extends SubsystemBase {
  /** 1.0 when low, shrinking toward TIP_MIN_SPEED_SCALE as the elevator goes up. */
  public double getDriveSpeedScale() {
    // use the higher of actual and target, so the robot slows as soon as the elevator is commanded up
    double h = Math.max(getHeight(), targetMeters);
    double t = MathUtil.clamp(
        MathUtil.inverseInterpolate(
            ElevatorConstants.TIP_START_HEIGHT_M, ElevatorConstants.MAX_HEIGHT_M, h),
        0.0, 1.0);
    return MathUtil.interpolate(1.0, ElevatorConstants.TIP_MIN_SPEED_SCALE, t);
  }
  public enum Setpoint {
    STOW(0.0), INTAKE(0.10), LOW(0.50), MID(0.90), HIGH(1.25);

    public final double meters;

    Setpoint(double meters) {
      this.meters = meters;
    }
  }

  private final TalonFX leader = new TalonFX(ElevatorConstants.LEADER_ID);
  private final TalonFX follower = new TalonFX(ElevatorConstants.FOLLOWER_ID);
  private final MotionMagicVoltage request = new MotionMagicVoltage(0);

  private double targetMeters = 0.0;

  private final ElevatorSim sim = new ElevatorSim(
      DCMotor.getKrakenX60(2),
      ElevatorConstants.GEAR_RATIO,
      ElevatorConstants.CARRIAGE_MASS_KG,
      ElevatorConstants.DRUM_RADIUS_M,
      ElevatorConstants.MIN_HEIGHT_M,
      ElevatorConstants.MAX_HEIGHT_M,
      true,   // simulate gravity
      0.0);   // start at the bottom

  private final Mechanism2d mech = new Mechanism2d(1.0, 1.6);
  private final MechanismLigament2d carriage =
      mech.getRoot("base", 0.5, 0.0).append(new MechanismLigament2d("elevator", 0.05, 90));

  public Elevator() {
    var cfg = new TalonFXConfiguration();
    cfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;

    // Makes the motor report METERS and m/s directly (no manual unit conversion anywhere)
    cfg.Feedback.SensorToMechanismRatio =
        ElevatorConstants.GEAR_RATIO / ElevatorConstants.METERS_PER_DRUM_ROT;

    cfg.Slot0.GravityType = GravityTypeValue.Elevator_Static;
    cfg.Slot0.kG = 0.25;   // volts to hold against gravity
    cfg.Slot0.kS = 0.0;    // the sim has no friction; a real robot needs ~0.1
    cfg.Slot0.kV = 4.5;    // volts per (m/s)
    cfg.Slot0.kA = 0.025;  // volts per (m/s^2)
    cfg.Slot0.kP = 60.0;   // volts per meter of error
    cfg.Slot0.kD = 0.0;

    cfg.MotionMagic.MotionMagicCruiseVelocity = 1.5;   // m/s
    cfg.MotionMagic.MotionMagicAcceleration = 6.0;     // m/s^2

    cfg.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    cfg.SoftwareLimitSwitch.ForwardSoftLimitThreshold = ElevatorConstants.MAX_HEIGHT_M;
    cfg.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    cfg.SoftwareLimitSwitch.ReverseSoftLimitThreshold = ElevatorConstants.MIN_HEIGHT_M;

    cfg.CurrentLimits.StatorCurrentLimit = 60;
    cfg.CurrentLimits.StatorCurrentLimitEnable = true;

    leader.getConfigurator().apply(cfg);
    follower.getConfigurator().apply(cfg);
    follower.setControl(new Follower(ElevatorConstants.LEADER_ID, MotorAlignmentValue.Opposed));

    leader.setPosition(0.0);   // sim starts at the bottom; a real robot needs homing
    SmartDashboard.putData("ElevatorMech", mech);
  }

  public void setHeight(double meters) {
    targetMeters = MathUtil.clamp(
        meters, ElevatorConstants.MIN_HEIGHT_M, ElevatorConstants.MAX_HEIGHT_M);
    leader.setControl(request.withPosition(targetMeters));
  }

  public double getHeight() {
    return leader.getPosition().getValueAsDouble();
  }

  public double getVelocity() {
    return leader.getVelocity().getValueAsDouble();
  }

  public double getTarget() {
    return targetMeters;
  }

  public boolean atTarget() {
    return Math.abs(getHeight() - targetMeters) < ElevatorConstants.TOLERANCE_M;
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Elevator/HeightM", getHeight());
    SmartDashboard.putNumber("Elevator/TargetM", targetMeters);
    SmartDashboard.putBoolean("Elevator/AtTarget", atTarget());
    SmartDashboard.putNumber("Elevator/DriveScale", getDriveSpeedScale());
    carriage.setLength(getHeight() + 0.05);
  }

  @Override
  public void simulationPeriodic() {
    var simState = leader.getSimState();
    simState.setSupplyVoltage(RobotController.getBatteryVoltage());

    sim.setInput(simState.getMotorVoltage());
    sim.update(0.02);

    double drumRot = sim.getPositionMeters() / ElevatorConstants.METERS_PER_DRUM_ROT;
    double drumRps = sim.getVelocityMetersPerSecond() / ElevatorConstants.METERS_PER_DRUM_ROT;
    simState.setRawRotorPosition(drumRot * ElevatorConstants.GEAR_RATIO);
    simState.setRotorVelocity(drumRps * ElevatorConstants.GEAR_RATIO);
  }
}