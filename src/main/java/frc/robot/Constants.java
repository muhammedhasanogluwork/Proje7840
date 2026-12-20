
package frc.robot;

public final class Constants {
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }
    public static final class Swerve {
    public static final double MAX_SPEED_MPS = 4.5;                 // placeholder, daha degistirmedim
    public static final double MAX_ANGULAR_RAD_PER_SEC = 2 * Math.PI;
    public static final double HALF_TRACK_M = edu.wpi.first.math.util.Units.inchesToMeters(10); // kare de 20
    public static final int GYRO_ID = 13;
    // {drive CAN ID, steer CAN ID} sirayla: FL, FR, BL, BR
    public static final int[][] MODULE_IDS = {{1, 2}, {3, 4}, {5, 6}, {7, 8}};
  }
    public static final class ElevatorConstants {
    public static final int LEADER_ID = 20;
    public static final int FOLLOWER_ID = 21;
    public static final double GEAR_RATIO = 6.0;   // motor rotations per drum rotation
    public static final double DRUM_RADIUS_M = edu.wpi.first.math.util.Units.inchesToMeters(1.0);
    public static final double METERS_PER_DRUM_ROT = 2 * Math.PI * DRUM_RADIUS_M;
    public static final double MIN_HEIGHT_M = 0.0;
    public static final double MAX_HEIGHT_M = 1.30;
    public static final double CARRIAGE_MASS_KG = 7.0;
    public static final double TOLERANCE_M = 0.02;
    public static final double TIP_START_HEIGHT_M = 0.30;  // below this height: full speed
    public static final double TIP_MIN_SPEED_SCALE = 0.30; // speed multiplier at max height
    public static final double MOVE_TIMEOUT_S = 3.0;
  }
} 
