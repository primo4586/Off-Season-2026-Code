// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.util.interpolation.ExterpolationMap;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide
 * numerical or boolean
 * constants. This class should not be used for any other purpose. All constants
 * should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>
 * It is advised to statically import this class (or one of its inner classes)
 * wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static final double defualtSpeedMultiplier = 0.25;
  public static final String CAN_BUS_NAME = "canBus";

  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
    public static final int kOperatorControllerPort = 1;
  }

  public static class InterpolationMaps {
    public static final double InterpolationSpeedMult = 0.97;
    public static final ExterpolationMap SHOOTER_INTERPOLATION_MAP = new ExterpolationMap()
     .put(1.98455, 3200)
     .put(2.3082184779788717, 3500)
     .put(2.642646, 3875)
     .put(2.998563, 4200);
    public static ExterpolationMap HOOD_ANGLE_INTERPOLATION_MAP = new ExterpolationMap();
  }
  public static final Time MAXIMUM_SHOOT_WAIT_TIME = Seconds.of(0.3);
  public static final Time SHOOT_TIMEOUT = Seconds.of(10);
  public static final double HUB_ANGLE_RADS_THRESHOLD = 0.1;
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }
}
