package frc.robot.subsystems.hood;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Millimeter;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import yams.gearing.MechanismGearing;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;

public class HoodConstants {

    public static final int MOTOR_ID = 33;

    //control loop
        public static final ControlMode CONTROL_MODE = ControlMode.CLOSED_LOOP;
        public static final Voltage RESET_VOLTAGE = Volts.of(-2.5);
        //TRAPEZOIDAL PROFILE
        public static final AngularVelocity MAX_VELOCITY = RPM.of(166.7);
        public static final AngularAcceleration MAX_ACCELERATION = RPM.per(Second).of(150);

        // REAL PID
        public static final double REAL_KP = 15.0; // TODO: tune NOTE: HOOD CURRENTLY DISABLED ENABLE FOR FIELD TEST
        public static final double REAL_KI = 0.0;
        public static final double REAL_KD = 0.0;
        // REAL FEEDFOWARD
        public static final double REAL_KS = 0.5; // TODO: tune
        public static final double REAL_KG = 0.0;
        public static final double REAL_KV = 0.0;

        // SIM PID
        public static final double SIM_KP = 100.0;
        public static final double SIM_KI = 0.0;
        public static final double SIM_KD = 1.0;
        // SIM FEEDFOWARD
        public static final double SIM_KS = 0.0;
        public static final double SIM_KG = 0.0;
        public static final double SIM_KV = 0.0;
    //phisycal info
        public static final MechanismGearing GEARING = new MechanismGearing(67.7778);
        public static final boolean INVERTED = false;
        public static final MotorMode NEUTRAL_MODE = MotorMode.BRAKE;
        public static final Distance LENGTH_OF_SIM_ARM = Millimeter.of(560);
        public static final Angle STARTING_POSITION = Degrees.of(0);
        public static final Angle HIGH_LIMIT = Degrees.of(36);
        public static final Angle LOW_LIMIT = Degrees.of(0);
        public static final Angle SIM_HARD_HIGH_LIMIT = Degrees.of(36d);
        public static final Angle SIM_HARD_LOW_LIMIT = Degrees.of(0);
    //limits
        public static Current STATOR_LIMIT = Amps.of(15);
        public static Current SUPPLY_LIMIT = Amps.of(50);
        public static Time CLOSED_LOOP_RAMP_RATE = Seconds.of(0.25);
        public static Time OPEN_LOOP_RAMP_RATE = Seconds.of(0.25);
    //general
        public static final String SUBSYSTEM_TELEMETRY_NAME = "Hood";
        public static final String MOTOR_TELEMETRY_NAME = "HoodMotor";
        public static final TelemetryVerbosity MOTOR_VERBOSITY = TelemetryVerbosity.HIGH;
        public static final TelemetryVerbosity MECHANISM_VERBOSITY = TelemetryVerbosity.HIGH;
        public static final Angle TOLERANCE = Degrees.of(0);

}