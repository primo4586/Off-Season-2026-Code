package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inch;
import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;
public class ShooterConstants {
    //phisycal info
        public static final int MOTOR_ID = 30; // id for main motor; note: motor must be on canivore bus
        public static final int FOLLOWER_ID = 31; // id for follower motor; note: motor must be on canivore bus
        public static final double GEARING = 27.0/20.0;
        public static final boolean INVERTED = true;
        public static final boolean FOLLOWER_INVERTED = true; // not the inverison of the motor, wether the motor is inverted from main
        public static final MotorMode NEUTRAL_MODE = MotorMode.COAST;
        public static final Distance WHEEL_CIRCUMFERENCE = Inch.of(4);
    //control loop
        // general stuff
        public static final ControlMode CONTROL_MODE = ControlMode.CLOSED_LOOP;
        public static final AngularVelocity SHOOT_SPEED = RPM.of(20);
        public static final AngularVelocity PASS_SPEED = RPM.of(3500);
        public static final AngularVelocity REST_SPEED = RPM.of(240);
        public static final AngularVelocity MINMIUM_SHOOTING_SPEED = RPM.of(3000);
        // REAL PID
        public static final double REAL_KP = 0.5;
        public static final double REAL_KI = 0;
        public static final double REAL_KD = 0;
        // REAL FEEDFOWARD
        public static final double REAL_KS = 0.33;
        public static final double REAL_KV = 0.1;
        public static final double REAL_KA = 0;

        // SIM PID
        public static final double SIM_KP = 0.8;
        public static final double SIM_KI = 0;
        public static final double SIM_KD = 0;
        // SIM FEEDFOWARD
        public static final double SIM_KS = 0.;
        public static final double SIM_KV = 0;
        public static final double SIM_KA = 0;
    //limits
        public static Current STATOR_LIMIT = Amps.of(100);
        public static Current SUPPLY_LIMIT = Amps.of(50);

    //general
        public static final String SUBSYSTEM_TELEMETRY_NAME = "Shooter";
        public static final String MOTOR_TELEMETRY_NAME = "ShooterMotor";
        public static final TelemetryVerbosity MOTOR_VERBOSITY = TelemetryVerbosity.HIGH;
        public static final TelemetryVerbosity MECHANISM_VERBOSITY = TelemetryVerbosity.HIGH;

}