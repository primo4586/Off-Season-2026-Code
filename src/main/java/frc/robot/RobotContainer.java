// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.generated.TunerConstants;
import frc.robot.primoLib.PrimoCalc;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.hood.HoodConstants;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.IntakeArm.IntakeArm;
import frc.robot.subsystems.IntakeArm.IntakeArmConstants;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterConstants;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOPhotonVision;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.hood.HoodConstants.RESET_VOLTAGE;
import static frc.robot.subsystems.shooter.ShooterConstants.REST_SPEED;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import static frc.robot.Constants.defualtSpeedMultiplier;
import frc.robot.subsystems.IntakeRoller.IntakeRoller;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.commands.CommandGroupFactory;
import frc.robot.commands.DriveCommands;

/**
 * This class is where the bulk of the robot should be declared. Since
 * Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in
 * the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of
 * the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {

        
        // The robot's subsystems and commands are defined here...
        public DoubleSupplier speedMultiplier = () -> SmartDashboard.getNumber("speedMultiplier", defualtSpeedMultiplier);

        private final Feeder feeder = new Feeder();
        private final Indexer indexer = new Indexer();
        private final Hood hood = new Hood();
        private final IntakeArm intakeArm = new IntakeArm();
        private final Shooter shooter = new Shooter();
        private final IntakeRoller intakeRoller = new IntakeRoller();
        private final Drive drive;
        private final Vision vision;
        private final CommandGroupFactory commandGroupFactory;
        // Replace with CommandPS4Controller or CommandJoystick if needed
        private final CommandXboxController m_driverController = new CommandXboxController(
                        OperatorConstants.kDriverControllerPort);
        private final CommandXboxController m_operatorController = new CommandXboxController(
                        OperatorConstants.kOperatorControllerPort);
        // SmartDashboard Calibration
        private final Supplier<AngularVelocity> shooterRPM = () -> RPM
                        .of(SmartDashboard.getNumber("shooter calibration RPM", 0.0));
        private final Supplier<Angle> hoodAngle = () -> Degrees.of(SmartDashboard.getNumber("hood angle degress", 0.0));
        private final LoggedDashboardChooser<Command> autoChooser;

        /**
         * The container for the robot. Contains subsystems, OI devices, and commands.
         */
        public RobotContainer() {
                // Configure the trigger bindings
                SmartDashboard.putNumber("shooter calibration RPM", 2000);
                SmartDashboard.putNumber("hood angle degress", 0);
                SmartDashboard.putNumber("speedMultiplier", defualtSpeedMultiplier);
                switch (Constants.currentMode) {
                        case REAL:
                                // Real robot, instantiate hardware IO implementations
                                drive = Drive.getInstance(
                                                new GyroIOPigeon2(),
                                                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                                                new ModuleIOTalonFX(TunerConstants.FrontRight),
                                                new ModuleIOTalonFX(TunerConstants.BackLeft),
                                                new ModuleIOTalonFX(TunerConstants.BackRight));
                                vision = new Vision(
                                                drive::addVisionMeasurement,
                                                new VisionIOPhotonVision(VisionConstants.fowordCameraName,
                                                                VisionConstants.fowordTransform));
                                break;

                        case SIM:
                                // Sim robot, instantiate physics sim IO implementations
                                drive = Drive.getInstance(
                                                new GyroIO() {
                                                },
                                                new ModuleIOSim(TunerConstants.FrontLeft),
                                                new ModuleIOSim(TunerConstants.FrontRight),
                                                new ModuleIOSim(TunerConstants.BackLeft),
                                                new ModuleIOSim(TunerConstants.BackRight));
                                vision = new Vision(
                                                drive::addVisionMeasurement,
                                                new VisionIOPhotonVisionSim(VisionConstants.fowordCameraName,
                                                                VisionConstants.fowordTransform,
                                                                drive::getPose));
                                break;

                        default:
                                // Replayed robot, disable IO implementations0
                                drive = Drive.getInstance(
                                                new GyroIO() {
                                                },
                                                new ModuleIO() {
                                                },
                                                new ModuleIO() {
                                                },
                                                new ModuleIO() {
                                                },
                                                new ModuleIO() {
                                                });
                                vision = new Vision(drive::addVisionMeasurement, new VisionIO() {
                                }, new VisionIO() {
                                });
                                break;
                }
                // setup defualt commands and commandgroupfactory
                feeder.setDefaultCommand(feeder.set(0));
                hood.setDefaultCommand(hood.set(0));
                shooter.setDefaultCommand(shooter.run(RPM.of(0)));
                intakeRoller.setDefaultCommand(intakeRoller.set(0));
                indexer.setDefaultCommand(indexer.set(0));
                intakeArm.setDefaultCommand(intakeArm.setVoltage(Volts.of(0)));
                commandGroupFactory = new CommandGroupFactory(drive, feeder, hood, intakeArm, intakeRoller, shooter,
                                indexer,
                                () -> -m_driverController.getLeftY(), () -> -m_driverController.getLeftX());
                // setup defualtcommands
                // named commands
                NamedCommands.registerCommand("shoot", commandGroupFactory.shoot());
                NamedCommands.registerCommand("shoot with timeout",
                                commandGroupFactory.shoot().withTimeout(Constants.SHOOT_TIMEOUT));
                NamedCommands.registerCommand("open intake", intakeArm.slowOpenWithVoltage());
                NamedCommands.registerCommand("open intake slow", intakeArm.slowOpenWithVoltage());
                NamedCommands.registerCommand("intake", intakeRoller.intakeWithVoltage());
                NamedCommands.registerCommand("stop all", commandGroupFactory.stopAll());
                // setup auto
                autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());

                // Set up SysId routines
                autoChooser.addOption(
                                "Drive Wheel Radius Characterization",
                                DriveCommands.wheelRadiusCharacterization(drive));
                autoChooser.addOption(
                                "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
                autoChooser.addOption(
                                "Drive SysId (Quasistatic Forward)",
                                drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
                autoChooser.addOption(
                                "Drive SysId (Quasistatic Reverse)",
                                drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
                autoChooser.addOption(
                                "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
                autoChooser.addOption(
                                "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));
                configureBindings();

        }

        /**
         * Use this method to define your trigger->command mappings. Triggers can be
         * created via the
         * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with
         * an arbitrary
         * predicate, or via the named factories in {@link
         * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for
         * {@link
         * CommandXboxController
         * Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
         * PS4} controllers or
         * {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
         * joysticks}.
         */
        private void configureBindings() {
                m_operatorController.rightTrigger().whileTrue(commandGroupFactory.closeShoot(RPM.of(2000)));
                m_operatorController.leftTrigger().whileTrue(commandGroupFactory.autoIntake());
                m_operatorController.y().whileTrue(intakeArm.setVoltage(IntakeArmConstants.RESET_VOLTAGE));
                m_operatorController.y().onFalse(intakeArm.resetIntakeArm());

                // normal movment
                drive.setDefaultCommand(   
                                DriveCommands.joystickDrive(
                                                drive,
                                                () -> -m_driverController.getLeftY() * speedMultiplier.getAsDouble(),
                                                () -> -m_driverController.getLeftX() * speedMultiplier.getAsDouble(),

                                                () -> -m_driverController.getRightX() * 0.75)
                                                .withName("Drive"));
                // gyro reset
                m_driverController
                                .back()
                                .onTrue(
                                          Commands.runOnce(
                                                                () -> drive.setPose(
                                                                                new Pose2d(drive.getPose()
                                                                                                .getTranslation(),
                                                                                                new Rotation2d(Math.PI))),
                                                                drive)
                                                                .ignoringDisable(true));

        }

        /**
         * Use this to pass the autonomous command t o the main {@link Robot} class.
         *
         * @return the command to run in autonomous
         */
        public Command getAutonomousCommand() {
                return null;
        }

        public void resetHood() {
                hood.setEncoderPostision(0);
                ;
        }

        public Command closeIntake() {
                return intakeArm.closeWithVoltage();
        }

        public Command setSpeedMultiplier(double newSpeedMultiplier) {
                return Commands.run(() -> SmartDashboard.putNumber("speedMultiplier", newSpeedMultiplier))
                                .finallyDo(() -> SmartDashboard.putNumber("speedMultiplier", defualtSpeedMultiplier));
        }

        public void changeIntakeState(MotorMode newMode) {
                intakeArm.changeState(newMode);
        }

        public void periodic() {
        }
}