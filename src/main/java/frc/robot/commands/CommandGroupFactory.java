
package frc.robot.commands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.primoLib.PrimoCalc;
import frc.robot.subsystems.IntakeArm.IntakeArm;
import frc.robot.subsystems.IntakeRoller.IntakeRoller;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.shooter.Shooter;

public class CommandGroupFactory {
    private final Drive drive;
    private final Feeder feeder;
    private final Hood hood;
    private final IntakeArm intakeArm;
    private final IntakeRoller intakeRoller;
    private final Shooter shooter;
    private final Indexer indexer;

    private final Command feederDefaultCommand;
    private final Command hoodDefaultCommand;
    private final Command intakeArmDefaultCommand;
    private final Command intakeRollerDefaultCommand;
    private final Command shooterDefaultCommand;

    private final DoubleSupplier driveXSupplier;
    private final DoubleSupplier driveYSupplier;

    /**
     * creates commandgroup factory powered by the given subsystems
     * NOTE: create after adding defualtcommands!
     * 
     * @param feeder
     * @param hood
     * @param intakeArm
     * @param intakeRoller
     * @param shooter
     */
    public CommandGroupFactory(Drive drive, Feeder feeder, Hood hood, IntakeArm intakeArm, IntakeRoller intakeRoller,
            Shooter shooter, Indexer indexer, DoubleSupplier driveXSupplier, DoubleSupplier driveYSupplier) {
        this.drive = drive;
        this.feeder = feeder;
        this.hood = hood;
        this.intakeArm = intakeArm;
        this.intakeRoller = intakeRoller;
        this.shooter = shooter;
        this.indexer = indexer;
        feederDefaultCommand = feeder.getDefaultCommand();
        hoodDefaultCommand = hood.getDefaultCommand();
        intakeArmDefaultCommand = intakeArm.getDefaultCommand();
        intakeRollerDefaultCommand = intakeRoller.getDefaultCommand();
        shooterDefaultCommand = shooter.getDefaultCommand();

        this.driveXSupplier = driveXSupplier;
        this.driveYSupplier = driveYSupplier;
    }

    


    /**
     *
     * @return A command that opens the Intake if it is closed and then starts intaking
     */
    public Command autoIntake(){
        return Commands.either(intakeRoller.intakeWithVoltage(), Commands.parallel(intakeArm.openWithVoltage().withTimeout(0.9),intakeRoller.intakeWithVoltage()), intakeArm.isOpen()).repeatedly();
    }








    public Command indexAndFeed() {
        return Commands.parallel(
                feeder.feedWithVoltage(),
                indexer.feedWithVoltage());
    }
        public Command unIndexAndUnFeed() {
        return Commands.parallel(
                feeder.unfeedWithVoltage(),
                indexer.unfeedWithVoltage(),
        intakeRoller.outakeWithVoltage());
    }
    public Command removeBalls(){
        return Commands.parallel(unIndexAndUnFeed());
    }


    /**
     * @return command that causes shooter and hood to interplate based on distance
     * 
     *         from hub
     */
    public Command interplateShooter() {
        return shooter.run(PrimoCalc.interplateShooter());
    }

    public Command interplateHood() {
        // return hood.run(PrimoCalc.interplateHood());
        // return hood.run(Degrees.of(0)); // static hood because its better
        return hood.setVoltage(Volts.of(-3)); // im going insane
    }

    /**
     * faces robot towards hub(if facehub == true), interplates shooter and hood,
     * activates feeder, and start opening and closing intake intake in order to
     * move fuels into the feeder
     * 
     * @param facehub if true shooting will only begin on facinghub and the robot
     *                will start attemping to face the hub.
     * @return commands that prepeares for shooting
     */
    public Command prepareToShoot(boolean facehub) {
        return Commands.parallel(
                Commands.sequence(
                        Commands.race(
                                Commands.waitUntil(() -> (PrimoCalc.isFacingHub().getAsBoolean() || !facehub)
                                        && shooter.isReady().getAsBoolean()),
                                Commands.waitTime(Constants.MAXIMUM_SHOOT_WAIT_TIME)),
                        indexAndFeed()),
                intakeArm.CloseIntake(),
                intakeRoller.intakeWithVoltage(), // push fuels into feeder
                DriveCommands.joystickDriveAtAngle(
                        drive, () -> driveXSupplier.getAsDouble(), () -> driveYSupplier.getAsDouble(),
                        () -> new Rotation2d(PrimoCalc.getRadsToHub())).onlyIf(() -> facehub)); // look towards hub only
                                                                                                // if facehub == true
    }

    /**
     * simple shoot command with interplation
     * 
     * @return command that shoots
     */
    public Command shoot() {
        return Commands.parallel(
                prepareToShoot(true),
                interplateHood(),
                interplateShooter());
    }

    /**
     * command to shoot when near hub
     * 
     * @param shootingVelocity the velocity to shoot at
     * @return command that shoots at shootingvelocity
     */
    public Command closeShoot(AngularVelocity shootingVelocity) {
        return Commands.parallel(
                hood.run(Degrees.of(30)),
                indexAndFeed(),
                intakeArm.OpenAndCloseIntake(),
                shooter.run(shootingVelocity));
    }

    /**
     * shoot instantly without waiting to get to speed
     * 
     * @return command that immediatly shoots
     */
    public Command shootInstantly() {
        return Commands.parallel(
                indexAndFeed(),
                intakeArm.OpenAndCloseIntake(), // push balls into feeder
                interplateHood(),
                interplateShooter());
    }

    /**
     * shoots at PASS_SPEED, used to pass balls to hub area from neutral zone
     * 
     * @return command that passes
     */
    public Command pass() {
        return Commands.parallel(
                Commands.sequence(
                        Commands.race(
                                Commands.waitUntil(() -> (PrimoCalc.isFacingDSWall().getAsBoolean())
                                        && shooter.isReady().getAsBoolean()),
                                Commands.waitTime(Constants.MAXIMUM_SHOOT_WAIT_TIME)),
                        indexAndFeed()),
                hood.run(Degrees.of(30)),
                intakeArm.OpenAndCloseIntake(),
                DriveCommands.joystickDriveAtAngle(
                        drive, () -> driveXSupplier.getAsDouble(), () -> driveYSupplier.getAsDouble(),
                        ()->PrimoCalc.getRotToDsWall()),
                shooter.pass());
    }

    /**
     * stops all active commands on subsystems(except drive) and replaces them with
     * set(0)
     * 
     * @return command that stops all
     */
    public Command stopAll() {
        return Commands.parallel(feeder.set(0),
                hood.set(0),
                intakeArm.set(0),
                intakeRoller.set(0),
                shooter.run(RPM.of(0)));
    }

    /**
     * function that removes all defualt commands from all subsystems
     */
    public void removeDefualtCommands() {
        feeder.removeDefaultCommand();
        hood.removeDefaultCommand();
        intakeArm.removeDefaultCommand();
        intakeRoller.removeDefaultCommand();
        shooter.removeDefaultCommand();
    }

    /**
     * function that adds back all default command for all subsystems, based on the
     * defualt command at the time of factory creation.
     */
    public void addDefualtCommands() {
        feeder.setDefaultCommand(feederDefaultCommand);
        hood.setDefaultCommand(hoodDefaultCommand);
        intakeArm.setDefaultCommand(intakeArmDefaultCommand);
        intakeRoller.setDefaultCommand(intakeRollerDefaultCommand);
        shooter.setDefaultCommand(shooterDefaultCommand);
    }

    /**
     * @return command that removes all defualt commands from all subsystems
     */
    public Command removeDefualtCommandsCommand() {
        return Commands.runOnce(this::removeDefualtCommands);
    }

    /**
     * @return command that adds back all default command for all subsystems, based
     *         on the defualt command at the time of factory creation.
     */
    public Command addDefualtCommandsCommand() {
        return Commands.runOnce(this::addDefualtCommands);
    }

    /**
     * @return a command that will only intake if the intake is open
     */
    public Command safeIntake() {
        return intakeRoller.intake().onlyIf(intakeArm.isOpen());
    }

    /**
     * @return a command that will only outtake if the intake is open
     */
    public Command safeOuttake() {
        return intakeRoller.outake().onlyIf(intakeArm.isOpen());
    }

    /**
     * @return either pass or shoot depending on distance from ds wall
     */
    public Command passOrShoot() {
        return Commands.either(pass(), shoot(), PrimoCalc.pastAlianceZone());
    }



}
