package frc.robot.commands;
import static edu.wpi.first.units.Units.Feet;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.RPM;

import java.util.List;

import edu.wpi.first.math.Pair;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.HopperSubsytem;
import frc.robot.subsystems.IndexerSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.LEDS;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;
import frc.robot.subsystems.swervedrive.Vision;

public class Flywheel extends Command{

    private ShooterSubsystem shooterSubsystem;
    private SwerveSubsystem swerveSubsystem;
    private IndexerSubsystem indexer;
    private HopperSubsytem Hopper;
    private IntakeSubsystem Intake;
    private LEDS leds;
    private Command armOscillateCommand;
    private final InterpolatingDoubleTreeMap shootertable =new InterpolatingDoubleTreeMap();



    public Flywheel(ShooterSubsystem shooterSubsystem, SwerveSubsystem swerveSubsystem,IndexerSubsystem indexer,
    HopperSubsytem Hopper,
    IntakeSubsystem Intake,
    Command armOscillate,
    LEDS leds){
        this.shooterSubsystem = shooterSubsystem;
        this.swerveSubsystem = swerveSubsystem;
        this.indexer = indexer;
        this.Hopper = Hopper;
        this.Intake = Intake;
        this.armOscillateCommand = armOscillate;
        this.leds = leds;

    for (var entry : List.of(Pair.of(Feet.of(7),RPM.of(2550)), 
                                 Pair.of(Feet.of(8),RPM.of(2650)),
                                  Pair.of(Feet.of(9),RPM.of(2750)),
                                  Pair.of(Feet.of(10),RPM.of(2850)),
                                  Pair.of(Feet.of(11),RPM.of(2950)),
                                  Pair.of(Feet.of(12),RPM.of(3050)),
                                  Pair.of(Feet.of(13),RPM.of(3150)),
                                  Pair.of(Feet.of(14),RPM.of(3250)),
                                  Pair.of(Feet.of(15),RPM.of(3350)),
                                  Pair.of(Feet.of(16),RPM.of(3450)),
                                  Pair.of(Feet.of(17),RPM.of(3550)),
                                  Pair.of(Feet.of(18),RPM.of(3650)),
                                  Pair.of(Feet.of(19),RPM.of(3750)),
                                  Pair.of(Feet.of(20),RPM.of(3850))
                                //  Pair.of(Meters.of(4.5),RPM.of(3700))
                                ))

    {shootertable.put(entry.getFirst().in(Meters), entry.getSecond().in(RPM));}
        addRequirements(shooterSubsystem, indexer, Hopper, Intake);

    }

    @Override
    public void initialize() {

    }

    @Override
public void execute() {

    // Calculate distance to the hub
    //double distance = swerveSubsystem.getDistanceToGoal();
    ChassisSpeeds velocity =swerveSubsystem.getFieldVelocity();
    Translation2d robotvelocity =new Translation2d( velocity.vxMetersPerSecond, velocity.vyMetersPerSecond);
    double releaseDelay = 0.15;
    Translation2d predictedPosistion = swerveSubsystem.getPose().getTranslation().plus(robotvelocity.times(releaseDelay));
    double distance = predictedPosistion.getDistance(swerveSubsystem.getGoalLocation());

    if (distance < Feet.of(7).in(Meters)) {
        shooterSubsystem.setduty(0);
        indexer.setduty(0);
        Intake.setduty(0);
        Hopper.setduty(0);
        CommandScheduler.getInstance().cancel(armOscillateCommand);
        leds.setPattern(LEDS.Pattern.SHOT_BLUE);
        return;
    }
    // Get the RPM based on distance
    double shooterRPM = shootertable.get(distance);

    // Set the flywheel speed
    shooterSubsystem.setMechanismVelocitySetpoint(RPM.of(shooterRPM));

    // Check if the flywheel is up to speed
    if (shooterSubsystem.getVelocity().in(RPM) >= shooterRPM * 0.90) {

        leds.setPattern(LEDS.Pattern.SOLID_GREEN);

        indexer.setduty(-1);
        Intake.setduty(-0.8);
        Hopper.setduty(-1);

        if (!CommandScheduler.getInstance().isScheduled(armOscillateCommand)) {
            CommandScheduler.getInstance().schedule(armOscillateCommand);
        }

    } else {

        // Flywheel is still spinning up
        leds.setPattern(LEDS.Pattern.SHOT_BLUE);

        indexer.setduty(0);
        Hopper.setduty(0);
        Intake.setduty(0);
    }
}
@Override
public void end(boolean interrupted) {

    CommandScheduler.getInstance().cancel(armOscillateCommand);

    shooterSubsystem.setduty(0);
    indexer.setduty(0);
    Intake.setduty(0);
    Hopper.setduty(0);

    leds.setPattern(LEDS.Pattern.SHOT_BLUE);
}

}
