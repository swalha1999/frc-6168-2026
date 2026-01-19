package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.commands.*;
import frc.robot.subsystems.*;

/**
 * This class is where the bulk of the robot should be declared. Since
 * Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in
 * the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of
 * the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
    /* Controllers */
    private final CommandXboxController driver = new CommandXboxController(0);

    /* Subsystems */
    private final Swerve s_Swerve = new Swerve();

    /* Autos */
    private final SendableChooser<Command> autoChooser;

    // Goal position instances
    private final Constants.TargetPostioons.Coral_Goals_Left coralGoalsLeft = new Constants.TargetPostioons().new Coral_Goals_Left();
    private final Constants.TargetPostioons.Coral_Goals_Right coralGoalsRight = new Constants.TargetPostioons().new Coral_Goals_Right();
    private final Constants.TargetPostioons.Feeder_Goals feederGoals = new Constants.TargetPostioons().new Feeder_Goals();

    /**
     * The container for the robot. Contains subsystems, OI devices, and commands.
     */
    public RobotContainer() {

        // add the auto choser to the dash
        autoChooser = AutoBuilder.buildAutoChooser();
        SmartDashboard.putData("Auto Chooser", autoChooser);

        s_Swerve.setDefaultCommand(
                new TeleopSwerve(
                        s_Swerve,
                        () -> -driver.getLeftY(),
                        () -> -driver.getLeftX(),
                        () -> -driver.getRightX(),
                        () -> driver.leftBumper().getAsBoolean(),
                        () -> driver.start().getAsBoolean()));


        // Configure the button bindings
        configureButtonBindings();
    }

    private void configureButtonBindings() {

        driver.start().and(driver.back()).onTrue(new InstantCommand(() -> s_Swerve.zeroAutoHeading()));

        driver.pov(270).whileTrue(new GoTo(s_Swerve, coralGoalsLeft));
        driver.pov(270).onFalse(new StopAuto(s_Swerve));

        driver.pov(90).whileTrue(new GoTo(s_Swerve, coralGoalsRight));
        driver.pov(90).onFalse(new StopAuto(s_Swerve));

        driver.pov(180).whileTrue(new GoTo(s_Swerve, feederGoals));
        driver.pov(180).onFalse(new StopAuto(s_Swerve));
    }

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        // An ExampleCommand will run in autonomous
        return autoChooser.getSelected();
    }
}
