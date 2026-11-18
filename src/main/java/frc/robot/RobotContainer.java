package frc.robot;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.drive.JoystickDrive;
import frc.robot.subsystems.drive.SwerveSubsystem;

/**
 * A container class that stores the main components of the robot.
 */
public class RobotContainer {
    // Subsystems
    public static SwerveSubsystem driveTrain;
    
    // Input Devices
    public static CommandXboxController controller;

    // Initialization
    public RobotContainer() {
        driveTrain = new SwerveSubsystem();
        controller = new CommandXboxController(0);

        configureBindings();
    }

    // Map the controller to the robot
    private void configureBindings() {
        driveTrain.setDefaultCommand(new JoystickDrive());
    }
}
