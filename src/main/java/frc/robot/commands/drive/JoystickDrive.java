package frc.robot.commands.drive;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotContainer;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.FieldConstants;

public class JoystickDrive extends Command {
    private double speedX;
    private double speedY;
    private double rotation;

    public JoystickDrive() {
        //addRequirements(RobotContainer.driveTrain);
    }

    public void initialize() {
        // Reset inputs when this command is scheduled.
        speedX = 0;
        speedY = 0;
        rotation = 0;
    }

    @Override
    public void execute() {
        double inputLeftY = RobotContainer.controller.getLeftY();
        double inputLeftX = RobotContainer.controller.getLeftX();
        double inputRightX = RobotContainer.controller.getRightX();

        driveWithJoystick(inputLeftY, inputLeftX, inputRightX);
    }
    
    private void driveWithJoystick(double inputLeftY, double inputLeftX, double inputRightX) {
        // X speed
        double deadbandedLeftY = MathUtil.applyDeadband(inputLeftY, FieldConstants.DEADBAND);
        double speedX = FieldConstants.SPEED_X_LIMITER.calculate(deadbandedLeftY * DriveConstants.MAX_SPEED);

        // Y speed
        double deadbandedLeftX = MathUtil.applyDeadband(inputLeftX, FieldConstants.DEADBAND);
        double speedY = FieldConstants.SPEED_Y_LIMITER.calculate(deadbandedLeftX * DriveConstants.MAX_SPEED);

        // Rotation
        double deadbandedRightX = MathUtil.applyDeadband(inputRightX, FieldConstants.DEADBAND);
        double rotation = FieldConstants.SPEED_Y_LIMITER.calculate(deadbandedRightX * DriveConstants.MAX_SPEED);

        // We are driving manually, so it is easier to drive relative to the robot (fieldRelative = false).
        RobotContainer.driveTrain.drive(speedX, speedY, rotation, false);
    }
}
