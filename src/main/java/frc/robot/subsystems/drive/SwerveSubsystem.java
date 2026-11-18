package frc.robot.subsystems.drive;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.AnalogGyro;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DriveConstants;

/**
 * A swerve style drive train.
 * Adapted from: 
 * https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpilibjExamples/src/main/java/edu/wpi/first/wpilibj/examples/swervebot
 */
public class SwerveSubsystem extends SubsystemBase {
    private final SwerveModule frontLeft = new SwerveModule(1, 2, 0, 1, 2, 3);
    private final SwerveModule frontRight = new SwerveModule(3, 4, 4, 5, 6, 7);
    private final SwerveModule backLeft = new SwerveModule(5, 6, 8, 9, 10, 11);
    private final SwerveModule backRight = new SwerveModule(7, 8, 12, 13, 14, 15);

    private final AnalogGyro gyro = new AnalogGyro(0);

    private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(
        DriveConstants.FRONT_LEFT_WHEEL_LOCATION,
        DriveConstants.FRONT_RIGHT_WHEEL_LOCATION,
        DriveConstants.BACK_LEFT_WHEEL_LOCATION,
        DriveConstants.BACK_RIGHT_WHEEL_LOCATION
    );

    private final SwerveDriveOdometry odometry = 
        new SwerveDriveOdometry(
            kinematics, 
            gyro.getRotation2d(), 
            new SwerveModulePosition[] {
                frontLeft.getPosition(),
                frontRight.getPosition(),
                backLeft.getPosition(),
                backRight.getPosition()
            });
    
    public SwerveSubsystem() {
        gyro.reset();
    }

    /**
     * Drives the robot using joystick info.
     * 
     * @param velocityX Speed of the robot in the x direction (forward)
     * @param velocityY Speed of the robot in the y direction (sideways)
     * @param rotation Angular rate of the robot
     * @param fieldRelative Whether the provided x and y values are relative to the field.
     */
    public void drive(
        double velocityX,
        double velocityY,
        double rotation,
        boolean fieldRelative
    ) {
        // Get swerve module states from joystick info (potentially use chassisspeeds.discretize?)
        SwerveModuleState[] swerveModuleStates;
        if (fieldRelative) {
            // Base our state relative to the field
            swerveModuleStates = kinematics.toSwerveModuleStates(
                ChassisSpeeds.fromFieldRelativeSpeeds(velocityX, velocityY, rotation, gyro.getRotation2d())
            );
        } else {
            // Base our state relative to the robot
            swerveModuleStates = kinematics.toSwerveModuleStates(
                new ChassisSpeeds(velocityX, velocityY, rotation)
            );
        }
        // Renormalize wheel speeds if they are above the maximum
        SwerveDriveKinematics.desaturateWheelSpeeds(swerveModuleStates, DriveConstants.MAX_SPEED);
        
        // Update swerve modules
        frontLeft.setDesiredState(swerveModuleStates[0]);
        frontRight.setDesiredState(swerveModuleStates[1]);
        backLeft.setDesiredState(swerveModuleStates[2]);
        backRight.setDesiredState(swerveModuleStates[3]);
    }

    public void updateOdometry() {
        odometry.update(
            gyro.getRotation2d(),
            new SwerveModulePosition[] {
                frontLeft.getPosition(),
                frontRight.getPosition(),
                backLeft.getPosition(),
                backRight.getPosition()
            });
    }
}