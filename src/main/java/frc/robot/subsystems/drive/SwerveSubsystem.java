package frc.robot.subsystems.drive;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.AnalogGyro;
import frc.robot.Constants.DriveConstants;

public class SwerveSubsystem {
    private final SwerveModule frontLeft = new SwerveModule(1, 2, 0, 1, 2, 3);
    private final SwerveModule frontRight = new SwerveModule(3, 4, 4, 5, 6, 7);
    private final SwerveModule backLeft = new SwerveModule(5, 6, 8, 9, 10, 11);
    private final SwerveModule backRight = new SwerveModule(7, 8, 12, 13, 14, 15);

    private final AnalogGyro gyro = AnalogGyro(0);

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

    public void drive(double velocityX, double velocityY, double rotation, boolean fieldRelative, double periodSeconds) {
       // SwerveModuleState swerveModuleState = kinematics.toSwerveModuleStates(ChassisSpeeds.discretize(fieldRelative ? ChassisSpeeds.fromFieldRelativeSpeeds(velocityX, velocityY, rotation, gyro.getRotation2d() : new ChassisSpeeds(velocityX, velocityY, rotation), periodSeconds));

       // continue from https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpilibjExamples/src/main/java/edu/wpi/first/wpilibj/examples/swervebot
    }
}
