package frc.robot.subsystems.drive;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj.motorcontrol.PWMSparkMax;
import frc.robot.Constants.DriveConstants;

public class SwerveModule {
    private final PWMSparkMax driveMotor;
    private final PWMSparkMax steerMotor;

    private final Encoder driveEncoder;
    private final Encoder steerEncoder;

    private final PIDController drivePIDController = new PIDController(1, 0, 0);
    private final ProfiledPIDController steerPIDController = new ProfiledPIDController(
        1, 0, 0, 
        new TrapezoidProfile.Constraints(
            DriveConstants.MAX_ANGULAR_VELOCITY,
            DriveConstants.MAX_ANGULAR_ACCELERATION
        )
    );
    private final SimpleMotorFeedforward driveFeedforward = new SimpleMotorFeedforward(
        DriveConstants.DRIVE_FEED_STATIC_GAIN, 
        DriveConstants.DRIVE_FEED_VELOCITY_GAIN
    );
    private final SimpleMotorFeedforward steerFeedforward = new SimpleMotorFeedforward(
        DriveConstants.STEER_FEED_STATIC_GAIN, 
        DriveConstants.STEER_FEED_VELOCITY_GAIN
    );

    public SwerveModule (
        int driveMotorChannel,
        int steerMotorChannel,
        int driveEncoderChannelA,
        int driveEncoderChannelB,
        int steerEncoderChannelA,
        int steerEncoderChannelB
    ) {
        driveMotor = new PWMSparkMax(driveMotorChannel);
        steerMotor = new PWMSparkMax(steerMotorChannel);

        driveEncoder = new Encoder(driveEncoderChannelA, driveEncoderChannelB);
        steerEncoder = new Encoder(steerEncoderChannelA, steerEncoderChannelB);

        driveEncoder.setDistancePerPulse(2 * Math.PI * DriveConstants.WHEEL_RADIUS / DriveConstants.ENCODER_RESOLUTION);
        steerEncoder.setDistancePerPulse(2 * Math.PI / DriveConstants.ENCODER_RESOLUTION);
    }

    /**
     * Returns the current state of the module.
     * 
     * @return The current state of the module.
     */
    public SwerveModuleState getState() {
        return new SwerveModuleState(
            driveEncoder.getRate(), 
            new Rotation2d(steerEncoder.getDistance())
        );
    }

    /**
     * Returns the current position of the module.
     * 
     * @return The current position of the module.
     */
    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(
            driveEncoder.getDistance(),
            new Rotation2d(steerEncoder.getDistance())
        );
    }

    /**
     * Sets the desired state for the module.
     * 
     * @param desiredState
     */
    public void setDesiredState(SwerveModuleState desiredState) {
        Rotation2d encoderRotation = new Rotation2d(steerEncoder.getDistance());

        // Optimize the reference state to avoid spinning further than 90 degrees.
        desiredState.optimize(encoderRotation);

        // Scale speed by cosine of angle error. This scales down movement perpendicular to the desired
        // direction of travel that can occur when modules change direction. Results in smoother driving.
        desiredState.cosineScale(encoderRotation);

        // Calculate the drive motor output from the drive PID controller.
        final double driveOutput = drivePIDController.calculate(driveEncoder.getRate(), desiredState.speedMetersPerSecond);
        final double calculatedDriveFeedforward = driveFeedforward.calculate(desiredState.speedMetersPerSecond);

        // Calculate the steer motor output from the steer PID controller.
        final double steerOutput = steerPIDController.calculate(steerEncoder.getDistance(), desiredState.angle.getRadians());
        final double calculatedSteerFeedForward = steerFeedforward.calculate(steerPIDController.getSetpoint().velocity);

        driveMotor.setVoltage(driveOutput + calculatedDriveFeedforward);
        steerMotor.setVoltage(steerOutput + calculatedSteerFeedForward);
    }
}
