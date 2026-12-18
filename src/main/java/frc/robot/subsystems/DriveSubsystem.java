package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.MutDistance;
import edu.wpi.first.units.measure.MutLinearVelocity;
import edu.wpi.first.units.measure.MutVoltage;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.drive.DifferentialDrive.WheelSpeeds;
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.DifferentialDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelSpeeds;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.Limelight;
import frc.robot.LimelightHelpers;


import java.util.function.DoubleSupplier;

public class DriveSubsystem extends SubsystemBase {

    public enum SysIdSide { kLeft, kRight, kBoth } // Kinda overkill but idrc. 

    // Initalize motors
    private final SparkMax m_left = new SparkMax(DriveConstants.kLeftMotorId, MotorType.kBrushless);
    private final SparkMax m_right = new SparkMax(DriveConstants.kRightMotorId, MotorType.kBrushless);

    private final RelativeEncoder m_leftEncoder = m_left.getEncoder();
    private final RelativeEncoder m_rightEncoder = m_right.getEncoder();

    private final SparkClosedLoopController m_leftController = m_left.getClosedLoopController();
    private final SparkClosedLoopController m_rightController = m_right.getClosedLoopController();

    // Separate feedforward per side because the assembly is scuffed.
    private final SimpleMotorFeedforward m_leftFeedforward =
        new SimpleMotorFeedforward(DriveConstants.kLeftS, DriveConstants.kLeftV, DriveConstants.kLeftA);
    private final SimpleMotorFeedforward m_rightFeedforward =
        new SimpleMotorFeedforward(DriveConstants.kRightS, DriveConstants.kRightV, DriveConstants.kRightA);

    // Open-loop driving + Closed-Loop shaping (arcadeDriveIK / tankDriveIK are static)
    private final DifferentialDrive m_drive = new DifferentialDrive(m_left::set, m_right::set);

    // Reusable mutable measures for SysId logging (avoids per-loop allocation) 
    // (TS is copied from some random example)
    private final MutVoltage m_sysIdVoltage = Volts.mutable(0);
    private final MutDistance m_sysIdDistance = Meters.mutable(0);
    private final MutLinearVelocity m_sysIdVelocity = MetersPerSecond.mutable(0);

    private final SysIdRoutine m_sysIdLeft = buildSysIdRoutine(SysIdSide.kLeft);
    private final SysIdRoutine m_sysIdRight = buildSysIdRoutine(SysIdSide.kRight);
    private final SysIdRoutine m_sysIdBoth = buildSysIdRoutine(SysIdSide.kBoth);


    private final AHRS m_gyro = new AHRS(NavXComType.kMXP_SPI);

    private final DifferentialDriveKinematics m_kinematics =
    new DifferentialDriveKinematics(DriveConstants.kTrackWidthMeters);
    private final DifferentialDrivePoseEstimator m_poseEstimator;
    private final Field2d m_field = new Field2d();

    public DriveSubsystem() {
        configureMotor(
            m_left, DriveConstants.kLeftInverted,
            DriveConstants.kLeftP, DriveConstants.kLeftI, DriveConstants.kLeftD);
        configureMotor(
            m_right, DriveConstants.kRightInverted,
            DriveConstants.kRightP, DriveConstants.kRightI, DriveConstants.kRightD);

        m_drive.setDeadband(DriveConstants.kDeadband);
        resetEncoders();

        m_gyro.zeroYaw();
        m_poseEstimator = new DifferentialDrivePoseEstimator(
            m_kinematics, getHeading(), 0.0, 0.0, new Pose2d());
        SmartDashboard.putData("Field", m_field);
    }

    private static void configureMotor(SparkMax motor, boolean inverted, double p, double i, double d) {
        SparkMaxConfig config = new SparkMaxConfig();

        config
            .inverted(inverted)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(DriveConstants.kCurrentLimitAmps)
            .voltageCompensation(DriveConstants.kNominalVoltage);

        config.encoder
            .positionConversionFactor(DriveConstants.kPositionConversion)
            .velocityConversionFactor(DriveConstants.kVelocityConversion);

        config.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .pid(p, i, d)
            .outputRange(-1, 1);

        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }



    /* Open-loop tank drive. Inputs -1..1. */
    public void tankDriveOpenLoop(double leftPercent, double rightPercent, boolean squareInputs) {
        m_drive.tankDrive(leftPercent, rightPercent, squareInputs);
    }

    /** Open-loop arcade drive. forward: +1 = forward. rotation: WPILib convention is CCW-positive. */
    public void arcadeDriveOpenLoop(double forward, double rotation, boolean squareInputs) {
        m_drive.arcadeDrive(forward, rotation, squareInputs);
    }

    // =========================================================================
    //                       CLOSED-LOOP (velocity, m/s)
    // =========================================================================

    /** Closed-loop tank drive. Inputs -1..1 are scaled to kMaxSpeedMetersPerSec. */
    public void tankDriveClosedLoop(double leftPercent, double rightPercent, boolean squareInputs) {
        WheelSpeeds speeds = DifferentialDrive.tankDriveIK(
            MathUtil.applyDeadband(leftPercent, DriveConstants.kDeadband),
            MathUtil.applyDeadband(rightPercent, DriveConstants.kDeadband),
            squareInputs);
        setWheelSpeeds(
            speeds.left * DriveConstants.kMaxSpeedMetersPerSec,
            speeds.right * DriveConstants.kMaxSpeedMetersPerSec);
    }

    /** Closed-loop arcade drive. Inputs -1..1 are scaled to kMaxSpeedMetersPerSec. */
    public void arcadeDriveClosedLoop(double forward, double rotation, boolean squareInputs) {
        WheelSpeeds speeds = DifferentialDrive.arcadeDriveIK(
            MathUtil.applyDeadband(forward, DriveConstants.kDeadband),
            MathUtil.applyDeadband(rotation, DriveConstants.kDeadband),
            squareInputs);
        setWheelSpeeds(
            speeds.left * DriveConstants.kMaxSpeedMetersPerSec,
            speeds.right * DriveConstants.kMaxSpeedMetersPerSec);
    }

    /** Command wheel surface speeds in m/s  */
    public void setWheelSpeeds(double leftMetersPerSec, double rightMetersPerSec) {
        m_drive.feed(); 

        m_leftController.setSetpoint(
            leftMetersPerSec,
            ControlType.kVelocity,
            ClosedLoopSlot.kSlot0,
            m_leftFeedforward.calculate(leftMetersPerSec),
            ArbFFUnits.kVoltage);

        m_rightController.setSetpoint(
            rightMetersPerSec,
            ControlType.kVelocity,
            ClosedLoopSlot.kSlot0,
            m_rightFeedforward.calculate(rightMetersPerSec),
            ArbFFUnits.kVoltage);
    }

    public void stop() {
        m_left.stopMotor();
        m_right.stopMotor();
        m_drive.feed();
    }

    // =========================================================================
    //                                  SYSID
    // =========================================================================

    private SysIdRoutine buildSysIdRoutine(SysIdSide side) {
        return new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.per(Second).of(DriveConstants.kSysIdRampRateVoltsPerSec),
                Volts.of(DriveConstants.kSysIdStepVolts),
                Seconds.of(DriveConstants.kSysIdTimeoutSec)),
            new SysIdRoutine.Mechanism(
                voltage -> sysIdDrive(voltage, side),
                log -> sysIdLog(log, side),
                this,
                "drive-" + side.name().substring(1).toLowerCase())); // "drive-left" / "drive-right" / "drive-both"
    }

    /** Applies raw voltage to the selected side(s); the other side is held stopped. */
    private void sysIdDrive(Voltage voltage, SysIdSide side) {
        m_drive.feed();
        double volts = voltage.in(Volts);

        if (side == SysIdSide.kRight) {
        m_left.stopMotor();
        } else {
        m_left.setVoltage(volts);
        }

        if (side == SysIdSide.kLeft) {
        m_right.stopMotor();
        } else {
        m_right.setVoltage(volts);
        }
    }

    /** Logs only the side(s) being driven, with distinct motor names so SysId can separate them. */
    private void sysIdLog(SysIdRoutineLog log, SysIdSide side) {
        if (side != SysIdSide.kRight) {
        logMotor(log, "drive-left", m_left, m_leftEncoder);
        }
        if (side != SysIdSide.kLeft) {
        logMotor(log, "drive-right", m_right, m_rightEncoder);
        }
    }

    private void logMotor(SysIdRoutineLog log, String name, SparkMax motor, RelativeEncoder encoder) {
        log.motor(name)
            .voltage(m_sysIdVoltage.mut_replace(motor.getAppliedOutput() * motor.getBusVoltage(), Volts))
            .linearPosition(m_sysIdDistance.mut_replace(encoder.getPosition(), Meters))
            .linearVelocity(m_sysIdVelocity.mut_replace(encoder.getVelocity(), MetersPerSecond));
    }

    private SysIdRoutine routineFor(SysIdSide side) {
        return switch (side) {
        case kLeft -> m_sysIdLeft;
        case kRight -> m_sysIdRight;
        case kBoth -> m_sysIdBoth;
        };
    }

    public Command sysIdQuasistatic(SysIdSide side, SysIdRoutine.Direction direction) {
        return routineFor(side).quasistatic(direction).finallyDo(this::stop);
    }

    public Command sysIdDynamic(SysIdSide side, SysIdRoutine.Direction direction) {
        return routineFor(side).dynamic(direction).finallyDo(this::stop);
    }

    // =========================================================================
    //                              COMMAND FACTORIES
    // =========================================================================

    public Command tankDriveOpenLoopCommand(DoubleSupplier left, DoubleSupplier right) {
        return runEnd(
            () -> tankDriveOpenLoop(left.getAsDouble(), right.getAsDouble(), true), this::stop);
    }

    public Command arcadeDriveOpenLoopCommand(DoubleSupplier forward, DoubleSupplier rotation) {
        return runEnd(
            () -> arcadeDriveOpenLoop(forward.getAsDouble(), rotation.getAsDouble(), true), this::stop);
    }

    public Command tankDriveClosedLoopCommand(DoubleSupplier left, DoubleSupplier right) {
        return runEnd(
            () -> tankDriveClosedLoop(left.getAsDouble(), right.getAsDouble(), true), this::stop);
    }

    public Command arcadeDriveClosedLoopCommand(DoubleSupplier forward, DoubleSupplier rotation) {
        return runEnd(
            () -> arcadeDriveClosedLoop(forward.getAsDouble(), rotation.getAsDouble(), true),
            this::stop);
    }

    // =========================================================================
    //                                  SENSORS
    // =========================================================================

    public void resetEncoders() {
        m_leftEncoder.setPosition(0);
        m_rightEncoder.setPosition(0);
    }

    public double getLeftPositionMeters() {
        return m_leftEncoder.getPosition();
    }

    public double getRightPositionMeters() {
        return m_rightEncoder.getPosition();
    }

    public double getLeftVelocityMetersPerSec() {
        return m_leftEncoder.getVelocity();
    }

    public double getRightVelocityMetersPerSec() {
        return m_rightEncoder.getVelocity();
    }

    public Distance getAverageDistance() {
        return Meters.of((getLeftPositionMeters() + getRightPositionMeters()) / 2.0);
    }

    public LinearVelocity getAverageVelocity() {
        return MetersPerSecond.of(
            (getLeftVelocityMetersPerSec() + getRightVelocityMetersPerSec()) / 2.0);
    }

    
    
    /** Robot heading, CCW-positive as WPILib expects. NavX getAngle() is CW-positive, so negate it. */
    public Rotation2d getHeading() {
        return Rotation2d.fromDegrees(-m_gyro.getAngle());
    }

    public Pose2d getPose() {
        return m_poseEstimator.getEstimatedPosition();
    }

    /** Reset the gyro and pose estimator together without resetting the encoders. */
    public void resetPose(Pose2d pose) {
        m_gyro.zeroYaw();
        m_gyro.setAngleAdjustment(-pose.getRotation().getDegrees());
        m_poseEstimator.resetPosition(
            getHeading(), getLeftPositionMeters(), getRightPositionMeters(), pose);
    }

    public ChassisSpeeds getChassisSpeeds() {
        return m_kinematics.toChassisSpeeds(
            new DifferentialDriveWheelSpeeds(
                getLeftVelocityMetersPerSec(), getRightVelocityMetersPerSec()));
    }

    /** Drive from a robot-relative ChassisSpeeds (m/s, rad/s). Handy for path following. */
    public void driveRobotRelative(ChassisSpeeds speeds) {
        DifferentialDriveWheelSpeeds wheels = m_kinematics.toWheelSpeeds(speeds);
        setWheelSpeeds(wheels.leftMetersPerSecond, wheels.rightMetersPerSecond);
    }

    @Override
    public void periodic() {
        m_poseEstimator.update(getHeading(), getLeftPositionMeters(), getRightPositionMeters());
        updateVision();
        m_field.setRobotPose(getPose());
    }

    private void updateVision() {
        double yawRateDegPerSec = -m_gyro.getRate();
        boolean spinningTooFast =
            Math.abs(yawRateDegPerSec) > Limelight.kMaxYawRateDegPerSec;

        for (String name : Limelight.kNames) {
            LimelightHelpers.SetRobotOrientation(
                name, getHeading().getDegrees(), yawRateDegPerSec, 0, 0, 0, 0);

            LimelightHelpers.PoseEstimate estimate =
                LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(name);

            if (estimate == null || estimate.tagCount == 0 || spinningTooFast) {
                continue;
            }

            double xyStdDev = Limelight.kVisionBaseStdDevMeters
                * (1.0 + estimate.avgTagDist * estimate.avgTagDist / estimate.tagCount);

            m_poseEstimator.addVisionMeasurement(
                estimate.pose,
                estimate.timestampSeconds,
                VecBuilder.fill(xyStdDev, xyStdDev, 9999999));
        }
    }
}