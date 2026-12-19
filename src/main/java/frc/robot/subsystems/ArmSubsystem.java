package frc.robot.subsystems;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.PivotConstants;
import java.util.function.DoubleSupplier;

public class ArmSubsystem extends SubsystemBase {
    private static final double kMaxVoltage = 12.0;
    private static final double kManualDeadband = 0.05;
    private static final double kHomingDebounceSeconds = 0.20;

    private final TalonFX m_pivotMotor = new TalonFX(PivotConstants.kMotorId);
    private final MotionMagicVoltage m_pivotPositionRequest = new MotionMagicVoltage(0).withSlot(0);
    private final VoltageOut m_pivotManualRequest = new VoltageOut(0);
    private final NeutralOut m_pivotNeutralRequest = new NeutralOut();

    private final SparkMax m_elevatorMotor =
        new SparkMax(ElevatorConstants.kMotorId, MotorType.kBrushless);
    private final RelativeEncoder m_elevatorEncoder = m_elevatorMotor.getEncoder();

    private final ProfiledPIDController m_elevatorController =
        new ProfiledPIDController(
            ElevatorConstants.kP,
            ElevatorConstants.kI,
            ElevatorConstants.kD,
            new TrapezoidProfile.Constraints(
                ElevatorConstants.kMaxVelocityMetersPerSec,
                ElevatorConstants.kMaxAccelMetersPerSecSq));
    private final SimpleMotorFeedforward m_elevatorFeedforward =
        new SimpleMotorFeedforward(
            ElevatorConstants.kS, ElevatorConstants.kV, ElevatorConstants.kA);

    private boolean m_pivotReady;
    private double m_pivotGoalRotations = PivotConstants.kStartAngleDeg / 360.0;
    private double m_elevatorGoalMeters;
    private double m_previousElevatorSetpointVelocity;
    private double m_previousControlTimestamp = Timer.getFPGATimestamp();
    private boolean m_manualControl;
    private boolean m_homingElevator;
    private boolean m_wasDisabled;
    private double m_manualPivotInput;
    private double m_manualElevatorInput;

    public ArmSubsystem() {
        m_pivotReady = configurePivot();
        if (m_pivotReady) {
            StatusCode status = m_pivotMotor.setPosition(m_pivotGoalRotations);
            if (!status.isOK()) {
                DriverStation.reportError(
                    "Could not seed pivot position: " + status, false);
                m_pivotReady = false;
            }
        }

        SparkMaxConfig elevatorConfig = new SparkMaxConfig();
        elevatorConfig
            .inverted(ElevatorConstants.kInverted)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(ElevatorConstants.kCurrentLimitAmps)
            .voltageCompensation(kMaxVoltage);
        elevatorConfig.encoder
            .positionConversionFactor(ElevatorConstants.kMetersPerMotorRev)
            .velocityConversionFactor(ElevatorConstants.kMetersPerMotorRev / 60.0);
        m_elevatorMotor.configure(
            elevatorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        m_elevatorEncoder.setPosition(ElevatorConstants.kMinHeightMeters);

        m_elevatorController.setTolerance(ElevatorConstants.kToleranceMeters);
        m_elevatorController.reset(
            ElevatorConstants.kMinHeightMeters, 0.0);
        m_elevatorController.setGoal(ElevatorConstants.kMinHeightMeters);
        m_wasDisabled = DriverStation.isDisabled();
    }

    private boolean configurePivot() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.Inverted = PivotConstants.kInverted
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.Feedback.SensorToMechanismRatio = PivotConstants.kGearRatio;
        config.CurrentLimits.StatorCurrentLimit = PivotConstants.kStatorCurrentLimitAmps;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = PivotConstants.kSupplyCurrentLimitAmps;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.Slot0.kP = PivotConstants.kP;
        config.Slot0.kI = PivotConstants.kI;
        config.Slot0.kD = PivotConstants.kD;
        config.Slot0.kS = PivotConstants.kS;
        config.Slot0.kV = PivotConstants.kV;
        config.Slot0.kA = PivotConstants.kA;
        config.MotionMagic.MotionMagicCruiseVelocity =
            PivotConstants.kMaxVelocityDegPerSec / 360.0;
        config.MotionMagic.MotionMagicAcceleration =
            PivotConstants.kMaxAccelDegPerSecSq / 360.0;

        StatusCode status = StatusCode.StatusCodeNotInitialized;
        for (int attempt = 0; attempt < 5; attempt++) {
            status = m_pivotMotor.getConfigurator().apply(config);
            if (status.isOK()) {
                return true;
            }
        }

        DriverStation.reportError("Could not configure pivot motor: " + status, false);
        return false;
    }

    public Command goToCommand(double pivotAngleDeg, double elevatorHeightMeters) {
        return Commands.runOnce(
                () -> setGoals(pivotAngleDeg, elevatorHeightMeters), this)
            .andThen(Commands.waitUntil(this::isAtGoal));
    }

    public Command goToRetractFirstCommand(
            double pivotAngleDeg, double elevatorHeightMeters) {
        return Commands.runOnce(
                () -> setGoals(getPivotAngleDeg(), ElevatorConstants.kMinHeightMeters), this)
            .andThen(Commands.waitUntil(this::isElevatorAtGoal))
            .andThen(Commands.runOnce(
                () -> setGoals(pivotAngleDeg, elevatorHeightMeters), this))
            .andThen(Commands.waitUntil(this::isAtGoal));
    }

    public Command manualControlCommand(
            DoubleSupplier pivotInput, DoubleSupplier elevatorInput) {
        return runEnd(
            () -> {
                m_manualControl = true;
                m_manualPivotInput =
                    MathUtil.applyDeadband(pivotInput.getAsDouble(), kManualDeadband);
                m_manualElevatorInput =
                    MathUtil.applyDeadband(elevatorInput.getAsDouble(), kManualDeadband);
            },
            () -> {
                m_manualControl = false;
                m_manualPivotInput = 0.0;
                m_manualElevatorInput = 0.0;
                resetGoalsToMeasurements();
            });
    }

    public Command homeElevatorCommand() {
        Debouncer stalled = new Debouncer(
            kHomingDebounceSeconds, Debouncer.DebounceType.kRising);

        return Commands.runOnce(
                () -> {
                    m_manualControl = false;
                    m_homingElevator = true;
                    m_elevatorGoalMeters = clampElevatorHeight(getElevatorHeightMeters());
                    m_elevatorController.reset(
                        getElevatorHeightMeters(), getElevatorVelocityMetersPerSec());
                    m_elevatorController.setGoal(m_elevatorGoalMeters);
                },
                this)
            .andThen(Commands.waitUntil(() ->
                getElevatorHeightMeters() <= ElevatorConstants.kMinHeightMeters
                    || stalled.calculate(
                        m_elevatorMotor.getOutputCurrent()
                            >= ElevatorConstants.kHomingStallCurrentAmps)))
            .finallyDo(interrupted -> {
                m_homingElevator = false;
                m_elevatorMotor.stopMotor();
                if (interrupted) {
                    resetGoalsToMeasurements();
                } else {
                    m_elevatorEncoder.setPosition(ElevatorConstants.kMinHeightMeters);
                    m_elevatorGoalMeters = ElevatorConstants.kMinHeightMeters;
                    m_elevatorController.reset(ElevatorConstants.kMinHeightMeters, 0.0);
                    m_elevatorController.setGoal(ElevatorConstants.kMinHeightMeters);
                    m_previousElevatorSetpointVelocity = 0.0;
                }
            });
    }

    public double getPivotAngleDeg() {
        return getPivotPositionRotations() * 360.0;
    }

    public double getPivotVelocityDegPerSec() {
        return m_pivotMotor.getVelocity().getValueAsDouble() * 360.0;
    }

    public double getElevatorHeightMeters() {
        return m_elevatorEncoder.getPosition();
    }

    public double getElevatorVelocityMetersPerSec() {
        return m_elevatorEncoder.getVelocity();
    }

    private double getPivotPositionRotations() {
        return m_pivotMotor.getPosition().getValueAsDouble();
    }

    private void setGoals(double pivotAngleDeg, double elevatorHeightMeters) {
        if (!Double.isFinite(pivotAngleDeg) || !Double.isFinite(elevatorHeightMeters)) {
            DriverStation.reportError("Arm goals must be finite values.", false);
            return;
        }

        m_manualControl = false;
        m_pivotGoalRotations = clampPivotAngle(pivotAngleDeg) / 360.0;
        m_elevatorGoalMeters = clampElevatorHeight(elevatorHeightMeters);
        m_elevatorController.setGoal(m_elevatorGoalMeters);
    }

    private double clampPivotAngle(double angleDeg) {
        return MathUtil.clamp(
            angleDeg, PivotConstants.kMinAngleDeg, PivotConstants.kMaxAngleDeg);
    }

    private double clampElevatorHeight(double heightMeters) {
        return MathUtil.clamp(
            heightMeters, ElevatorConstants.kMinHeightMeters, ElevatorConstants.kMaxHeightMeters);
    }

    private double getPivotGravityVolts(double angleDeg, double elevatorHeightMeters) {
        return (PivotConstants.kGBaseVolts
                + PivotConstants.kGPerMeterVolts * elevatorHeightMeters)
            * Math.cos(Math.toRadians(angleDeg));
    }

    private double getElevatorGravityVolts(double pivotAngleDeg) {
        return ElevatorConstants.kG * Math.sin(Math.toRadians(pivotAngleDeg));
    }

    private boolean isPivotAtGoal() {
        return Math.abs(getPivotAngleDeg() - m_pivotGoalRotations * 360.0)
                <= PivotConstants.kToleranceDeg
            && Math.abs(getPivotVelocityDegPerSec())
                <= PivotConstants.kSettledVelocityDegPerSec;
    }

    private boolean isElevatorAtGoal() {
        return Math.abs(getElevatorHeightMeters() - m_elevatorGoalMeters)
            <= ElevatorConstants.kToleranceMeters;
    }

    private boolean isAtGoal() {
        return isPivotAtGoal() && isElevatorAtGoal();
    }

    private void resetGoalsToMeasurements() {
        m_pivotGoalRotations = clampPivotAngle(getPivotAngleDeg()) / 360.0;
        m_elevatorGoalMeters = clampElevatorHeight(getElevatorHeightMeters());
        m_elevatorController.reset(
            m_elevatorGoalMeters, getElevatorVelocityMetersPerSec());
        m_elevatorController.setGoal(m_elevatorGoalMeters);
        m_previousElevatorSetpointVelocity = getElevatorVelocityMetersPerSec();
    }

    private void stopMotors() {
        m_pivotMotor.setControl(m_pivotNeutralRequest);
        m_elevatorMotor.stopMotor();
    }

    private void updatePivotPositionControl() {
        double angleDeg = getPivotAngleDeg();
        double elevatorHeight = clampElevatorHeight(getElevatorHeightMeters());
        m_pivotMotor.setControl(
            m_pivotPositionRequest
                .withPosition(m_pivotGoalRotations)
                .withFeedForward(getPivotGravityVolts(angleDeg, elevatorHeight)));
    }

    private void updateElevatorPositionControl(double dtSeconds) {
        double heightMeters = getElevatorHeightMeters();
        double pidVolts = m_elevatorController.calculate(heightMeters);
        TrapezoidProfile.State setpoint = m_elevatorController.getSetpoint();
        double acceleration =
            (setpoint.velocity - m_previousElevatorSetpointVelocity) / dtSeconds;
        m_previousElevatorSetpointVelocity = setpoint.velocity;

        double volts = pidVolts
            + m_elevatorFeedforward.calculate(setpoint.velocity, acceleration)
            + getElevatorGravityVolts(getPivotAngleDeg());
        m_elevatorMotor.setVoltage(MathUtil.clamp(volts, -kMaxVoltage, kMaxVoltage));
    }

    private void updateManualControl() {
        double angleDeg = getPivotAngleDeg();
        double heightMeters = clampElevatorHeight(getElevatorHeightMeters());
        double pivotVolts = m_manualPivotInput * PivotConstants.kManualMaxVolts
            + getPivotGravityVolts(angleDeg, heightMeters);
        double elevatorVolts = m_manualElevatorInput * ElevatorConstants.kManualMaxVolts
            + getElevatorGravityVolts(angleDeg);

        if ((angleDeg <= PivotConstants.kMinAngleDeg && pivotVolts < 0.0)
                || (angleDeg >= PivotConstants.kMaxAngleDeg && pivotVolts > 0.0)) {
            pivotVolts = 0.0;
        }
        if ((heightMeters <= ElevatorConstants.kMinHeightMeters && elevatorVolts < 0.0)
                || (heightMeters >= ElevatorConstants.kMaxHeightMeters && elevatorVolts > 0.0)) {
            elevatorVolts = 0.0;
        }

        m_pivotMotor.setControl(
            m_pivotManualRequest.withOutput(
                MathUtil.clamp(pivotVolts, -kMaxVoltage, kMaxVoltage)));
        m_elevatorMotor.setVoltage(
            MathUtil.clamp(elevatorVolts, -kMaxVoltage, kMaxVoltage));
    }

    private void publishTelemetry() {
        SmartDashboard.putNumber("Arm/PivotAngleDeg", getPivotAngleDeg());
        SmartDashboard.putNumber("Arm/PivotVelocityDegPerSec", getPivotVelocityDegPerSec());
        SmartDashboard.putNumber("Arm/PivotGoalDeg", m_pivotGoalRotations * 360.0);
        SmartDashboard.putNumber("Arm/ElevatorHeightM", getElevatorHeightMeters());
        SmartDashboard.putNumber("Arm/ElevatorVelocityMPerSec", getElevatorVelocityMetersPerSec());
        SmartDashboard.putNumber("Arm/ElevatorGoalM", m_elevatorGoalMeters);
        SmartDashboard.putBoolean("Arm/PivotReady", m_pivotReady);
    }

    @Override
    public void periodic() {
        if (DriverStation.isDisabled()) {
            if (!m_wasDisabled) {
                m_homingElevator = false;
                m_manualControl = false;
                resetGoalsToMeasurements();
            }
            m_wasDisabled = true;
            stopMotors();
            publishTelemetry();
            return;
        }

        m_wasDisabled = false;
        if (!m_pivotReady) {
            stopMotors();
            publishTelemetry();
            return;
        }

        double now = Timer.getFPGATimestamp();
        double dtSeconds =
            MathUtil.clamp(now - m_previousControlTimestamp, 0.005, 0.1);
        m_previousControlTimestamp = now;

        if (m_manualControl) {
            updateManualControl();
        } else {
            updatePivotPositionControl();
            if (m_homingElevator) {
                if (getElevatorHeightMeters() <= ElevatorConstants.kMinHeightMeters) {
                    m_elevatorMotor.setVoltage(0.0);
                } else {
                    m_elevatorMotor.setVoltage(ElevatorConstants.kHomingVolts);
                }
            } else {
                updateElevatorPositionControl(dtSeconds);
            }
        }

        publishTelemetry();
    }
}
