// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.FeetPerSecond;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;

import edu.wpi.first.math.util.Units;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }

  public static class Limelight {
    public static final String[] kNames = {"limelight-front"};
    public static final double kVisionBaseStdDevMeters = 0.5;
    public static final double kMaxYawRateDegPerSec = 720.0;
  }

  public static class DriveConstants {
    public static final int kLeftMotorId = 1;   
    public static final int kRightMotorId = 2;

    public static final boolean kLeftInverted = false;
    public static final boolean kRightInverted = true; // flip if robot drives backwards

    public static final int kCurrentLimitAmps = 20; // May need to be lowered.
    public static final double kNominalVoltage = 12.0;

    public static final double kGearRatio = 11.4285714286;  
    public static final double kWheelDiameterMeters = Units.inchesToMeters(3.0);
    public static final double kWheelCircumferenceMeters = Math.PI * kWheelDiameterMeters;
    public static final double kTrackWidthMeters = Units.inchesToMeters(21.0); // Center of wheels

    // Helper constants. Could you WPILib's built-in conversions, but I dont want to deal with that rn.
    public static final double kPositionConversion = kWheelCircumferenceMeters / kGearRatio; // rot -> m
    public static final double kVelocityConversion = kPositionConversion / 60.0;              // RPM -> m/s

    // Driver tuning
    public static final double kMaxSpeedMetersPerSec = MetersPerSecond.convertFrom(6.501, FeetPerSecond); //Currently assumes freespeeding.
    public static final double kDeadband = 0.05;

    // LEFT side: PID + feedforward
    public static final double kLeftP = 0.1;
    public static final double kLeftI = 0.0;
    public static final double kLeftD = 0.0;
    // Feedforward in volts. Needs copied from SysId. These are no bueno rn.
    public static final double kLeftS = 0.10;  // V
    public static final double kLeftV = 2.30;  // V / (m/s)
    public static final double kLeftA = 0.00;  // V / (m/s^2)

    // RIGHT side: PID + feedforward
    public static final double kRightP = 0.1;
    public static final double kRightI = 0.0;
    public static final double kRightD = 0.0;
    // Feedforward in volts. Needs copied from SysId. These are no bueno rn.
    public static final double kRightS = 0.10; // V
    public static final double kRightV = 2.30; // V / (m/s)
    public static final double kRightA = 0.00; // V / (m/s^2)

    // SysId (Copied from SysId example, may need to be tuned)
    public static final double kSysIdRampRateVoltsPerSec = 0.5; // quasistatic ramp (keep gentle)
    public static final double kSysIdStepVolts = 4.0;           // dynamic step voltage
    public static final double kSysIdTimeoutSec = 4.0;          // max duration of each test
  }
}
