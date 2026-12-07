// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.
//
// Adapted from Mechanical Advantage's 2026 KitBot SuperstructureConstants.
// Modified for FRC Team 6964 (BearBots), November 2026.

package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;

/**
 * BEARBOTS SUBSYSTEM CONSTANTS TEMPLATE
 *
 * <p>This file holds configuration values for a subsystem.
 *
 * <p>Constants might include motor CAN IDs, gear reductions, current limits, operating voltages,
 * and other fixed values.
 *
 * <p>STUDENTS: Rename this class for your subsystem. For example, IntakeConstants or
 * ShooterConstants.
 *
 * <p>Add only the constants your mechanism actually needs.
 */
public class IntakeConstants {

  // CANBus
  public static final CANBus roboRIOCANBus = CANBus.roboRIO();

  // MOTOR CONFIGURATION
  public static final class IntakePivotMotorConstants {

    public static final int intakePivotMotorCanId = 2;
    public static final int intakePivotFollowerMotorCanId = 3;

    // Apply this same configuration to BOTH intake pivot motors (leader and follower).
    public static final TalonFXConfiguration intakePivotAndFollowerMotorsConfig =
        new TalonFXConfiguration();

    static {
      intakePivotAndFollowerMotorsConfig.MotorOutput.NeutralMode =
          NeutralModeValue.Brake; // Turn on Braking for the intake pivot motor
      intakePivotAndFollowerMotorsConfig.MotorOutput.Inverted =
          InvertedValue.CounterClockwise_Positive; // CounterClockwise_Positive is the CTRE default
      // direction.

      intakePivotAndFollowerMotorsConfig.CurrentLimits.StatorCurrentLimitEnable =
          true; // Enable Stator Current Limiting
      intakePivotAndFollowerMotorsConfig.CurrentLimits.StatorCurrentLimit =
          120.0; // Stator current limit
      intakePivotAndFollowerMotorsConfig.CurrentLimits.SupplyCurrentLimitEnable =
          true; // Enable Supply Current Limiting
      intakePivotAndFollowerMotorsConfig.CurrentLimits.SupplyCurrentLimit =
          40.0; // Supply current limit

      intakePivotAndFollowerMotorsConfig.Slot0.kP = 70.0; // Proportional PID Gain
      intakePivotAndFollowerMotorsConfig.Slot0.kI =
          0.0; // Integral PID Gain - ALMOST ALWAYS LEAVE AT ZERO FOR FRC!
      intakePivotAndFollowerMotorsConfig.Slot0.kD = 10.0; // Derivative PID Gain
      intakePivotAndFollowerMotorsConfig.Slot0.kS = 1.0; // Static Friction Feedforward Gain
      intakePivotAndFollowerMotorsConfig.Slot0.kV = 2.5; // Velocity Feedforward Gain
      intakePivotAndFollowerMotorsConfig.Slot0.kA = 0.0; // Acceleration Feedforward Gain

      intakePivotAndFollowerMotorsConfig.Slot0.kG = 0.3; // Gravity Feedforward Gain
      intakePivotAndFollowerMotorsConfig.Slot0.GravityType =
          GravityTypeValue.Arm_Cosine; // Gravity Feedforward Model based upon a rotating Arm.
      intakePivotAndFollowerMotorsConfig.Slot0.GravityArmPositionOffset =
          0.0; // Arm angle where gravitational torque is the greatest.

      intakePivotAndFollowerMotorsConfig.Feedback.FeedbackRemoteSensorID =
          IntakePivotEncoderConstants.intakePivotEncoderCanId;
      intakePivotAndFollowerMotorsConfig.Feedback.FeedbackSensorSource =
          FeedbackSensorSourceValue.RemoteCANcoder;
      intakePivotAndFollowerMotorsConfig.Feedback.SensorToMechanismRatio =
          1.0; // Since the Cancoder is on the actual intake pivot axis, the ratio is 1 to 1.

      intakePivotAndFollowerMotorsConfig.MotionMagic.MotionMagicCruiseVelocity = 0.5;
      intakePivotAndFollowerMotorsConfig.MotionMagic.MotionMagicAcceleration = 1.0;

      intakePivotAndFollowerMotorsConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
      intakePivotAndFollowerMotorsConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
          100.0 / 360.0; // This means forward limit is 100 degrees
      intakePivotAndFollowerMotorsConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
      intakePivotAndFollowerMotorsConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold =
          0.0 / 360.0;
    }
  }

  public static final class IntakeRollerMotorConstants {

    public static final int intakeRollerMotorCanId = 4;

    public static final TalonFXConfiguration intakeRollerMotorConfig = new TalonFXConfiguration();

    static {
      intakeRollerMotorConfig.MotorOutput.NeutralMode =
          NeutralModeValue.Coast; // Allow intake motor to coast when no powered
      intakeRollerMotorConfig.MotorOutput.Inverted =
          InvertedValue.CounterClockwise_Positive; // CounterClockwise_Positive is the CTRE default
      // direction.

      intakeRollerMotorConfig.CurrentLimits.StatorCurrentLimitEnable =
          true; // Enable Stator Current Limiting
      intakeRollerMotorConfig.CurrentLimits.StatorCurrentLimit = 120.0; // Stator current limit
      intakeRollerMotorConfig.CurrentLimits.SupplyCurrentLimitEnable =
          true; // Enable Supply Current Limiting
      intakeRollerMotorConfig.CurrentLimits.SupplyCurrentLimit = 40.0; // Supply current limit

      intakeRollerMotorConfig.Slot0.kP = 0.0; // Proportional PID Gain
      intakeRollerMotorConfig.Slot0.kI =
          0.0; // Integral PID Gain - ALMOST ALWAYS LEAVE AT ZERO FOR FRC!
      intakeRollerMotorConfig.Slot0.kD = 0.0; // Derivative PID Gain
      intakeRollerMotorConfig.Slot0.kS = 0.0; // Static Friction Feedforward Gain
      intakeRollerMotorConfig.Slot0.kV = 0.0; // Velocity Feedforward Gain
      intakeRollerMotorConfig.Slot0.kA = 0.0; // Acceleration Feedforward Gain

      intakeRollerMotorConfig.Slot0.kG = 0.0; // Roller has no gravity load
      intakeRollerMotorConfig.Slot0.GravityType =
          GravityTypeValue.Elevator_Static; // Roller has no gravity load
    }
  }

  // ENCODER CONFIGURATION

  public static final class IntakePivotEncoderConstants {

    public static final int intakePivotEncoderCanId = 5;

    public static final CANcoderConfiguration intakePivotEncoderConfig =
        new CANcoderConfiguration();

    static {
      intakePivotEncoderConfig.MagnetSensor.SensorDirection =
          SensorDirectionValue.CounterClockwise_Positive;
      intakePivotEncoderConfig.MagnetSensor.MagnetOffset = 0.0;
      intakePivotEncoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint =
          0.5; // Sets the wraparound point to 0.5 rotations (180 degrees), where the encoder
      // reading jumps between +180 and -180 degrees.
    }
  }

  // Intake Pivot Position Enum

  public enum IntakeArmPosition {
    RETRACTED(Degrees.of(0.0)), // CANcoder position associated with retracted position
    EXTENDED(Degrees.of(100.0)), // CANcoder position associated with fully extended position
    TILTED(Degrees.of(45.0));

    public final Angle definedAngle;

    IntakeArmPosition(Angle angleFromEnum) {
      this.definedAngle = angleFromEnum;
    }
  }

  public enum RollerAction {
    INTAKINGFULL(RotationsPerSecond.of(8.0)),
    INTAKINGSLOW(RotationsPerSecond.of(2.0)),
    STOPPED(RotationsPerSecond.of(0.0)),
    REVERSINGFULL(RotationsPerSecond.of(-6.0)),
    REVERSINGSLOW(RotationsPerSecond.of(-2.0));

    public final AngularVelocity chosenAngularVelocity;

    RollerAction(AngularVelocity angularVelocityFromEnum) {
      this.chosenAngularVelocity = angularVelocityFromEnum;
    }
  }

  // OPERATING VOLTAGES
  //
  // Examples only. Adjust for your mechanism.

  // public static final double runningVoltage = 6.0;
  // public static final double stoppingVoltage = 0.0;

}
