// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.
//
// Adapted from Mechanical Advantage's 2026 KitBot SuperstructureIO.
// Modified for FRC Team 6964 (BearBots), November 2026.

package frc.robot.subsystems.intake;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import org.littletonrobotics.junction.AutoLog;

/**
 * BEARBOTS SUBSYSTEM IO TEMPLATE
 *
 * <p>This interface defines how a subsystem communicates with its motors, sensors, and other
 * hardware.
 *
 * <p>It contains two important things:
 *
 * <p>1. INPUTS - Information coming FROM the hardware. 2. METHODS - Operations the subsystem can
 * request.
 *
 * <p>STUDENTS: Rename this interface for your subsystem. For example, IntakeIO or ShooterIO.
 *
 * <p>This template contains two example motors. Rename motor1 and motor2 to describe your actual
 * motors. Add or remove motors and sensors as necessary.
 */

// *******************************************************************

public interface IntakeIO {

  /**
   * HARDWARE INPUTS
   *
   * <p>This class holds measurements from the hardware.
   *
   * <p>AdvantageKit uses @AutoLog to automatically generate a logging-compatible version of this
   * class.
   *
   * <p>STUDENTS: Rename, add, or remove fields to match your subsystem.
   *
   * <p>These are measurements, NOT configuration settings.
   */
  @AutoLog
  public static class IntakeIOInputs {

    // Intake Pivot Motor MEASUREMENTS

    public double intakePivotMotorPositionRad = 0.0; // Motor position in radians
    public double intakePivotMotorVelocityRadPerSec = 0.0; // Motor velocity in radians per second
    public double intakePivotMotorAppliedVolts = 0.0; // Voltage applied to intakePivotMotor
    public double intakePivotMotorSupplyVolts = 0.0; // Supply voltage (V)
    public double intakePivotMotorSupplyCurrentAmps = 0.0; // Supply current (A)
    public double intakePivotMotorStatorCurrentAmps = 0.0; // Stator current (A)
    public double intakePivotMotorTemperatureCelsius = 0.0; // Controller temperature (°C)
    public boolean intakePivotMotorConnected = false; // Communication status

    // Intake Pivot Follower Motor MEASUREMENTS

    public double intakePivotFollowerMotorPositionRad = 0.0; // Motor position in radians
    public double intakePivotFollowerMotorVelocityRadPerSec = 0.0; // Motor velocity rad/s
    public double intakePivotFollowerMotorAppliedVolts = 0.0; // Voltage applied to Pivot Follower
    public double intakePivotFollowerMotorSupplyVolts = 0.0; // Supply voltage (V)
    public double intakePivotFollowerMotorSupplyCurrentAmps = 0.0; // Electrical current in amperes
    public double intakePivotFollowerMotorStatorCurrentAmps = 0.0; // Stator current (A)
    public double intakePivotFollowerMotorTemperatureCelsius = 0.0; // Controller temperature (°C)
    public boolean intakePivotFollowerMotorConnected = false; // Communication status

    // Roller Motor MEASUREMENTS

    public double intakeRollerMotorPositionRad = 0.0; // Motor position in radians
    public double intakeRollerMotorVelocityRadPerSec = 0.0; // Motor velocity in radians per second

    public double intakeRollerMotorAppliedVolts = 0.0; // Voltage applied to intakeRollerMotor
    public double intakeRollerMotorSupplyVolts = 0.0; // Supply voltage (V)
    public double intakeRollerMotorSupplyCurrentAmps = 0.0; // Electrical current in amperes
    public double intakeRollerMotorStatorCurrentAmps = 0.0; // Stator current (A)
    public double intakeRollerMotorTemperatureCelsius = 0.0; // Controller temperature (°C)
    public boolean intakeRollerMotorConnected = false; // Communication status

    // Intake Encoder Measurements

    public double intakePivotEncoderAbsolutePositionRad =
        0.0; // Intake pivot encoder absolute position in radians
    public double intakePivotAngleRad =
        0.0; // Intake angle to show exact position between fully extended and fully retracted.
    public boolean intakePivotEncoderConnected = false; // Communication status
  }

  /**
   * UPDATE INPUTS
   *
   * <p>Called by the subsystem's periodic() method.
   *
   * <p>The hardware implementation fills the inputs object with the latest motor and sensor
   * measurements.
   *
   * <p>The empty default implementation does nothing.
   */
  public default void updateInputs(IntakeIOInputs inputs) {}

  // *******************************************************************

  /**
   * MOTOR CONTROL METHODS
   *
   * <p>These methods allow the subsystem to request particular voltages, velocities, and Angle for
   * each motor.
   *
   * <p>The actual hardware implementation contains the code that sends these requests to the
   * motors.
   *
   * <p>STUDENTS: Rename these methods for your actual mechanism. Add or remove methods as needed.
   */

  // Directly request a voltage for intake pivot motor (useful for troubleshooting)
  public default void setIntakePivotMotorVoltage(double requestedVolts) {}

  // Directly request a voltage for intake roller motor (useful for troubleshooting)
  public default void setIntakeRollerMotorVoltage(double requestedVolts) {}

  // Request a target velocity for intake roller motor
  public default void setIntakeRollerMotorAngularVelocity(
      AngularVelocity requestedAngularVelocity) {}

  // Request a target angle for the intake pivot
  public default void setIntakePivotArmAngle(Angle requestedAngle) {}
}
