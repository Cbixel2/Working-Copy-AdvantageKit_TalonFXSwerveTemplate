// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.
//
// Adapted from Mechanical Advantage's 2026 KitBot SuperstructureIOTalonFX.
// Modified for FRC Team 6964 (BearBots), November 2026.

package frc.robot.subsystems.intake;

import static frc.robot.util.PhoenixUtil.tryUntilOk;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

/**
 * BEARBOTS SUBSYSTEM IO TALON FX TEMPLATE
 *
 * <p>This class communicates with two real TalonFX motor controllers using CTRE Phoenix 6.
 *
 * <p>TalonFX controllers are used with motors including the Falcon 500, Kraken X44, and Kraken X60.
 *
 * <p>This class implements IntakeIO.
 *
 * <p>STUDENTS: Rename this class for your subsystem. For example, IntakeIOTalonFX or
 * ShooterIOTalonFX.
 *
 * <p>Replace motor1 and motor2 with descriptive names. Configure both motors for your actual
 * mechanism.
 */

// *******************************************************************

public class IntakeIOTalonFX implements IntakeIO {

  // MOTOR CONTROLLER OBJECTS
  //
  // These references will hold the three TalonFX objects.
  // The objects are created in the constructor.

  private final TalonFX intakePivotMotor;
  private final TalonFX intakeRollerMotor;
  private final TalonFX intakePivotFollowerMotor;
  private final CANcoder intakePivotEncoder;

  // intakePivotMotor STATUS SIGNALS These hold references to CTRE status signals.  We use them to
  // retrieve measurements from motor 1.

  private final StatusSignal<Angle> intakePivotMotorPositionRot;
  private final StatusSignal<AngularVelocity> intakePivotMotorVelocityRotPerSec;
  private final StatusSignal<Voltage> intakePivotMotorAppliedVolts;
  private final StatusSignal<Voltage> intakePivotMotorSupplyVolts;
  private final StatusSignal<Current> intakePivotMotorSupplyCurrentAmps;
  private final StatusSignal<Current> intakePivotMotorStatorCurrentAmps;
  private final StatusSignal<Temperature> intakePivotMotorTemperatureCelsius;

  // intakePivotFollowerMotor STATUS SIGNALS

  private final StatusSignal<Angle> intakePivotFollowerMotorPositionRot;
  private final StatusSignal<AngularVelocity> intakePivotFollowerMotorVelocityRotPerSec;
  private final StatusSignal<Voltage> intakePivotFollowerMotorAppliedVolts;
  private final StatusSignal<Voltage> intakePivotFollowerMotorSupplyVolts;
  private final StatusSignal<Current> intakePivotFollowerMotorSupplyCurrentAmps;
  private final StatusSignal<Current> intakePivotFollowerMotorStatorCurrentAmps;
  private final StatusSignal<Temperature> intakePivotFollowerMotorTemperatureCelsius;

  // intakeRollerMotor STATUS SIGNALS

  private final StatusSignal<Angle> intakeRollerMotorPositionRot;
  private final StatusSignal<AngularVelocity> intakeRollerMotorVelocityRotPerSec;
  private final StatusSignal<Voltage> intakeRollerMotorAppliedVolts;
  private final StatusSignal<Voltage> intakeRollerMotorSupplyVolts;
  private final StatusSignal<Current> intakeRollerMotorSupplyCurrentAmps;
  private final StatusSignal<Current> intakeRollerMotorStatorCurrentAmps;
  private final StatusSignal<Temperature> intakeRollerMotorTemperatureCelsius;

  // INTAKE PIVOT ENCODER STATUS SIGNALS
  private final StatusSignal<Angle> intakePivotEncoderAbsolutePositionRot;

  // VOLTAGE CONTROL REQUEST
  //
  // This object is used to request a particular
  // voltage from either motor controller.

  private final VoltageOut voltageRequest = new VoltageOut(0.0);
  private final VelocityVoltage angularVelocityRequest = new VelocityVoltage(0.0);
  private final MotionMagicVoltage armAngleRequest = new MotionMagicVoltage(0.0);
  /**
   * CONSTRUCTOR
   *
   * <p>Called when the hardware implementation is created.
   *
   * <p>Receives: - The CAN bus on which the motors are connected. - The CAN ID of each motor. - The
   * configuration for each motor.
   *
   * <p>STUDENTS: Supply the actual CAN IDs and appropriate configurations when creating this object
   * in the robot program.
   *
   * <p>Configurations include choices such as current limits, inversion, and brake/coast behavior.
   */
  public IntakeIOTalonFX(
      CANBus canBus,
      int intakePivotMotorCanId,
      int intakePivotFollowerMotorCanId,
      int intakeRollerMotorCanId,
      int intakePivotEncoderCanId,
      TalonFXConfiguration intakePivotMotorConfig,
      TalonFXConfiguration intakePivotFollowerMotorConfig,
      TalonFXConfiguration intakeRollerMotorConfig,
      CANcoderConfiguration intakePivotEncoderConfig) {

    // CREATE THE TWO TALON FX OBJECTS

    intakePivotMotor = new TalonFX(intakePivotMotorCanId, canBus);
    intakePivotFollowerMotor = new TalonFX(intakePivotFollowerMotorCanId, canBus);
    intakeRollerMotor = new TalonFX(intakeRollerMotorCanId, canBus);
    intakePivotEncoder = new CANcoder(intakePivotEncoderCanId, canBus);

    // GET INTAKE PIVOT MOTOR STATUS SIGNALS

    intakePivotMotorPositionRot = intakePivotMotor.getPosition();
    intakePivotMotorVelocityRotPerSec = intakePivotMotor.getVelocity();
    intakePivotMotorAppliedVolts = intakePivotMotor.getMotorVoltage();
    intakePivotMotorSupplyCurrentAmps = intakePivotMotor.getSupplyCurrent();
    intakePivotMotorStatorCurrentAmps = intakePivotMotor.getStatorCurrent();
    intakePivotMotorSupplyVolts = intakePivotMotor.getSupplyVoltage();
    intakePivotMotorTemperatureCelsius = intakePivotMotor.getDeviceTemp();

    // GET INTAKE PIVOT FOLLOWER MOTOR STATUS SIGNALS

    intakePivotFollowerMotorPositionRot = intakePivotFollowerMotor.getPosition();
    intakePivotFollowerMotorVelocityRotPerSec = intakePivotFollowerMotor.getVelocity();
    intakePivotFollowerMotorAppliedVolts = intakePivotFollowerMotor.getMotorVoltage();
    intakePivotFollowerMotorSupplyCurrentAmps = intakePivotFollowerMotor.getSupplyCurrent();
    intakePivotFollowerMotorStatorCurrentAmps = intakePivotFollowerMotor.getStatorCurrent();
    intakePivotFollowerMotorSupplyVolts = intakePivotFollowerMotor.getSupplyVoltage();
    intakePivotFollowerMotorTemperatureCelsius = intakePivotFollowerMotor.getDeviceTemp();

    // GET ROLLER MOTOR STATUS SIGNALS

    intakeRollerMotorPositionRot = intakeRollerMotor.getPosition();
    intakeRollerMotorVelocityRotPerSec = intakeRollerMotor.getVelocity();
    intakeRollerMotorAppliedVolts = intakeRollerMotor.getMotorVoltage();
    intakeRollerMotorSupplyCurrentAmps = intakeRollerMotor.getSupplyCurrent();
    intakeRollerMotorStatorCurrentAmps = intakeRollerMotor.getStatorCurrent();
    intakeRollerMotorSupplyVolts = intakeRollerMotor.getSupplyVoltage();
    intakeRollerMotorTemperatureCelsius = intakeRollerMotor.getDeviceTemp();

    // Get Intake pivot encoder status signal
    intakePivotEncoderAbsolutePositionRot = intakePivotEncoder.getAbsolutePosition();

    // APPLY MOTOR and Encoder CONFIGURATIONS
    //
    // tryUntilOk retries applying a configuration
    // if the motor controller does not respond successfully.

    tryUntilOk(5, () -> intakePivotMotor.getConfigurator().apply(intakePivotMotorConfig, 0.25));
    tryUntilOk(
        5,
        () ->
            intakePivotFollowerMotor.getConfigurator().apply(intakePivotFollowerMotorConfig, 0.25));
    tryUntilOk(5, () -> intakeRollerMotor.getConfigurator().apply(intakeRollerMotorConfig, 0.25));
    tryUntilOk(5, () -> intakePivotEncoder.getConfigurator().apply(intakePivotEncoderConfig, 0.25));

    intakePivotFollowerMotor.setControl(
        new Follower(intakePivotMotor.getDeviceID(), MotorAlignmentValue.Opposed));

    // STATUS SIGNAL UPDATE FREQUENCY
    //
    // Request updated motor measurements at 50 Hz.

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0,
        intakePivotMotorPositionRot,
        intakePivotMotorVelocityRotPerSec,
        intakePivotMotorAppliedVolts,
        intakePivotMotorSupplyCurrentAmps,
        intakePivotMotorStatorCurrentAmps,
        intakePivotMotorSupplyVolts,
        intakePivotMotorTemperatureCelsius,
        intakePivotFollowerMotorPositionRot,
        intakePivotFollowerMotorVelocityRotPerSec,
        intakePivotFollowerMotorAppliedVolts,
        intakePivotFollowerMotorSupplyCurrentAmps,
        intakePivotFollowerMotorStatorCurrentAmps,
        intakePivotFollowerMotorSupplyVolts,
        intakePivotFollowerMotorTemperatureCelsius,
        intakeRollerMotorPositionRot,
        intakeRollerMotorVelocityRotPerSec,
        intakeRollerMotorAppliedVolts,
        intakeRollerMotorSupplyCurrentAmps,
        intakeRollerMotorStatorCurrentAmps,
        intakeRollerMotorSupplyVolts,
        intakeRollerMotorTemperatureCelsius,
        intakePivotEncoderAbsolutePositionRot);

    // Reduce unnecessary CAN bus traffic.

    ParentDevice.optimizeBusUtilizationForAll(
        intakePivotMotor, intakePivotFollowerMotor, intakeRollerMotor, intakePivotEncoder);
  }

  /**
   * UPDATE INPUTS
   *
   * <p>Called by Intake.periodic().
   *
   * <p>Retrieves the latest measurements from both motors. Copies those values into the inputs
   * object.
   *
   * <p>AdvantageKit can then log these measurements.
   */
  @Override
  public void updateInputs(IntakeIOInputs inputs) {

    // REFRESH BOTH MOTORS' STATUS SIGNALS

    BaseStatusSignal.refreshAll(
        intakePivotMotorPositionRot,
        intakePivotMotorVelocityRotPerSec,
        intakePivotMotorAppliedVolts,
        intakePivotMotorSupplyCurrentAmps,
        intakePivotMotorStatorCurrentAmps,
        intakePivotMotorSupplyVolts,
        intakePivotMotorTemperatureCelsius,
        intakePivotFollowerMotorPositionRot,
        intakePivotFollowerMotorVelocityRotPerSec,
        intakePivotFollowerMotorAppliedVolts,
        intakePivotFollowerMotorSupplyCurrentAmps,
        intakePivotFollowerMotorStatorCurrentAmps,
        intakePivotFollowerMotorSupplyVolts,
        intakePivotFollowerMotorTemperatureCelsius,
        intakeRollerMotorPositionRot,
        intakeRollerMotorVelocityRotPerSec,
        intakeRollerMotorAppliedVolts,
        intakeRollerMotorSupplyCurrentAmps,
        intakeRollerMotorStatorCurrentAmps,
        intakeRollerMotorSupplyVolts,
        intakeRollerMotorTemperatureCelsius,
        intakePivotEncoderAbsolutePositionRot);

    // PIVOT MOTOR MEASUREMENTS

    inputs.intakePivotMotorConnected =
        BaseStatusSignal.isAllGood(
            intakePivotMotorPositionRot,
            intakePivotMotorVelocityRotPerSec,
            intakePivotMotorAppliedVolts,
            intakePivotMotorSupplyCurrentAmps,
            intakePivotMotorStatorCurrentAmps,
            intakePivotMotorSupplyVolts,
            intakePivotMotorTemperatureCelsius);

    inputs.intakePivotMotorPositionRad =
        Units.rotationsToRadians(intakePivotMotorPositionRot.getValueAsDouble());

    inputs.intakePivotMotorVelocityRadPerSec =
        Units.rotationsToRadians(intakePivotMotorVelocityRotPerSec.getValueAsDouble());

    inputs.intakePivotMotorAppliedVolts = intakePivotMotorAppliedVolts.getValueAsDouble();
    inputs.intakePivotMotorSupplyCurrentAmps = intakePivotMotorSupplyCurrentAmps.getValueAsDouble();
    inputs.intakePivotMotorStatorCurrentAmps = intakePivotMotorStatorCurrentAmps.getValueAsDouble();
    inputs.intakePivotMotorSupplyVolts = intakePivotMotorSupplyVolts.getValueAsDouble();
    inputs.intakePivotMotorTemperatureCelsius =
        intakePivotMotorTemperatureCelsius.getValueAsDouble();

    // FOLLOWER MOTOR MEASUREMENTS

    inputs.intakePivotFollowerMotorConnected =
        BaseStatusSignal.isAllGood(
            intakePivotFollowerMotorPositionRot,
            intakePivotFollowerMotorVelocityRotPerSec,
            intakePivotFollowerMotorAppliedVolts,
            intakePivotFollowerMotorSupplyCurrentAmps,
            intakePivotFollowerMotorStatorCurrentAmps,
            intakePivotFollowerMotorSupplyVolts,
            intakePivotFollowerMotorTemperatureCelsius);

    inputs.intakePivotFollowerMotorPositionRad =
        Units.rotationsToRadians(intakePivotFollowerMotorPositionRot.getValueAsDouble());

    inputs.intakePivotFollowerMotorVelocityRadPerSec =
        Units.rotationsToRadians(intakePivotFollowerMotorVelocityRotPerSec.getValueAsDouble());

    inputs.intakePivotFollowerMotorAppliedVolts =
        intakePivotFollowerMotorAppliedVolts.getValueAsDouble();
    inputs.intakePivotFollowerMotorSupplyCurrentAmps =
        intakePivotFollowerMotorSupplyCurrentAmps.getValueAsDouble();
    inputs.intakePivotFollowerMotorStatorCurrentAmps =
        intakePivotFollowerMotorStatorCurrentAmps.getValueAsDouble();
    inputs.intakePivotFollowerMotorSupplyVolts =
        intakePivotFollowerMotorSupplyVolts.getValueAsDouble();
    inputs.intakePivotFollowerMotorTemperatureCelsius =
        intakePivotFollowerMotorTemperatureCelsius.getValueAsDouble();

    // ROLLER MOTOR MEASUREMENTS

    inputs.intakeRollerMotorConnected =
        BaseStatusSignal.isAllGood(
            intakeRollerMotorPositionRot,
            intakeRollerMotorVelocityRotPerSec,
            intakeRollerMotorAppliedVolts,
            intakeRollerMotorSupplyCurrentAmps,
            intakeRollerMotorStatorCurrentAmps,
            intakeRollerMotorSupplyVolts,
            intakeRollerMotorTemperatureCelsius);

    inputs.intakeRollerMotorPositionRad =
        Units.rotationsToRadians(intakeRollerMotorPositionRot.getValueAsDouble());

    inputs.intakeRollerMotorVelocityRadPerSec =
        Units.rotationsToRadians(intakeRollerMotorVelocityRotPerSec.getValueAsDouble());

    inputs.intakeRollerMotorAppliedVolts = intakeRollerMotorAppliedVolts.getValueAsDouble();
    inputs.intakeRollerMotorSupplyCurrentAmps =
        intakeRollerMotorSupplyCurrentAmps.getValueAsDouble();

    inputs.intakeRollerMotorStatorCurrentAmps =
        intakeRollerMotorStatorCurrentAmps.getValueAsDouble();
    inputs.intakeRollerMotorSupplyVolts = intakeRollerMotorSupplyVolts.getValueAsDouble();
    inputs.intakeRollerMotorTemperatureCelsius =
        intakeRollerMotorTemperatureCelsius.getValueAsDouble();

    // Intake Pivot Encoder Measurements

    inputs.intakePivotEncoderConnected =
        BaseStatusSignal.isAllGood(intakePivotEncoderAbsolutePositionRot);
    inputs.intakePivotEncoderAbsolutePositionRad =
        Units.rotationsToRadians(intakePivotEncoderAbsolutePositionRot.getValueAsDouble());
  }

  // *******************************************************************

  /**
   * MOTOR CONTROL METHODS
   *
   * <p>These implement the methods declared in IntakeIO.java.
   *
   * <p>The subsystem requests a voltage. Phoenix 6 sends that request to the actual motor.
   *
   * <p>STUDENTS: Rename these methods to describe your mechanism.
   */

  // Request a voltage for intake pivot motor.

  @Override
  public void setIntakePivotMotorVoltage(double volts) {
    intakePivotMotor.setControl(voltageRequest.withOutput(volts));
  }

  // Request a voltage for intake roller motor.

  @Override
  public void setIntakeRollerMotorVoltage(double volts) {
    intakeRollerMotor.setControl(voltageRequest.withOutput(volts));
  }

  // Request a target angular velocity for intake roller motor.

  @Override
  public void setIntakeRollerMotorAngularVelocity(AngularVelocity angularVelocity) {
    intakeRollerMotor.setControl(angularVelocityRequest.withVelocity(angularVelocity));
  }

  @Override
  public void setIntakePivotArmAngle(Angle requestedArmAngle) {
    intakePivotMotor.setControl(armAngleRequest.withPosition(requestedArmAngle));
  }
}
