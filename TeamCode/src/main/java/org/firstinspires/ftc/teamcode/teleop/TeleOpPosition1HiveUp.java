/*
 * MIT License
 * Copyright (c) [2026] [Base 10 Assets, LLC]
 */

package org.firstinspires.ftc.teamcode.teleop;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "TeleOp Position 1 Hive Up", group = "ERROR404")
//@Disabled
public class TeleOpPosition1HiveUp extends OpMode {

    // Declare OpMode members.
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx pollenLauncher = null;
    private DcMotorEx nectarLauncher = null;
    private DcMotor leftIntake = null;
    private DcMotor rightIntake = null;

    // Declare gate servos
    private Servo nectarGate = null;
    private Servo pollenGate = null;

    // Flower servos (mounted on opposite sides, mechanically linked)
    private Servo flower1 = null;
    private Servo flower2 = null;

    // Voltage sensor
    private VoltageSensor batteryVoltageSensor = null;

    // Base target speeds
    private static final int BASE_NECTAR_TARGET_VELOCITY = 1325;
    private static final int BASE_POLLEN_TARGET_VELOCITY = 1200;

    // Pollen Gate Positions
    private static final double POLLEN_GATE_CLOSED = 0.0;
    private static final double POLLEN_GATE_OPEN = 0.3;

    // Nectar Gate Positions
    private static final double NECTAR_GATE_CLOSED = 0.0;
    private static final double NECTAR_GATE_OPEN = 0.3;

    // Flower Servo Positions (shared by flower1 and flower2)
    private static final double FLOWER_UP = 0.0;
    private static final double FLOWER_DOWN = 0.47;

    // Launcher PIDF Tuning Constants
    private static final double LAUNCHER_P = 40.0;
    private static final double LAUNCHER_I = 0.0;
    private static final double LAUNCHER_D = 0.0;
    private static final double LAUNCHER_F = 12.5;

    // Internal state variables
    private double leftFrontPower;
    private double rightFrontPower;
    private double leftBackPower;
    private double rightBackPower;

    // Intake power variable
    private double intakePower;

    // Voltage reduction tracking
    private double velocityReduction = 0.0;

    // Intake toggle variables
    private boolean leftBumperWasPressed = false;
    private boolean intakeForwardOn = false;

    private boolean rightBumperWasPressed = false;
    private boolean intakeReverseOn = false;

    // Gate state tracking
    private boolean nectarAtSpeed = false;
    private boolean pollenAtSpeed = false;

    /*
     * Code to run ONCE when the driver hits INIT
     */
    @Override
    public void init() {

        // ==========================================
        // CONTROL HUB MOTORS & SERVOS
        // ==========================================
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        leftIntake = hardwareMap.get(DcMotor.class, "left_intake");
        nectarLauncher = hardwareMap.get(DcMotorEx.class, "nectar_launcher");

        nectarGate = hardwareMap.get(Servo.class, "nectar_gate");
        nectarGate.setDirection(Servo.Direction.REVERSE);

        // Flower Servos
        // flower2 - Control Hub Servo Port 3
        // flower1 - mounted on the opposite side, so it is REVERSED.
        // Both always receive the same position so they move together.
        flower1 = hardwareMap.get(Servo.class, "flower1");
        flower2 = hardwareMap.get(Servo.class, "flower2");
        flower1.setDirection(Servo.Direction.REVERSE);
        flower2.setDirection(Servo.Direction.FORWARD);
        setFlowerPosition(FLOWER_UP);

        // ==========================================
        // EXPANSION HUB MOTORS & SERVOS
        // ==========================================
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        rightIntake = hardwareMap.get(DcMotor.class, "right_intake");
        pollenLauncher = hardwareMap.get(DcMotorEx.class, "pollen_launcher");

        pollenGate = hardwareMap.get(Servo.class, "pollen_gate");

        // Voltage Sensor
        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        // Drivetrain direction setup
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        // Intake direction setup
        leftIntake.setDirection(DcMotor.Direction.FORWARD);
        rightIntake.setDirection(DcMotor.Direction.REVERSE);

        // Launcher direction setup
        nectarLauncher.setDirection(DcMotor.Direction.REVERSE);
        pollenLauncher.setDirection(DcMotor.Direction.FORWARD);

        // Brake behavior
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);

        leftIntake.setZeroPowerBehavior(BRAKE);
        rightIntake.setZeroPowerBehavior(BRAKE);

        pollenLauncher.setZeroPowerBehavior(BRAKE);
        nectarLauncher.setZeroPowerBehavior(BRAKE);

        // Configure launcher motors to use encoders
        pollenLauncher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarLauncher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Launcher PIDF tuning
        pollenLauncher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(
                        LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, LAUNCHER_F));

        nectarLauncher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(
                        LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, LAUNCHER_F));

        // Close gates on initialization
        nectarGate.setPosition(NECTAR_GATE_CLOSED);
        pollenGate.setPosition(POLLEN_GATE_CLOSED);

        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void loop() {

        // ==========================================
        // DRIVETRAIN CONTROL
        // ==========================================
        mecanumDrive(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x
        );

        // ==========================================
        // FLOWER SERVO CONTROL (flower1 + flower2 together)
        // D-pad DOWN or B = DOWN
        // D-pad UP or Y = UP
        // ==========================================
        if (gamepad1.dpad_down || gamepad1.b) {
            setFlowerPosition(FLOWER_DOWN);
        }
        else if (gamepad1.dpad_up || gamepad1.y) {
            setFlowerPosition(FLOWER_UP);
        }

        // ==========================================
        // BATTERY VOLTAGE
        // ==========================================
        double currentVoltage = batteryVoltageSensor.getVoltage();

        // ==========================================
        // STABLE VOLTAGE COMPENSATION
        // ==========================================
        if (gamepad1.left_trigger <= 0.5 &&
                gamepad1.right_trigger <= 0.5) {

            double voltageProportion = Range.clip(
                    (currentVoltage - 12.0) / (14.5 - 12.0),
                    0.0,
                    1.0
            );

            velocityReduction = voltageProportion * 50.0;
        }

        // Calculate adjusted target velocities
        int adjustedNectarTarget =
                (int) Math.round(
                        BASE_NECTAR_TARGET_VELOCITY - velocityReduction);

        int adjustedPollenTarget =
                (int) Math.round(
                        BASE_POLLEN_TARGET_VELOCITY - velocityReduction);

        // Dynamic gate velocity thresholds
        double nectarMinGateVel = adjustedNectarTarget * 0.90;
        double pollenMinGateVel = adjustedPollenTarget * 0.90;

        // Launch control
        launch(
                adjustedNectarTarget,
                adjustedPollenTarget,
                nectarMinGateVel,
                pollenMinGateVel
        );

        // ==========================================
        // INTAKE TOGGLE LOGIC
        // LEFT BUMPER = FORWARD
        // RIGHT BUMPER = REVERSE
        // ==========================================
        boolean leftBumperPressed = gamepad1.left_bumper;

        if (leftBumperPressed && !leftBumperWasPressed) {
            intakeForwardOn = !intakeForwardOn;

            if (intakeForwardOn) {
                intakeReverseOn = false;
            }
        }

        leftBumperWasPressed = leftBumperPressed;

        boolean rightBumperPressed = gamepad1.right_bumper;

        if (rightBumperPressed && !rightBumperWasPressed) {
            intakeReverseOn = !intakeReverseOn;

            if (intakeReverseOn) {
                intakeForwardOn = false;
            }
        }

        rightBumperWasPressed = rightBumperPressed;

        // Calculate intake power
        if (intakeForwardOn) {
            intakePower = 1.0;
        }
        else if (intakeReverseOn) {
            intakePower = -1.0;
        }
        else {
            intakePower = 0.0;
        }

        // Write power to intake motors
        leftIntake.setPower(intakePower);
        rightIntake.setPower(intakePower);

        // ==========================================
        // TELEMETRY
        // ==========================================
        telemetry.addData(
                "Battery Voltage",
                "%.2f V",
                currentVoltage
        );

        telemetry.addData(
                "Velocity Reduction",
                "-%.1f RPM",
                velocityReduction
        );

        telemetry.addData(
                "Target Vels",
                "nectar (%d), pollen (%d)",
                adjustedNectarTarget,
                adjustedPollenTarget
        );

        telemetry.addData(
                "Launcher Vels",
                "nectar (%.0f), pollen (%.0f)",
                nectarLauncher.getVelocity(),
                pollenLauncher.getVelocity()
        );
    }

    // ==========================================
    // FLOWER - moves both servos together
    // ==========================================
    private void setFlowerPosition(double position) {
        flower1.setPosition(position);
        flower2.setPosition(position);
    }

    // ==========================================
    // MECANUM DRIVE
    // ==========================================
    private void mecanumDrive(
            double forward,
            double strafe,
            double rotate) {

        leftFrontPower = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower = forward - strafe + rotate;
        rightBackPower = forward + strafe - rotate;

        double max = Math.max(
                Math.abs(leftFrontPower),
                Math.abs(rightFrontPower)
        );

        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    // ==========================================
    // LAUNCHER CONTROL
    // ==========================================
    private void launch(
            int nectarTarget,
            int pollenTarget,
            double nectarMinGate,
            double pollenMinGate) {

        // Nectar Launcher & Gate - Left Trigger
        if (gamepad1.left_trigger > 0.5) {

            nectarLauncher.setVelocity(nectarTarget);

            if (nectarLauncher.getVelocity() >= nectarMinGate) {
                nectarAtSpeed = true;
            }

            if (nectarAtSpeed) {
                nectarGate.setPosition(NECTAR_GATE_OPEN);
            } else {
                nectarGate.setPosition(NECTAR_GATE_CLOSED);
            }

        } else {
            nectarLauncher.setVelocity(0);
            nectarGate.setPosition(NECTAR_GATE_CLOSED);
            nectarAtSpeed = false;
        }

        // Pollen Launcher & Gate - Right Trigger
        if (gamepad1.right_trigger > 0.5) {

            pollenLauncher.setVelocity(pollenTarget);

            if (pollenLauncher.getVelocity() >= pollenMinGate) {
                pollenAtSpeed = true;
            }

            if (pollenAtSpeed) {
                pollenGate.setPosition(POLLEN_GATE_OPEN);
            } else {
                pollenGate.setPosition(POLLEN_GATE_CLOSED);
            }

        } else {
            pollenLauncher.setVelocity(0);
            pollenGate.setPosition(POLLEN_GATE_CLOSED);
            pollenAtSpeed = false;
        }
    }
}