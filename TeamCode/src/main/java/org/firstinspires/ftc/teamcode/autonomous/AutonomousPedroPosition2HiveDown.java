/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:
 *
 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.
 *
 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode.autonomous;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

// CHECK THIS IMPORT: it must point to your team's Pedro Pathing Constants class
// (look inside the "pedro" folder). If it is red, click it and press Option + Enter.
import org.firstinspires.ftc.teamcode.pedro.Constants;

/*
 * POSITION 2 - Starting on the side WITHOUT the nectar.
 *
 * 1. INIT:  pollen gate closes, flower goes up (0) and stays up.
 * 2. START: wait START_DELAY seconds (time for the alliance partner to tip the hive).
 * 3. Fire pollen for POLLEN_FIRE_DURATION seconds (robot holds position).
 * 4. Drive the Pedro Pathing route (paths 1-18 below).
 */
@Autonomous(name = "Pedro Position 2 Hive Down", group = "ERROR404")
//@Disabled
public class AutonomousPedroPosition2HiveDown extends LinearOpMode {

    // ==========================================
    // HARDWARE (drive motors are run by Pedro Pathing)
    // ==========================================
    private Follower follower;
    private DcMotorEx pollenLauncher = null;
    private Servo pollenGate = null;
    private Servo flower1 = null;
    private Servo flower2 = null;

    // ==========================================
    // TUNING VARIABLES
    // ==========================================
    public final double START_DELAY = 0.0;            // Seconds to wait before firing (tune at practice)

    public final int POLLEN_TARGET_VELOCITY = 1200;
    public final double POLLEN_MIN_GATE_VELOCITY = POLLEN_TARGET_VELOCITY * 0.90;
    public final double POLLEN_FIRE_DURATION = 4.0;   // Seconds to fire pollen balls

    public final double POLLEN_GATE_CLOSED = 0.0;
    public final double POLLEN_GATE_OPEN = 0.3;
    public final double FLOWER_UP = 0.0;

    // ==========================================
    // FIELD POSES (inches, heading in degrees)
    // ==========================================
    private final PoseFactory p = PoseFactory.degrees();

    // The start pose MUST match where the robot is actually placed on the field.
    // NOTE: y = 8.47 puts the center less than 9" from the wall. Measure on the field.
    private final Pose start   = p.of(82.6525, 8.4746, -90);
    private final Pose point1  = p.of(82.5,   33,      -90);
    private final Pose point2  = p.of(94.5,   33,      -90);
    private final Pose point3  = p.of(94.5,   7.5,     -90);  // old paths 3, 4, 5 merged (same straight line)
    private final Pose point4  = p.of(94.5,   32.5,    -90);
    private final Pose point5  = p.of(82,     32.5,    -90);
    private final Pose point6  = p.of(82.5,   9.5,     -90);
    private final Pose point7  = p.of(82,     32.5,    -90);
    private final Pose point8  = p.of(116,    33,      0);    // turns from -90 to 0 while driving
    private final Pose point9  = p.of(115,    94.5,    0);
    private final Pose point10 = p.of(128.5,  94,      0);
    private final Pose point11 = p.of(134.5,  94.5,    0);
    private final Pose point12 = p.of(129,    94,      0);
    private final Pose point13 = p.of(115,    94.5,    0);
    private final Pose point14 = p.of(116,    33,      -90);  // turns from 0 to -90 while driving
    private final Pose point15 = p.of(116.5,  26,      -90);
    private final Pose point16 = p.of(116.2862, 16.0393, -90);
    private final Pose point17 = p.of(134.67, 16.04,   -90);
    private final Pose point18 = p.of(134.5,  25.5,    -90);

    // Each path turns smoothly from its start heading to its end heading,
    // so the robot never has to snap-turn at the start of a path.
    private Path path1()  { return line(start,   point1).linear(start,   point1); }
    private Path path2()  { return line(point1,  point2).linear(point1,  point2); }
    private Path path3()  { return line(point2,  point3).linear(point2,  point3); }
    private Path path4()  { return line(point3,  point4).linear(point3,  point4); }
    private Path path5()  { return line(point4,  point5).linear(point4,  point5); }
    private Path path6()  { return line(point5,  point6).linear(point5,  point6); }
    private Path path7()  { return line(point6,  point7).linear(point6,  point7); }
    private Path path8()  { return line(point7,  point8).linear(point7,  point8); }
    private Path path9()  { return line(point8,  point9).linear(point8,  point9); }
    private Path path10() { return line(point9,  point10).linear(point9,  point10); }
    private Path path11() { return line(point10, point11).linear(point10, point11); }
    private Path path12() { return line(point11, point12).linear(point11, point12); }
    private Path path13() { return line(point12, point13).linear(point12, point13); }
    private Path path14() { return line(point13, point14).linear(point13, point14); }
    private Path path15() { return line(point14, point15).linear(point14, point15); }
    private Path path16() { return line(point15, point16).linear(point15, point16); }
    private Path path17() { return line(point16, point17).linear(point16, point17); }
    private Path path18() { return line(point17, point18).linear(point17, point18); }

    @Override
    public void runOpMode() {

        // ==========================================
        // PEDRO PATHING FOLLOWER
        // ==========================================
        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        // ==========================================
        // MECHANISMS
        // ==========================================
        pollenLauncher = hardwareMap.get(DcMotorEx.class, "pollen_launcher");
        pollenGate = hardwareMap.get(Servo.class, "pollen_gate");

        // Flower servos: mounted on opposite sides, so flower1 is REVERSED.
        flower1 = hardwareMap.get(Servo.class, "flower1");
        flower2 = hardwareMap.get(Servo.class, "flower2");
        flower1.setDirection(Servo.Direction.REVERSE);
        flower2.setDirection(Servo.Direction.FORWARD);

        pollenLauncher.setDirection(DcMotor.Direction.FORWARD);
        pollenLauncher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pollenLauncher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenLauncher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(40, 0, 0, 12.5));

        // INIT positions
        pollenGate.setPosition(POLLEN_GATE_CLOSED);
        setFlowerPosition(FLOWER_UP);

        telemetry.addData("Status", "Initialized. Waiting for Start.");
        telemetry.update();

        waitForStart();
        if (!opModeIsActive()) return;

        // ==========================================
        // STEP 1: Wait for the alliance partner to tip the hive
        // ==========================================
        double delayStartTime = getRuntime();
        while (opModeIsActive() && (getRuntime() - delayStartTime < START_DELAY)) {
            follower.update();
            showTelemetry("Waiting for hive");
        }

        // ==========================================
        // STEP 2: Fire pollen (robot holds its start position)
        // ==========================================
        firePollen();

        // ==========================================
        // STEP 3: Drive the route
        // ==========================================
        followPath(path1(),  "Path 1");
        followPath(path2(),  "Path 2");
        followPath(path3(),  "Path 3");
        followPath(path4(),  "Path 4");
        followPath(path5(),  "Path 5");
        followPath(path6(),  "Path 6");
        followPath(path7(),  "Path 7");
        followPath(path8(),  "Path 8");
        followPath(path9(),  "Path 9");
        followPath(path10(), "Path 10");
        followPath(path11(), "Path 11");
        followPath(path12(), "Path 12");
        followPath(path13(), "Path 13");
        followPath(path14(), "Path 14");
        followPath(path15(), "Path 15");
        followPath(path16(), "Path 16");
        followPath(path17(), "Path 17");
        followPath(path18(), "Path 18");

        // ==========================================
        // STEP 4: Complete - hold position until the period ends
        // ==========================================
        while (opModeIsActive()) {
            follower.update();
            showTelemetry("Complete");
        }
    }

    // ==========================================
    // HELPER METHODS
    // ==========================================

    // Spins up the pollen launcher, opens the gate once at speed, fires, then stops.
    private void firePollen() {
        double fireStartTime = getRuntime();
        boolean gateOpened = false;

        while (opModeIsActive() && (getRuntime() - fireStartTime < POLLEN_FIRE_DURATION)) {
            follower.update(); // keeps the robot holding its position
            pollenLauncher.setVelocity(POLLEN_TARGET_VELOCITY);

            if (!gateOpened && pollenLauncher.getVelocity() >= POLLEN_MIN_GATE_VELOCITY) {
                pollenGate.setPosition(POLLEN_GATE_OPEN);
                gateOpened = true;
            }

            telemetry.addData("Launcher Velocity", pollenLauncher.getVelocity());
            telemetry.addData("Gate Open", gateOpened);
            showTelemetry("Firing Pollen");
        }

        pollenLauncher.setVelocity(0);
        pollenGate.setPosition(POLLEN_GATE_CLOSED);
    }

    // Follows one path and waits until the robot reaches the end of it.
    private void followPath(Path path, String name) {
        if (!opModeIsActive()) return;
        follower.follow(path);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            showTelemetry(name);
        }
    }

    // Moves both flower servos together.
    private void setFlowerPosition(double position) {
        flower1.setPosition(position);
        flower2.setPosition(position);
    }

    private void showTelemetry(String step) {
        telemetry.addData("Autonomous Step", step);
        telemetry.addData("X", "%.1f", follower.pose().x());
        telemetry.addData("Y", "%.1f", follower.pose().y());
        telemetry.addData("Heading", "%.1f", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }
}