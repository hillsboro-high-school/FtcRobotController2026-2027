/* Copyright (c) 2021 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;

/*
 * This file contains an example of a Linear "OpMode".
 * An OpMode is a 'program' that runs in either the autonomous or the teleop period of an FTC match.
 * The names of OpModes appear on the menu of the FTC Driver Station.
 * When a selection is made from the menu, the corresponding OpMode is executed.
 *
 * This particular OpMode illustrates driving a 4-motor Omni-Directional (or Holonomic) robot.
 * This code will work with either a Mecanum-Drive or an X-Drive train.
 * Both of these drives are illustrated at https://gm0.org/en/latest/docs/robot-design/drivetrains/holonomic.html
 * Note that a Mecanum drive must display an X roller-pattern when viewed from above.
 *
 * Also note that it is critical to set the correct rotation direction for each motor.  See details below.
 *
 * Holonomic drives provide the ability for the robot to move in three axes (directions) simultaneously.
 * Each motion axis is controlled by one Joystick axis.
 *
 * 1) Axial:    Driving forward and backward               Left-joystick Forward/Backward
 * 2) Lateral:  Strafing right and left                     Left-joystick Right and Left
 * 3) Yaw:      Rotating Clockwise and counter clockwise    Right-joystick Right and Left
 *
 * This code is written assuming that the right-side motors need to be reversed for the robot to drive forward.
 * When you first test your robot, if it moves backward when you push the left stick forward, then you must flip
 * the direction of all 4 motors (see code below).
 *
 * Use Android Studio to Copy this Class, and Paste it into your team's code folder with a new name.
 * Remove or comment out the @Disabled line to add this OpMode to the Driver Station OpMode list
 */

@TeleOp(name="Epic TeleOpMode", group="Linear OpMode")
// @Disabled
public class TeleOpProgram extends LinearOpMode {

    // Declare OpMode members for each of the 4 motors.
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor frontLeftDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;

    private DcMotor intake = null;
    private DcMotor elv = null;
    private DcMotor storage = null;
    private DcMotorEx launcher = null;
    private CRServo frontServo = null;
    private CRServo backServo = null;
    private CRServo pollenExractServo = null;
    private Servo blockerServo = null;
    private Servo rgbIndicator = null;

    @Override
    public void runOpMode() {

        // Initialize the hardware variables. Note that the strings used here must correspond
        // to the names assigned during the robot configuration step on the DS or RC devices.
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");

        intake = hardwareMap.get(DcMotor.class, "intake");
        elv = hardwareMap.get(DcMotor.class, "elevator");
        storage = hardwareMap.get(DcMotor.class, "storage");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        frontServo = hardwareMap.get(CRServo.class, "frontMini");
        backServo = hardwareMap.get(CRServo.class, "backMini");
        blockerServo = hardwareMap.get(Servo.class, "blocker_servo");
        pollenExractServo = hardwareMap.get(CRServo.class, "pollen_extract_servo");
        rgbIndicator = hardwareMap.get(Servo.class, "rgb_indicator");

        // ########################################################################################
        // !!!            IMPORTANT Drive Information. Test your motor directions.            !!!!!
        // ########################################################################################
        // Most robots need the motors on one side to be reversed to drive forward.
        // The motor reversals shown here are for a "direct drive" robot (the wheels turn the same direction as the motor shaft)
        // If your robot has additional gear reductions or uses a right-angled drive, it's important to ensure
        // that your motors are turning in the correct direction.  So, start out with the reversals here, BUT
        // when you first test your robot, push the left joystick forward and observe the direction the wheels turn.
        // Reverse the direction (flip FORWARD <-> REVERSE ) of any wheel that runs backward
        // Keep testing until ALL the wheels move the robot forward when you push the left joystick forward.
        frontLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        backLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Wait for the game to start (driver presses START)
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        runtime.reset();

        double intakepower = 0;
        boolean intakeBool = false;
        double elvpower = 0;
        double frontSerpower = 0;
        double backSerpower = 0;
        double launcherpower = 0.3;

        blockerServo.setPosition(0.2); //closes gate
        boolean blockerOpen = false;

        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            double max;
            double rpm = (launcher.getVelocity() / 28.0) * 60.0;

            //Test comment here

            // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
            double axial   = -gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value
            double lateral =  gamepad1.left_stick_x;
            double yaw     =  gamepad1.right_stick_x +0;

            // Elevator for Scoring into flowers
            boolean elvup = gamepad1.right_bumper;
            boolean elvdown = gamepad1.left_bumper;
            double storageTrigger = gamepad1.left_trigger;


            // Combine the joystick requests for each axis-motion to determine each wheel's power.
            // Set up a variable for each drive wheel to save the power level for telemetry.
            double frontLeftPower  = axial + lateral + yaw;
            double frontRightPower = axial - lateral - yaw;
            double backLeftPower   = axial - lateral + yaw;
            double backRightPower  = axial + lateral - yaw;

            // Normalize the values so no wheel power exceeds 100%
            // This ensures that the robot maintains the desired motion.
            max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
            max = Math.max(max, Math.abs(backLeftPower));
            max = Math.max(max, Math.abs(backRightPower));

            if (max > 1.0) {
                frontLeftPower  /= max;
                frontRightPower /= max;
                backLeftPower   /= max;
                backRightPower  /= max;
            }

            // intake controls
            if (gamepad1.b) {
                // Intake Runs backwards
                intakeBool = false;
                intakepower = -0.3;
            } else if (gamepad1.aWasPressed()) {
                // Reverse Direction
                intakeBool = !intakeBool;
            }
            if (intakeBool && !gamepad1.b) {
                // Intake runs forward
                intakepower = 0.8;
            } else if (!intakeBool && !gamepad1.b) {
                // Intake is not moving
                intakepower = 0;
            }

            // elevator controls
            if (elvup) {
                // Turn on the intake
                intake.setPower(0.3);
                // Turn on the storage
                storage.setPower(-0.4);
                sleep(500);
                // Turn off the intake
                intake.setPower(0);
                // Goes up
                elv.setPower(0.8); // elevator goes up
                blockerServo.setPosition(0.7); // opens gate
                blockerOpen = true;
                sleep(1000);
                elv.setPower(0.12); // elevator stays still
                sleep(500);
                blockerServo.setPosition(0.2); // closes gate
                blockerOpen = false;
                elv.setPower(0); // elevator goes down
            }
            //  else if (elvdown) {
                // Goes down
                // elvpower = 0;
            // } else {
                // Holds its place?
                // elvpower = 0.28;
            // }


            // elevator storage control
            // Calculating powering based on left trigger
            double storagePower = storageTrigger * -0.5;

            // launcher storage control
            if (gamepad1.y) {
                // Shoots
                shooter();
            } else {
                
                launcher.setPower(launcherpower);
            }
            
            if(gamepad1.x){
                if (blockerOpen) {
                    blockerServo.setPosition(0.2);
                    blockerOpen = false;
                }
                else{
                    blockerServo.setPosition(0.7);
                    blockerOpen = true;
                }

            }

            if(gamepad1.right_trigger > 0){
                pollenExractServo.setPower(0);
            } else{
                pollenExractServo.setPower(-1);
            }

            //double launcherPower = gamepad1.right_trigger;
            //if (launcherPower > 0.63) {
            //    launcherPower = 0.63;
            //}

            //if (rpm > 3300) {
             //   rgbIndicator.setPosition(0.68); // purple = too much rpm
            //} else if (rpm > 3100) {
            //    rgbIndicator.setPosition(0.5); // green = right rpm
            //} else {
            //    rgbIndicator.setPosition(0.28); // red = too little rpm
            //}

            // This is test code:
            //
            // Uncomment the following code to test your motor directions.
            // Each button should make the corresponding motor run FORWARD.
            //   1) First get all the motors to take to correct positions on the robot
            //      by adjusting your Robot Configuration if necessary.
            //   2) Then make sure they run in the correct direction by modifying the
            //      the setDirection() calls above.
            // Once the correct motors move in the correct direction re-comment this code.

            /*
            frontLeftPower  = gamepad1.x ? 1.0 : 0.0;  // X gamepad
            backLeftPower   = gamepad1.a ? 1.0 : 0.0;  // A gamepad
            frontRightPower = gamepad1.y ? 1.0 : 0.0;  // Y gamepad
            backRightPower  = gamepad1.b ? 1.0 : 0.0;  // B gamepad
            */

            // Send calculated power to wheels
            frontLeftDrive.setPower(frontLeftPower);
            frontRightDrive.setPower(frontRightPower);
            backLeftDrive.setPower(backLeftPower);
            backRightDrive.setPower(backRightPower);

            intake.setPower(intakepower);
            elv.setPower(elvpower);
            storage.setPower(storagePower);
            frontServo.setPower(frontSerpower);
            backServo.setPower(backSerpower);
            launcher.setPower(launcherpower);

            // Show the elapsed game time and wheel power.
            telemetry.addData("Status", "Run Time: " + runtime.toString());
            telemetry.addData("Front left/Right", "%4.2f, %4.2f", frontLeftPower, frontRightPower);
            telemetry.addData("Back  left/Right", "%4.2f, %4.2f", backLeftPower, backRightPower);
            telemetry.addData("Launcher RPM", "%4.2f", rpm);
            telemetry.addData("LED level", "%4.2f", rgbIndicator.getPosition());
            telemetry.update();

        }
    }

    public void shooter(){
        ElapsedTime runtime = new ElapsedTime();

        // Should be the amount of pollen ready to launch?
        double launchCount = 1;

        // launch nectar before movement
        for (int j = 0; j < launchCount ; j++) {
            boolean run = true;
            runtime.reset();

            double targetVelocity = 1375;
            double targetRange = targetVelocity - 0; // center of the target range

            while (run) {

                launcher.setVelocity(targetVelocity);

                if (launcher.getVelocity() > targetRange-100 && launcher.getVelocity() < targetRange+100) {
                    rgbIndicator.setPosition(0.5); // green
                    if (runtime.milliseconds() >= 750) {
                        rgbIndicator.setPosition(1.0); // white
                        frontServo.setPower(-0.75);;
                        backServo.setPower(-0.5);
                        sleep(2000);
                        backServo.setPower(0);
                        frontServo.setPower(0);
                        launchCount--;
                        run = false;
                    }
                } else if (launcher.getVelocity() > targetRange+100){
                    rgbIndicator.setPosition(0.68); // purple
                    runtime.reset();
                } else {
                    rgbIndicator.setPosition(0.28); // red
                    runtime.reset();
                }

            }
            launcher.setPower(0);
        }
        rgbIndicator.setPosition(0);
        setPowerToZero();

    }

    public void setPowerToZero(){
        frontLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);
    }
}
