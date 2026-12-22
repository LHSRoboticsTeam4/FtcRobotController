/* Copyright (c) 2022 FIRST. All rights reserved.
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

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

public class RobotHardware {

    /* Declare OpMode members. */
    private final LinearOpMode opMode;

    // Define all the HardwareDevices (Motors, Servos, etc.). Make them private so they can't be accessed externally.
    private DcMotor spinTakeMotor;

    private DcMotorEx pollenShooter, nectarShooter;

    private Servo pollenBlocker, nectarBlocker;

    private int pollenBlockState = 1, nectarBlockState = 1; // 0 is shooting, 1 is blocking

    private int spinTakeState = 0;

    private double pollenShooterPower = 0.75, nectarShooterPower = 0.65;

    // Hardware device constants.  Make them public so they can be used by the calling OpMode, if needed.
    static final RevHubOrientationOnRobot.LogoFacingDirection IMU_LOGO_DIRECTION = RevHubOrientationOnRobot.LogoFacingDirection.UP;
    static final RevHubOrientationOnRobot.UsbFacingDirection IMU_USB_DIRECTION = RevHubOrientationOnRobot.UsbFacingDirection.LEFT;

    /**
     * The one and only constructor requires a reference to a LinearOpMode.
     * @param opmode
     */
    public RobotHardware(LinearOpMode opmode) {
        this.opMode = opmode;
        init();
    }

    /**
     * Call init() to initialize all the robot's hardware.
     */
    public void init() {
        initSpinTakeMotor();
        initShooterMotors();
        initServos();
    }

    private void initSpinTakeMotor() {
        spinTakeMotor = opMode.
                hardwareMap.get(DcMotor.class, "SpinTake");
        spinTakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    private void initServos() {
        pollenBlocker = opMode.hardwareMap.get(Servo.class, "PollenMollie");
        pollenBlocker.setPosition(pollenBlockState);
        nectarBlocker = opMode.hardwareMap.get(Servo.class, "NectarMollie");
        nectarBlocker.setPosition(nectarBlockState);
    }

    private void initShooterMotors() {
        pollenShooter = opMode.hardwareMap.get(DcMotorEx.class, "PollenShooter");
        pollenShooter.setDirection(DcMotorSimple.Direction.FORWARD);
        nectarShooter = opMode.hardwareMap.get(DcMotorEx.class, "NectarShooter");
        nectarShooter.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void startSpinTake() {
        spinTakeMotor.setPower(0.7);
        spinTakeState = 1;
    }

    public void stopSpinTake() {
        spinTakeMotor.setPower(0);
        spinTakeState = 0;
    }

    /**
     *
     * @param shooter Set to 0 for pollen shooter, anything else for nectar shooter
     * @param power
     */
    public void setShooterPower(int shooter, double power) {
        if (shooter == 0) this.pollenShooterPower = power;

        else this.nectarShooterPower = power;
    }

    /**
     *
     * @param shooter Set to 0 for pollen shooter, anything else for nectar shooter
     */
    public double getShooterPower(int shooter) {
        return (shooter == 0) ? this.pollenShooterPower : this.nectarShooterPower;
    }

    /**
     *
     * @param shooter Set to 0 for pollen shooter, anything else for nectar shooter
     */
    public void runShooter(int shooter) {
        // TODO change to setVelocity and adjust speed values
        if (shooter == 0) this.pollenShooter.setPower(this.pollenShooterPower);

        else this.nectarShooter.setPower(this.nectarShooterPower);
    }

    /**
     *
     * @param shooter Set to 0 for pollen shooter, anything else for nectar shooter
     */
    public void stopShooter(int shooter) {
        if (shooter == 0) this.pollenShooter.setPower(0);

        else this.nectarShooter.setPower(0);
    }

    /**
     *
     * @param shooter Set to 0 for pollen shooter, anything else for nectar shooter
     */
    public void incShooterPower(int shooter) {
        if (shooter == 0) pollenShooterPower = (pollenShooterPower + 0.05) % 1;

        else nectarShooterPower = (nectarShooterPower + 0.05) % 1;
    }

    /**
     *
     * @param shooter Set to 0 for pollen shooter, anything else for nectar shooter
     */
    public void decShooterPower(int shooter) {
        if (shooter == 0) pollenShooterPower = (pollenShooterPower <= 0) ? 0.95 : (pollenShooterPower - 0.05);

        else nectarShooterPower = (nectarShooterPower <= 0) ? 0.95 : (nectarShooterPower - 0.05);
    }

    /**
     *
     * @param blocker Set to 0 for pollen blocker, anything else for nectar blocker
     */
    public void toggleBlocker(int blocker) {
        if (blocker == 0) {
            pollenBlockState = 1 - pollenBlockState;
            pollenBlocker.setPosition(pollenBlockState);
        }

        else {
            nectarBlockState = 1 - nectarBlockState;
            nectarBlocker.setPosition(nectarBlockState);
        }
    }

    /**
     *
     * @param blocker Set to 0 for pollen blocker, anything else for nectar blocker
     * @return
     */
    public double getBlockState(int blocker) {
        if (blocker == 0) return this.pollenBlockState;

        else return this.nectarBlockState;
    }

    public int getSpinTakeState() { return this.spinTakeState; }
}