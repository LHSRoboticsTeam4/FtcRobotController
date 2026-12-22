package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.teamPedroPathing.Constants;
import org.firstinspires.ftc.teamcode.teamPedroPathing.TeamPoses;
import org.lhssa.ftc.teamcode.pedroPathing.AllianceColor;
import org.lhssa.ftc.teamcode.pedroPathing.PedroTeleopData;

@TeleOp(name = "BioBuzz Teleop")
public class BioBuzzTeleOp extends LinearOpMode {
    private Follower follower;
    private StartingLocation startingLocation;
    private RobotHardware robot;

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new RobotHardware(this);
        follower = Constants.create(hardwareMap);

        PedroTeleopData.allianceColor = AllianceColor.BLUE;
        startingLocation = StartingLocation.BACK;

        initSetup();

        Pose startPose = (startingLocation == StartingLocation.BACK)
                ? TeamPoses.startBackPose : TeamPoses.startFrontPose;

        follower.setPose(startPose);

        waitForStart();

        /*
         * The follower can be either in startTeleOpDrive() or followPath().
         */
        while (opModeIsActive()) {
            follower.update();
            telemetry.addData("SpinTake", (robot.getSpinTakeState() == 0) ? "OFF" : "ON");
            telemetry.addData("Pollen Mollie", (robot.getBlockState(0) == 1) ? "Blocking" : "Shooting");
            telemetry.addData("Nectar Mollie", (robot.getBlockState(1) == 1) ? "Blocking" : "Shooting");
            telemetry.addData("Pollen Shooter Power", robot.getShooterPower(0));
            telemetry.addData("Nectar Shooter Power", robot.getShooterPower(1));
            telemetry.addData("Pos", follower.pose().toString());

            telemetry.update();

            if (!follower.isBusy()) {
                follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
            }

            /*
             * See if we pressed the gamepad button to follow a Path.
             * If whatever Path we might already have been on is complete (not isBusy()),
             * followPath() the path fromHereToLaunch().
             */
            if (gamepad1.a) {
                toggleFollowPath(fromHeretoLaunch());

                sleep(500); // debounce
            }

            if (gamepad1.dpad_up) {
                robot.incShooterPower(0);
                sleep(500); // debounce
            }

            if (gamepad1.dpad_down) {
                robot.decShooterPower(0);
                sleep(500); // debounce
            }

            if (gamepad1.dpad_left) {
                robot.decShooterPower(1);
                sleep(500); // debounce
            }

            if (gamepad1.dpad_right) {
                robot.incShooterPower(1);
                sleep(500); // debounce
            }

            if (gamepad1.x) {
                robot.toggleBlocker(0);
                sleep(500); // debounce
            }

            if (gamepad1.y) {
                robot.toggleBlocker(1);
                sleep(500); // debounce
            }

            // Toggle shooter on
            if (gamepad1.leftTriggerWasPressed()) {
                robot.runShooter(0);
                sleep(500); // debounce
            } else if (gamepad1.leftTriggerWasReleased()) {
                robot.stopShooter(0);
            }

            if (gamepad1.rightTriggerWasPressed()) {
                robot.runShooter(1);
                sleep(500); // debounce
            } else if (gamepad1.rightTriggerWasReleased()) {
                robot.stopShooter(1);
            }

            // Toggle the spin take motor
            if (gamepad1.rightBumperWasPressed()) {
                robot.startSpinTake();
                sleep(500); // debounce
            } else if (gamepad1.rightBumperWasReleased()) {
                robot.stopSpinTake();
            }
        }
    }

    /**
     * Build a PathChain from our current Pose to the launchPose,
     * and set it to LinearHeadingInterpolation.
     *
     * @return PathChain
     */

    private Path fromHeretoLaunch() {
        Pose currentPose = follower.pose();

        return Paths.line(currentPose, TeamPoses.startBackPose).linear(currentPose, TeamPoses.startBackPose);
    }

    private void toggleFollowPath(Path path) {
        if (!follower.isBusy()) {
            follower.follow(path);
        }

        else {
            follower.hold(follower.pose());
        }
    }

    private void initSetup() {
        while (opModeInInit()) {
            telemetry.addLine("Press Right Trigger to toggle between Red and Blue alliance.");
            telemetry.addData(PedroTeleopData.allianceColor.toString(), " currently selected");
            telemetry.addLine("Press Left Trigger to toggle between Front and Back.");
            telemetry.addData(startingLocation.toString(), " currently selected");
            telemetry.update();

            PedroTeleopData.allianceColor = AllianceColor.INSTANCE.toggleColor(gamepad1.rightTriggerWasPressed(), PedroTeleopData.allianceColor);
            startingLocation = StartingLocation.INSTANCE.toggleLocation(gamepad1.leftTriggerWasPressed());
        }
    }
}