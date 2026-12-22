package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.teamPedroPathing.Constants;
import org.firstinspires.ftc.teamcode.teamPedroPathing.TeamPoses;
import org.lhssa.ftc.teamcode.pedroPathing.AllianceColor;
import org.lhssa.ftc.teamcode.pedroPathing.HeadingInterpolationType;
import org.lhssa.ftc.teamcode.pedroPathing.PedroMotion;
import org.lhssa.ftc.teamcode.pedroPathing.PedroPathData;
import org.lhssa.ftc.teamcode.pedroPathing.PedroPather;
import org.lhssa.ftc.teamcode.pedroPathing.PedroTeleopData;

@Autonomous(name = "BioBuzz Auto")
public class BioBuzzAuto extends LinearOpMode {
    private RobotHardware robot;
    private StartingLocation startingLocation;
    private int currentStep = 0;
    private Follower follower;
    private PedroPather pedroPather;
    private PedroMotion pedroMotion;
    private Pose startPose;
    private Limelight3A limelight;

    //private Timer timer;

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new RobotHardware(this);
        follower = Constants.create(hardwareMap);

        PedroTeleopData.allianceColor = PedroTeleopData.allianceColor == null ? AllianceColor.BLUE :
                PedroTeleopData.allianceColor;

        pedroPather = new PedroPather(TeamPoses.canonicalColor, PedroTeleopData.allianceColor,
                PedroPather::FlipRoutineAlliancesOnOppositeSides);
        pedroMotion = new PedroMotion(follower);

        startingLocation = StartingLocation.BACK;
        startPose = TeamPoses.startBackPose;

        initSetup();

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(PedroTeleopData.allianceColor == AllianceColor.BLUE ? 0 : 1);
        limelight.setPollRateHz(100);
        limelight.start();
        startPose = (startingLocation == StartingLocation.BACK)
                ? TeamPoses.startBackPose : TeamPoses.startFrontPose;

        follower.setPose(startPose);
        telemetry.addLine("Starting Pose:");
        telemetry.addData("x", startPose.x());
        telemetry.addData("y", startPose.y());
        telemetry.addData("heading", Math.toDegrees(startPose.heading()));
        telemetry.addData("SpinTake", "OFF");
        telemetry.update();

//        blueDrive(startPose);

        while (opModeIsActive()) {
            follower.update();
            telemetry.update();
            performAction();

            telemetry.addData("Current Pose", follower.pose().toString());
        }

        limelight.stop();
    }

    private void performAction() {
        PedroPathData path;
        LLResult result = this.limelight.getLatestResult();

        switch (currentStep) {
            case 0: // Shoot initial supply of pollen.
                if (result != null && result.isValid() && result.getStaleness() < 100) {
                    robot.runShooter(0);
                    robot.runShooter(1);
                    robot.toggleBlocker(0);
                    robot.toggleBlocker(1);

                    sleep(3000);

                    robot.stopShooter(0);
                    robot.stopShooter(1);
                    robot.toggleBlocker(0);
                    robot.toggleBlocker(1);

                    currentStep++;
                }

                break;

            case 1: // pickup part A
                path = pedroPather.pathBetween(startPose, TeamPoses.alignForPickup, HeadingInterpolationType.CONSTANT);
                pedroMotion.goPath(path);
                if (pedroMotion.isPathComplete()) {
                    currentStep++;
                }

                break;

            case 2: // pickup part B
                path = pedroPather.pathBetween(TeamPoses.alignForPickup, TeamPoses.pollenPickUp, HeadingInterpolationType.CONSTANT);
                pedroMotion.goPath(path);

                robot.startSpinTake();

                if (pedroMotion.isPathComplete()) {
                    currentStep++;

                    sleep(5000);
                    robot.stopSpinTake();
                }

                break;

            case 3: // go back to shoot part A
                path = pedroPather.pathBetween(TeamPoses.pollenPickUp, startPose);
                pedroMotion.goPath(path);

                if (pedroMotion.isPathComplete()) {
                    currentStep++;

                    if (result != null && result.isValid() && result.getStaleness() < 100) {
                        robot.runShooter(0);
                        robot.runShooter(1);
                        robot.toggleBlocker(0);
                        robot.toggleBlocker(1);

                        sleep(3000);

                        robot.stopShooter(0);
                        robot.stopShooter(1);
                        robot.toggleBlocker(0);
                        robot.toggleBlocker(1);
                    }
                }

                break;

            case 4: // go back to park
                path = pedroPather.pathBetween(startPose, TeamPoses.parkZone);
                pedroMotion.goPath(path);
                if (pedroMotion.isPathComplete()) {
                    currentStep++;
                }

                break;
        }
    }

    private void initSetup() {
        while (opModeInInit()) {
            telemetry.addData("Alliance (toggle w/ RB)", PedroTeleopData.allianceColor.toString());
            telemetry.addData("Start (toggle w/ LB)", startingLocation.toString());
            telemetry.update();
            PedroTeleopData.allianceColor = AllianceColor.INSTANCE.toggleColor(gamepad1.rightBumperWasPressed(), PedroTeleopData.allianceColor);
            startingLocation = startingLocation.toggleLocation(gamepad1.leftBumperWasPressed());
        }
    }
}
