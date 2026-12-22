package org.firstinspires.ftc.teamcode.teamPedroPathing;

import com.pedropathing.math.Pose;

import org.lhssa.ftc.teamcode.pedroPathing.AllianceColor;

public class TeamPoses {
    public static final AllianceColor canonicalColor = AllianceColor.BLUE;
    public static Pose startBackPose = new Pose(83, 130, Math.toRadians(90));
    public static Pose startFrontPose = new Pose(83, 14, Math.toRadians(-90));
    public static final Pose alignForPickup = new Pose(125, 115, Math.toRadians(90));
    public static final Pose pollenPickUp = new Pose(133, 129, Math.toRadians(90));
    public static final Pose parkZone = new Pose(130, 46, Math.toRadians(-90));
}
