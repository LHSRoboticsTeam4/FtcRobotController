package org.firstinspires.ftc.teamcode;

public enum StartingLocation {
    FRONT,
    BACK,
    INSTANCE;


    public StartingLocation toggleLocation(boolean buttonPressed) {
        if (buttonPressed) return (this == FRONT) ? BACK : FRONT;

        return this;
    }
}