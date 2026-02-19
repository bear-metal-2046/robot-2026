package org.tahomarobotics.robot.climber;

public class Climber {
    private final ClimberSubsystem climber;

    public Climber() {
        this(new ClimberSubsystem());
    }

    Climber(ClimberSubsystem climber) {
        this.climber = climber;
    }
}
