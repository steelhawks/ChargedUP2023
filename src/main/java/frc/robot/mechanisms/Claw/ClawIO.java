package frc.robot.mechanisms.Claw;

import org.littletonrobotics.junction.AutoLog;

public interface ClawIO {

    enum CLAW_STATE {
        EXTENDED,
        CLAMPED
    }

    @AutoLog
    public class ClawInputs {
        CLAW_STATE state;

    }
}
