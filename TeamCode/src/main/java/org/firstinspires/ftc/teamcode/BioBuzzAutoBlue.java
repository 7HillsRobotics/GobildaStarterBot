package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE alliance autonomous. All logic lives in BioBuzzAutoBase; numbers live in BioBuzzConfig. */
@Autonomous(name = "BioBuzz Auto BLUE", group = "StarterBot", preselectTeleOp = "BioBuzz Teleop BLUE")
public class BioBuzzAutoBlue extends BioBuzzAutoBase {
    @Override
    protected BioBuzzConfig.Alliance getAlliance() {
        return BioBuzzConfig.Alliance.BLUE;
    }
}
