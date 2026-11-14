package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED alliance autonomous. All logic lives in BioBuzzAutoBase; numbers live in BioBuzzConfig. */
@Autonomous(name = "BioBuzz Auto RED", group = "StarterBot", preselectTeleOp = "BioBuzz Teleop RED")
public class BioBuzzAutoRed extends BioBuzzAutoBase {
    @Override
    protected BioBuzzConfig.Alliance getAlliance() {
        return BioBuzzConfig.Alliance.RED;
    }
}
