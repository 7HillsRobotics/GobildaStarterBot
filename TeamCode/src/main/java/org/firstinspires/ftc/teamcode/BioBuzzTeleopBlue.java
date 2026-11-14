package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** BLUE alliance teleop. All logic lives in BioBuzzStarterbotTeleop; tag IDs live in BioBuzzConfig. */
@TeleOp(name = "BioBuzz Teleop BLUE", group = "StarterBot")
public class BioBuzzTeleopBlue extends BioBuzzStarterbotTeleop {
    @Override
    protected BioBuzzConfig.Alliance getAlliance() {
        return BioBuzzConfig.Alliance.BLUE;
    }
}
