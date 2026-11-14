package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** RED alliance teleop. All logic lives in BioBuzzStarterbotTeleop; tag IDs live in BioBuzzConfig. */
@TeleOp(name = "BioBuzz Teleop RED", group = "StarterBot")
public class BioBuzzTeleopRed extends BioBuzzStarterbotTeleop {
    @Override
    protected BioBuzzConfig.Alliance getAlliance() {
        return BioBuzzConfig.Alliance.RED;
    }
}
