package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED autonomous. Edit the field poses below to tune this alliance's route. */
@Autonomous(name = "BioBuzz Auto RED", group = "StarterBot", preselectTeleOp = "BioBuzz Teleop RED")
public class BioBuzzAutoRed extends BioBuzzAutoBase {
    // Field coordinates in inches: origin at center; +X right from audience, +Y toward scoring wall.
    // FIRST's 6x6, 24-in tile grid places the Red Hive in column C (center x=-12).
    // Start estimate is wall-touching at y=+63, aimed toward the Hive; shoot 12 in inward (~51 in away).
    // Loading Zone A5 is centered at (-60, +36); this target lets the StarterBot footprint enter it.
    private static final AutoPlan RED_PLAN = new AutoPlan(
            -12, 63.1, -90, // start X, Y, heading (facing from scoring wall toward Hive)
            -12, 51.1, -90, // shoot X, Y, heading
            -60, 36, 0       // Loading Zone A5 X, Y, final heading (face into field)
    );

    @Override
    protected BioBuzzConfig.Alliance getAlliance() {
        return BioBuzzConfig.Alliance.RED;
    }

    @Override
    protected AutoPlan getAutoPlan() {
        return RED_PLAN;
    }
}
