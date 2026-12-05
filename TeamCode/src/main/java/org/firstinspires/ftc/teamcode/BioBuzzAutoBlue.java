package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE autonomous. Edit the field poses below to tune this alliance's route. */
@Autonomous(name = "BioBuzz Auto BLUE", group = "StarterBot", preselectTeleOp = "BioBuzz Teleop BLUE")
public class BioBuzzAutoBlue extends BioBuzzAutoBase {
    // Field coordinates in inches: origin at center; +X right from audience, +Y toward scoring wall.
    // FIRST's 6x6, 24-in tile grid places the Blue Hive in column D (center x=+12).
    // Start estimate is wall-touching at y=+63, aimed toward the Hive; shoot 12 in inward (~51 in away).
    // Loading Zone F2 is centered at (+60, -36); this target lets the StarterBot footprint enter it.
    private static final AutoPlan BLUE_PLAN = new AutoPlan(
            12, 63.1, -90,  // start X, Y, heading (facing from scoring wall toward Hive)
            12, 51.1, -90,  // shoot X, Y, heading
            60, -36, 180     // Loading Zone F2 X, Y, final heading (face into field)
    );

    @Override
    protected BioBuzzConfig.Alliance getAlliance() {
        return BioBuzzConfig.Alliance.BLUE;
    }

    @Override
    protected AutoPlan getAutoPlan() {
        return BLUE_PLAN;
    }
}
