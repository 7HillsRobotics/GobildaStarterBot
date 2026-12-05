package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

/** Hardware-name compatibility for the goBILDA sample config and the project's existing camelCase names. */
public final class BioBuzzHardware {
    private BioBuzzHardware() { }

    public static <T> T get(HardwareMap map, Class<T> type, String primaryName, String... aliases) {
        RuntimeException last = null;
        try {
            return map.get(type, primaryName);
        } catch (RuntimeException e) {
            last = e;
        }
        for (String alias : aliases) {
            try {
                return map.get(type, alias);
            } catch (RuntimeException e) {
                last = e;
            }
        }
        throw new IllegalArgumentException("Missing " + type.getSimpleName()
                + " hardware. Tried configured name and aliases for '" + primaryName + "'.", last);
    }
}
