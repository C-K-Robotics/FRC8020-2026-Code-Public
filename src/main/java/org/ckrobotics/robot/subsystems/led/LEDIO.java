package org.ckrobotics.robot.subsystems.led;

import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.signals.RGBWColor;

import edu.wpi.first.wpilibj.util.Color;

/**
 * * LEDIO interface where you update the red, green, and blue LEDIO inputs
 * */
public interface LEDIO {
    /**
     * Sets the LEDs to a red, green, and blue value
     */
    default void setLEDs(int startIdx, int endIdx, Color color) {}

    default void setLEDs(int startIdx, int endIdx, int red, int green, int blue) {}

    default void setAnimation(ControlRequest animation) {}

    default void clearAnimation() {}
}
