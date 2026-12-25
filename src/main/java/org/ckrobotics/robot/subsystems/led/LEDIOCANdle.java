package org.ckrobotics.robot.subsystems.led;

import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.controls.*;

import org.unicore.lib.util.ParamsLoader;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.signals.StripTypeValue;
import com.ctre.phoenix6.signals.RGBWColor;

import edu.wpi.first.wpilibj.util.Color;

public class LEDIOCANdle implements LEDIO {
    private final CANdle candle;

    public LEDIOCANdle(int port, String canBus) {
        var candleConfiguration = new CANdleConfiguration();
        candleConfiguration.LED.StripType = StripTypeValue.GRB;
        candleConfiguration.LED.BrightnessScalar = 0.5;

        this.candle = new CANdle(port, new CANBus(canBus));
        this.candle.getConfigurator().apply(candleConfiguration);
    }

    public LEDIOCANdle(String paramFileName) {
        this(new ParamsLoader<>(paramFileName, LEDSubsystemConfig.class)
                    .getConfig().getLedConfig().getLedIOConfig().getCandleID(),
             new ParamsLoader<>(paramFileName, LEDSubsystemConfig.class)
                    .getConfig().getLedConfig().getLedIOConfig().getCanBus());
    }

    @Override
    public void setLEDs(int startIdx, int endIdx, Color color) {
        candle.setControl(new SolidColor(startIdx, endIdx)
                                    .withColor(new RGBWColor(color)));
    }

    @Override
    public void setLEDs(int startIdx, int endIdx, int red, int green, int blue) {
        candle.setControl(new SolidColor(startIdx, endIdx)
                                    .withColor(new RGBWColor(red, green, blue)));
    }

    @Override
    public void setAnimation(ControlRequest animation) {
        candle.setControl(animation);
    }

    @Override
    public void clearAnimation() {
        candle.setControl(new EmptyAnimation(0));
    }
}
