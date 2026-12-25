package org.ckrobotics.robot.subsystems.led;

import com.ctre.phoenix.led.Animation;
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.signals.AnimationDirectionValue;
import com.ctre.phoenix6.signals.LarsonBounceValue;
import com.ctre.phoenix6.signals.RGBWColor;

import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.ckrobotics.robot.constants.FieldConstants;
import org.littletonrobotics.junction.Logger;

public class LEDSubsystem extends SubsystemBase {
    private static final double DEFAULT_FRAMERATE = 50.0;

    /*
     * Start and end index for LED animations.
     * 0-7 are onboard, 8-399 are an external strip.
     * CANdle supports 8 animation slots (0-7).
     */
    private static final int SLOT0_START_IDX = 0;
    private static final int SLOT0_END_IDX = 7;

    public enum AnimationType {
        EMPTY,
        COLORFLOW,
        FIRE,
        LARSON,
        RAINBOW,
        RGB_FADE,
        SINGLE_FADE,
        STROBE,
        TWINKLE,
        TWINKLE_OFF,
    }

    public enum WantedState {
        DISPLAY_OFF,
        DISPLAY_ROBOT_ARM_NOT_ZEROED,
        DISPLAY_POSE_RESET,
        DISPLAY_ROBOT_ARM_ZEROED,
        DISPLAY_ROBOT_IS_PHYSICALLY_READY_FOR_MATCH,
        DISPLAY_POSE_BASED,
        DISPLAY_ROTATION_BASED,
        DISPLAY_NOT_AT_KICKSTAND_POSITION,
        DISPLAY_ROBOT_ZERO_ACTION,
        DISPLAY_READY_FOR_MATCH,
        DISPLAY_INTAKING_ALGAE,
        DISPLAY_HOLDING_ALGAE,
        DISPLAY_ALIGN_TO_PROCESSOR,
        DISPLAY_SCORE_PROCESSOR,
        DISPLAY_ALIGN_TO_BARGE,
        DISPLAY_SCORE_BARGE,
        DISPLAY_INTAKING_CORAL,
        DISPLAY_INTAKING_CORAL_HORIZONTAL,
        DISPLAY_HOLDING_CORAL_POSE_BASED,
        DISPLAY_HOLDING_CORAL_ROTATION_BASED,
        TAG_NOT_SEEN,
        DISPLAY_ALIGN_TO_TARGET_L_ONE,
        DISPLAY_ALIGN_TO_TARGET_L_TWO,
        DISPLAY_ALIGN_TO_TARGET_L_THREE,
        DISPLAY_ALIGN_TO_TARGET_L_FOUR,
        DISPLAY_CAN_SCORE_L_ONE,
        DISPLAY_CAN_SCORE_L_TWO,
        DISPLAY_CAN_SCORE_L_THREE,
        DISPLAY_CAN_SCORE_L_FOUR,
        DISPLAY_CLIMB_ALIGN,
        DISPLAY_CLIMB_AUTOMATED,
        DISPLAY_CONTROLLERS_ACTIVE,
        DISPLAY_AIM,
        DISPLAY_CLIMB,
        DISPLAY_DEFAULT
    }

    private enum SystemState {
        DISPLAYING_OFF,
        DISPLAYING_ROBOT_ARM_NOT_ZEROED,
        DISPLAYING_POSE_RESETTING,
        DISPLAYING_ROBOT_IS_PHYSICALLY_READY_FOR_MATCH,
        DISPLAYING_ROBOT_ARM_ZEROED,
        DISPLAYING_POSE_BASED,
        DISPLAYING_ROTATION_BASED,
        DISPLAYING_NOT_AT_KICKSTAND_POSITION,
        DISPLAYING_ROBOT_ZERO_ACTION,
        DISPLAYING_READY_FOR_MATCH,
        DISPLAYING_INTAKING_ALGAE,
        DISPLAYING_HOLDING_ALGAE,
        DISPLAYING_ALIGN_TO_PROCESSOR,
        DISPLAYING_SCORE_PROCESSOR,
        DISPLAYING_ALIGN_TO_BARGE,
        DISPLAYING_SCORE_BARGE,
        DISPLAYING_INTAKING_CORAL,
        DISPLAYING_INTAKING_CORAL_HORIZONTAL,
        DISPLAYING_HOLDING_CORAL_POSE_BASED,
        DISPLAYING_HOLDING_CORAL_ROTATION_BASED,
        TAG_NOT_SEEN,
        DISPLAYING_ALIGN_TO_TARGET_L_ONE,
        DISPLAYING_ALIGN_TO_TARGET_L_TWO,
        DISPLAYING_ALIGN_TO_TARGET_L_THREE,
        DISPLAYING_ALIGN_TO_TARGET_L_FOUR,
        DISPLAYING_CAN_SCORE_L_ONE,
        DISPLAYING_CAN_SCORE_L_TWO,
        DISPLAYING_CAN_SCORE_L_THREE,
        DISPLAYING_CAN_SCORE_L_FOUR,
        DISPLAYING_CLIMB_ALIGN,
        DISPLAYING_CLIMB_AUTOMATED,
        DISPLAYING_CONTROLLER_ACTIVE,
        DISPLAYING_AIMING,
        DISPLAYING_CLIMBING,
        DISPLAYING_DEFAULT
    }

    private WantedState wantedAction = WantedState.DISPLAY_OFF;
    private final LEDIO ledIO;

    private SystemState getStateTransition() {
        return switch (wantedAction) {
            case DISPLAY_ROBOT_ARM_ZEROED -> SystemState.DISPLAYING_ROBOT_ARM_ZEROED;
            case DISPLAY_POSE_RESET -> SystemState.DISPLAYING_POSE_RESETTING;
            case DISPLAY_POSE_BASED -> SystemState.DISPLAYING_POSE_BASED;
            case DISPLAY_ROBOT_IS_PHYSICALLY_READY_FOR_MATCH -> SystemState
                    .DISPLAYING_ROBOT_IS_PHYSICALLY_READY_FOR_MATCH;
            case DISPLAY_ROTATION_BASED -> SystemState.DISPLAYING_ROTATION_BASED;
            case DISPLAY_ROBOT_ARM_NOT_ZEROED -> SystemState.DISPLAYING_ROBOT_ARM_NOT_ZEROED;
            case DISPLAY_NOT_AT_KICKSTAND_POSITION -> SystemState.DISPLAYING_NOT_AT_KICKSTAND_POSITION;
            case DISPLAY_READY_FOR_MATCH -> SystemState.DISPLAYING_READY_FOR_MATCH;
            case DISPLAY_ROBOT_ZERO_ACTION -> SystemState.DISPLAYING_ROBOT_ZERO_ACTION;
            case DISPLAY_OFF -> SystemState.DISPLAYING_OFF;
            case DISPLAY_INTAKING_ALGAE -> SystemState.DISPLAYING_INTAKING_ALGAE;
            case DISPLAY_HOLDING_ALGAE -> SystemState.DISPLAYING_HOLDING_ALGAE;
            case DISPLAY_ALIGN_TO_BARGE -> SystemState.DISPLAYING_ALIGN_TO_BARGE;
            case DISPLAY_SCORE_BARGE -> SystemState.DISPLAYING_SCORE_BARGE;
            case DISPLAY_ALIGN_TO_PROCESSOR -> SystemState.DISPLAYING_ALIGN_TO_PROCESSOR;
            case DISPLAY_SCORE_PROCESSOR -> SystemState.DISPLAYING_SCORE_PROCESSOR;
            case DISPLAY_INTAKING_CORAL -> SystemState.DISPLAYING_INTAKING_CORAL;
            case DISPLAY_INTAKING_CORAL_HORIZONTAL -> SystemState.DISPLAYING_INTAKING_CORAL_HORIZONTAL;
            case DISPLAY_HOLDING_CORAL_POSE_BASED -> SystemState.DISPLAYING_HOLDING_CORAL_POSE_BASED;
            case DISPLAY_HOLDING_CORAL_ROTATION_BASED -> SystemState.DISPLAYING_HOLDING_CORAL_ROTATION_BASED;
            case DISPLAY_ALIGN_TO_TARGET_L_ONE -> SystemState.DISPLAYING_ALIGN_TO_TARGET_L_ONE;
            case DISPLAY_ALIGN_TO_TARGET_L_TWO -> SystemState.DISPLAYING_ALIGN_TO_TARGET_L_TWO;
            case DISPLAY_ALIGN_TO_TARGET_L_THREE -> SystemState.DISPLAYING_ALIGN_TO_TARGET_L_THREE;
            case DISPLAY_ALIGN_TO_TARGET_L_FOUR -> SystemState.DISPLAYING_ALIGN_TO_TARGET_L_FOUR;
            case TAG_NOT_SEEN -> SystemState.TAG_NOT_SEEN;
            case DISPLAY_CAN_SCORE_L_ONE -> SystemState.DISPLAYING_CAN_SCORE_L_ONE;
            case DISPLAY_CAN_SCORE_L_TWO -> SystemState.DISPLAYING_CAN_SCORE_L_TWO;
            case DISPLAY_CAN_SCORE_L_THREE -> SystemState.DISPLAYING_CAN_SCORE_L_THREE;
            case DISPLAY_CAN_SCORE_L_FOUR -> SystemState.DISPLAYING_CAN_SCORE_L_FOUR;
            case DISPLAY_CLIMB_ALIGN -> SystemState.DISPLAYING_CLIMB_ALIGN;
            case DISPLAY_CLIMB_AUTOMATED -> SystemState.DISPLAYING_CLIMB_AUTOMATED;
            case DISPLAY_CONTROLLERS_ACTIVE -> SystemState.DISPLAYING_CONTROLLER_ACTIVE;
            case DISPLAY_AIM -> SystemState.DISPLAYING_AIMING;
           case DISPLAY_CLIMB -> SystemState.DISPLAYING_CLIMBING;
            case DISPLAY_DEFAULT -> SystemState.DISPLAYING_DEFAULT;
        };
    }

    public void setWantedAction(WantedState wantedAction) {
        this.wantedAction = wantedAction;
    }

    public LEDSubsystem(LEDIO ledIO) {
        this.ledIO = ledIO;
    }

    @Override
    public void periodic() {

        Logger.recordOutput("Subsystems/LED/WantedState", wantedAction);

        switch (getStateTransition()) {
            case DISPLAYING_READY_FOR_MATCH:
                ledIO.setAnimation(new LarsonAnimation(SLOT0_START_IDX, SLOT0_END_IDX - 30)
                                        .withBounceMode(LarsonBounceValue.Center)
                                        .withSlot(0).withColor(new RGBWColor(0, 255, 0)).withFrameRate(25.0));
                break;
            case DISPLAYING_ROBOT_IS_PHYSICALLY_READY_FOR_MATCH:
                if (FieldConstants.isBlueAlliance()) {
                    ledIO.setAnimation(new LarsonAnimation(SLOT0_START_IDX, SLOT0_END_IDX - 30)
                                            .withBounceMode(LarsonBounceValue.Back)
                                            .withSlot(0).withColor(new RGBWColor(0, 0, 255)).withFrameRate(15.0));
                } else {
                    ledIO.setAnimation(new LarsonAnimation(SLOT0_START_IDX, SLOT0_END_IDX - 30)
                                            .withBounceMode(LarsonBounceValue.Center)
                                            .withSlot(0).withColor(new RGBWColor(255, 0, 0)).withFrameRate(15.0));
                }
                break;
            case DISPLAYING_POSE_RESETTING:
                ledIO.setAnimation(getAnimation(AnimationType.SINGLE_FADE, SLOT0_START_IDX, SLOT0_END_IDX, new Color(255, 255, 255)));
                break;
            case DISPLAYING_ROBOT_ARM_ZEROED:
                ledIO.clearAnimation();
                ledIO.setLEDs(SLOT0_START_IDX, SLOT0_END_IDX, new Color(0, 255, 0));
                break;
            case DISPLAYING_POSE_BASED:
                ledIO.clearAnimation();
                ledIO.setLEDs(SLOT0_START_IDX, SLOT0_END_IDX, new Color(255, 0, 255));
                break;
            case DISPLAYING_ROTATION_BASED:
                ledIO.clearAnimation();
                ledIO.setLEDs(SLOT0_START_IDX, SLOT0_END_IDX, new Color(237, 198, 0));
                break;
            case DISPLAYING_ROBOT_ARM_NOT_ZEROED:
                // ledIO.clearAnimation();
                // ledIO.setLEDs(SLOT0_START_IDX, SLOT0_END_IDX, new Color(255, 30, 0));
                break;
            case DISPLAYING_NOT_AT_KICKSTAND_POSITION:
                ledIO.setLEDs(SLOT0_START_IDX, SLOT0_END_IDX, new Color(255, 100, 230));
                break;
            case DISPLAYING_ROBOT_ZERO_ACTION:
                ledIO.setAnimation(getAnimation(AnimationType.LARSON, SLOT0_START_IDX, SLOT0_END_IDX, new Color(0, 100, 200)));
                break;
            case DISPLAYING_OFF:
                ledIO.clearAnimation();
                ledIO.setLEDs(SLOT0_START_IDX, SLOT0_END_IDX, new Color(0, 0, 0));
                break;
            case DISPLAYING_INTAKING_ALGAE:
                ledIO.setLEDs(SLOT0_START_IDX, SLOT0_END_IDX, new Color(66, 245, 233));
                break;
            case DISPLAYING_HOLDING_ALGAE:
                ledIO.setAnimation(getAnimation(AnimationType.SINGLE_FADE, SLOT0_START_IDX, SLOT0_END_IDX, new Color(66, 245, 233)));
                break;
            case DISPLAYING_ALIGN_TO_BARGE:
                ledIO.setAnimation(getAnimation(AnimationType.SINGLE_FADE, SLOT0_START_IDX, SLOT0_END_IDX, new Color(0, 0, 255)));
                break;
            case DISPLAYING_SCORE_BARGE:
                ledIO.setAnimation(getAnimation(AnimationType.STROBE, SLOT0_START_IDX, SLOT0_END_IDX, new Color(0, 0, 255)));
                break;
            case DISPLAYING_ALIGN_TO_PROCESSOR:
                ledIO.setAnimation(getAnimation(AnimationType.SINGLE_FADE, SLOT0_START_IDX, SLOT0_END_IDX, new Color(255, 0, 25)));
                break;
            case DISPLAYING_SCORE_PROCESSOR:
                ledIO.setAnimation(getAnimation(AnimationType.STROBE, SLOT0_START_IDX, SLOT0_END_IDX, new Color(255, 0, 25)));
                break;
            case DISPLAYING_INTAKING_CORAL:
                ledIO.setLEDs(SLOT0_START_IDX, SLOT0_END_IDX, new Color(255, 255, 255));
                break;
            case DISPLAYING_INTAKING_CORAL_HORIZONTAL:
                ledIO.setLEDs(SLOT0_START_IDX, SLOT0_END_IDX, new Color(200, 100, 255));
                break;
            case DISPLAYING_HOLDING_CORAL_POSE_BASED:
                ledIO.setAnimation(getAnimation(AnimationType.SINGLE_FADE, SLOT0_START_IDX, SLOT0_END_IDX, new Color(255, 0, 255)));
                break;
            case DISPLAYING_HOLDING_CORAL_ROTATION_BASED:
                ledIO.setAnimation(getAnimation(AnimationType.SINGLE_FADE, SLOT0_START_IDX, SLOT0_END_IDX, new Color(237, 198, 0)));
                break;
            case DISPLAYING_ALIGN_TO_TARGET_L_ONE, DISPLAYING_CAN_SCORE_L_ONE:
                ledIO.clearAnimation();
                ledIO.setLEDs(SLOT0_START_IDX, SLOT0_END_IDX, new Color(113, 0, 242));
                break;
            case DISPLAYING_ALIGN_TO_TARGET_L_TWO:
                // ledIO.setAnimation(getAnimation(AnimationType.SINGLE_FADE, SLOT0_START_IDX, SLOT0_END_IDX, new Color(255, 194, 151)));
                ledIO.setLEDs(SLOT0_START_IDX, SLOT0_END_IDX, new Color(0, 0, 0));
                break;
            case DISPLAYING_ALIGN_TO_TARGET_L_THREE:
                // ledIO.setAnimation(getAnimation(AnimationType.SINGLE_FADE, SLOT0_START_IDX, SLOT0_END_IDX, new Color(255, 131, 246)));
                ledIO.setLEDs(SLOT0_START_IDX, SLOT0_END_IDX, new Color(0, 0, 0));
                break;
            case DISPLAYING_ALIGN_TO_TARGET_L_FOUR:
                // ledIO.setAnimation(getAnimation(AnimationType.SINGLE_FADE, SLOT0_START_IDX, SLOT0_END_IDX, new Color(255, 0, 237)));
                ledIO.setLEDs(SLOT0_START_IDX, SLOT0_END_IDX, new Color(0, 0, 0));
                break;
            case TAG_NOT_SEEN:
                ledIO.setAnimation(getAnimation(AnimationType.STROBE, SLOT0_START_IDX, SLOT0_END_IDX, new Color(255, 0, 0)));
                break;
            case DISPLAYING_CAN_SCORE_L_TWO:
                // ledIO.setAnimation(getAnimation(AnimationType.STROBE, SLOT0_START_IDX, SLOT0_END_IDX, new Color(255, 194, 151)));
                ledIO.setLEDs(SLOT0_START_IDX, SLOT0_END_IDX, new Color(0, 0, 0));
                break;
            case DISPLAYING_CAN_SCORE_L_THREE:
                // ledIO.setAnimation(getAnimation(AnimationType.STROBE, SLOT0_START_IDX, SLOT0_END_IDX, new Color(255, 131, 246)));
                ledIO.setLEDs(SLOT0_START_IDX, SLOT0_END_IDX, new Color(0, 0, 0));
                break;
            case DISPLAYING_CAN_SCORE_L_FOUR:
                // ledIO.setAnimation(getAnimation(AnimationType.STROBE, SLOT0_START_IDX, SLOT0_END_IDX, new Color(SLOT0_START_IDX, SLOT0_END_IDX, new Color(255))));
                ledIO.setLEDs(SLOT0_START_IDX, SLOT0_END_IDX, new Color(0, 0, 0));
                break;
            case DISPLAYING_CLIMB_ALIGN:
                ledIO.setAnimation(getAnimation(AnimationType.SINGLE_FADE, SLOT0_START_IDX, SLOT0_END_IDX, new Color(40, 255, 0)));
                break;
            case DISPLAYING_CLIMB_AUTOMATED:
                ledIO.setAnimation(getAnimation(AnimationType.FIRE, SLOT0_START_IDX, SLOT0_END_IDX, new Color(10, 0, 200)));
                break;
            case DISPLAYING_CONTROLLER_ACTIVE:
                ledIO.setAnimation(getAnimation(AnimationType.RAINBOW, SLOT0_START_IDX, SLOT0_END_IDX, new Color(2, 9, 10)));
                break;
            case DISPLAYING_AIMING:
                ledIO.setLEDs(SLOT0_START_IDX, SLOT0_END_IDX, new Color(0, 255, 0));
                break;
            case DISPLAYING_CLIMBING:
                ledIO.setLEDs(SLOT0_START_IDX, SLOT0_END_IDX, new Color(0, 0, 255));
                break;
            case DISPLAYING_DEFAULT:
                ledIO.setLEDs(SLOT0_START_IDX, SLOT0_END_IDX, new Color(255, 255, 255));
                break;
            default:
                System.out.println("Fell through on LED commands");
                break;
        }
    }

    private static ControlRequest getAnimation(AnimationType type, int startIdx, int endIdx, Color color) {
        return getAnimation(type, startIdx, endIdx, color, DEFAULT_FRAMERATE);
    }

    private static ControlRequest getAnimation(AnimationType type, int startIdx, int endIdx, Color color, double frameRate) {
        return switch (type) {
            default -> new StrobeAnimation(startIdx, endIdx)
                                    .withSlot(0).withColor(new RGBWColor(color)).withFrameRate(frameRate);
            case EMPTY -> new EmptyAnimation(0);
            case SINGLE_FADE -> new SingleFadeAnimation(startIdx, endIdx)
                                    .withSlot(0).withColor(new RGBWColor(color)).withFrameRate(frameRate);
            case FIRE -> new FireAnimation(startIdx, endIdx)
                                    .withBrightness(1.0)
                                    .withSparking(0.2)
                                    .withCooling(0.2)
                                    .withSlot(0).withFrameRate(frameRate);
            case LARSON -> new LarsonAnimation(startIdx, endIdx)
                                    .withBounceMode(LarsonBounceValue.Back)
                                    .withSlot(0).withColor(new RGBWColor(color)).withFrameRate(frameRate);
            case TWINKLE -> new TwinkleAnimation(startIdx, endIdx)
                                    .withMaxLEDsOnProportion(0.88)
                                    .withSlot(0).withColor(new RGBWColor(color)).withFrameRate(frameRate);
            case RAINBOW -> new RainbowAnimation(startIdx, endIdx)
                                    .withBrightness(1.0)
                                    .withDirection(AnimationDirectionValue.Forward)
                                    .withSlot(0).withFrameRate(frameRate);
        };
    }
}
