package org.ckrobotics.robot.util;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import org.ckrobotics.robot.constants.Constants;

public class OperatorDashboard {

    private SendableChooser<Constants.SuperstructureConstants.AutomationLevel> automationLevelSendableChooser =
            new SendableChooser<>();

    public OperatorDashboard() {
        automationLevelSendableChooser.setDefaultOption(
                "Auto Score", Constants.SuperstructureConstants.AutomationLevel.AUTO_SCORE);
        automationLevelSendableChooser.addOption(
                "Auto Drive", Constants.SuperstructureConstants.AutomationLevel.AUTO_DRIVE_AND_MANUAL_SCORE);
        automationLevelSendableChooser.addOption(
                "Manual", Constants.SuperstructureConstants.AutomationLevel.MANUAL);

        SmartDashboard.putData(
                "Operator/AutomationLevel",
                automationLevelSendableChooser
        );

    }

    public Constants.SuperstructureConstants.AutomationLevel getAutomationLevel() {
        return automationLevelSendableChooser.getSelected();
    }
}
