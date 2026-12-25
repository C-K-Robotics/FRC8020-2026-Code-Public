package org.ckrobotics.robot.autos;

import edu.wpi.first.math.Pair;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTableValue;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.Command;
import org.ckrobotics.robot.RobotContainer;

import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.stream.Collectors;
import java.util.stream.Stream;

/**
 * A {@link edu.wpi.first.wpilibj.smartdashboard.SendableChooser} for selecting an autonomous program.
 * <br/><br/>
 * <p>
 * How to add a new autonomous program.
 *     <ol>
 *         <li>
 *             Add a new value to {@link Auto}<br/>
 *             The name of the value should use screaming snake case
 *             </li>
 *             <li>
 *                 Add a new method in {@link AutoFactory} that returns a {@link edu.wpi.first.wpilibj2.command.Command}.
 *             </li>
 *             <li>
 *                 Add a new {@link AutoProgram} to {@link AutoChooser#AUTO_PROGRAMS}.
 *             </li>
 *             <li>
 *                 Implement the autonomous program factory method.
 *             </li>
 *             <li>
 *                 Test, test, and test some more.
 *             </li>
 *         </ol>
 * </p>
 */
public class AutoChooser extends SendableChooser<Auto> {

    private static final List<AutoProgram> AUTO_PROGRAMS = List.of(
            new AutoProgram(Auto.IDLE, "IDLE", AutoFactory::createIdleCommand),
            // new AutoProgram(Auto.MARK_PICKUP_TEST, "Mark Pickup test", AutoFactory::createMarkTestAuto),
            // new AutoProgram(Auto.KLA, "3x Far left, KLA", AutoFactory::createKLAAuto),
            // new AutoProgram(Auto.DCB, "3x Far right, DCB", AutoFactory::createDCBAuto),
            // new AutoProgram(Auto.ABBA, "4x Far left, ABBA", AutoFactory::createABBAAuto),
            // new AutoProgram(Auto.BABA, "4x Far right, BABA", AutoFactory::createBABAAuto),
            // new AutoProgram(Auto.IKLJ, "4x Left, IKLJ", AutoFactory::createIKLJAuto),
            // new AutoProgram(Auto.FDCE, "4x Right, FDCE", AutoFactory::createFDCEAuto),
            // new AutoProgram(Auto.JKLAB, "5x Left, JKLAB", AutoFactory::createJKLABAuto),
            // new AutoProgram(Auto.EDCBA, "5x Left, EDCBA", AutoFactory::createEDCBAAuto),
            new AutoProgram(Auto.ODOMETRY_TEST, "ODOMETRY_TEST", AutoFactory::createODOMETRY_TESTAuto),
            new AutoProgram(Auto.BLUE1_LT_LT, "BLUE1_LT_LT", AutoFactory::createBlue1LTLTAuto),
            new AutoProgram(Auto.BLUE2_RT_RT, "BLUE2_RT_RT", AutoFactory::createBlue2RTRTAuto),
            new AutoProgram(Auto.BLUE3_OUTPOST_DEPOT, "BLUE3_OUTPOST_DEPOT", AutoFactory::createBlue3OutpostDepotAuto),
            new AutoProgram(Auto.BLUE4_RT_OUTPOST, "BLUE4_RT_OUTPOST", AutoFactory::createBlue4RTOutpostAuto),
            new AutoProgram(Auto.BLUE5_LT_DEPOT, "BLUE5_LT_DEPOT", AutoFactory::createBlue5LTDepotAuto),
            new AutoProgram(Auto.BLUE6_OUTPOST_TOWER, "BLUE6_OUTPOST_TOWER", AutoFactory::createBlue6OutpostTowerAuto),
            new AutoProgram(Auto.BLUE7_HUB_OUTPOST, "BLUE7_HUB_OUTPOST", AutoFactory::createBlue7HubOutpostAuto),
            new AutoProgram(Auto.BLUE8_HUB_DEPOT, "BLUE8_HUB_DEPOT", AutoFactory::createBlue8HubDepotAuto),
            new AutoProgram(Auto.BLUE9_RT_PASS_OUTPOST, "BLUE9_RT_PASS_OUTPOST", AutoFactory::createBlue9RTPassOutpostAuto),
            new AutoProgram(Auto.BLUE10_RT_RT_OUTPOST, "BLUE10_RT_RT_OUTPOST", AutoFactory::createBlue10RTRTOutpostAuto),
            new AutoProgram(Auto.BLUE11_LT_PASS_DEPOT, "BLUE11_LT_PASS_DEPOT", AutoFactory::createBlue11LTPassDepotAuto),
            new AutoProgram(Auto.BLUE12_LT_LT_DEPOT, "BLUE12_LT_LT_DEPOT", AutoFactory::createBlue12LTLTDepotAuto),
            new AutoProgram(Auto.RED1_LT_LT, "RED1_LT_LT", AutoFactory::createRed1LTLTAuto),
            new AutoProgram(Auto.RED2_RT_RT, "RED2_RT_RT", AutoFactory::createRed2RTRTAuto),
            new AutoProgram(Auto.RED3_OUTPOST_DEPOT, "RED3_OUTPOST_DEPOT", AutoFactory::createRed3OutpostDepotAuto),
            new AutoProgram(Auto.RED4_RT_OUTPOST, "RED4_RT_OUTPOST", AutoFactory::createRed4RTOutpostAuto),
            new AutoProgram(Auto.RED5_LT_DEPOT, "RED5_LT_DEPOT", AutoFactory::createRed5LTDepotAuto),
            new AutoProgram(Auto.RED6_OUTPOST_TOWER, "RED6_OUTPOST_TOWER", AutoFactory::createRed6OutpostTowerAuto),
            new AutoProgram(Auto.RED7_HUB_OUTPOST, "RED7_HUB_OUTPOST", AutoFactory::createRed7HubOutpostAuto),
            new AutoProgram(Auto.RED8_HUB_DEPOT, "RED8_HUB_DEPOT", AutoFactory::createRed8HubDepotAuto),
            new AutoProgram(Auto.RED9_RT_PASS_OUTPOST, "RED9_RT_PASS_OUTPOST", AutoFactory::createRed9RTPassOutpostAuto),
            new AutoProgram(Auto.RED10_RT_RT_OUTPOST, "RED10_RT_RT_OUTPOST", AutoFactory::createRed10RTRTOutpostAuto),
            new AutoProgram(Auto.RED11_LT_PASS_DEPOT, "RED11_LT_PASS_DEPOT", AutoFactory::createRed11LTPassDepotAuto),
            new AutoProgram(Auto.RED12_LT_LT_DEPOT, "RED12_LT_LT_DEPOT", AutoFactory::createRed12LTLTDepotAuto)
    );
    /**
     * Create a new <code>AutoChooser</code>
     *
     * @param robotContainer A {@link RobotContainer}
     * @return A new <code>AutoChooser</code> populated with the programs defined in the private field {@link AutoChooser#AUTO_PROGRAMS}.
     */
    public static AutoChooser create(final RobotContainer robotContainer) {
        var autoFactories = Stream.of(DriverStation.Alliance.values())
                .map(alliance -> Map.entry(alliance, new AutoFactory(alliance, robotContainer)))
                .collect(Collectors.toMap(Map.Entry::getKey, Map.Entry::getValue));
        var programs = AUTO_PROGRAMS.stream()
                .map(program -> Map.entry(program.getAuto(), program))
                .collect(Collectors.toMap(Map.Entry::getKey, Map.Entry::getValue));

        var autoChooser = new AutoChooser(programs, autoFactories);

        AUTO_PROGRAMS.forEach(program -> {
            if (program.getAuto() == Auto.IDLE) {
                autoChooser.setDefaultOption(program.getLabel(), program.getAuto());
            } else {
                autoChooser.addOption(program.getLabel(), program.getAuto());
            }
        });

        autoChooser.reset(null);
        // --- ELASTIC CHANGE START ---
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putData("Auto Picker", autoChooser);
        
        // --- ELASTIC CHANGE END ---
        return autoChooser;
    }

    public void update() {
        var selected = getSelected();
        if (selected == null) {
            return; 
        }
        Stream.of(DriverStation.Alliance.values()).forEach(alliance -> {
            commandCache
                    .get(alliance)
                    .computeIfAbsent(
                            selected, auto -> Pair.of(loadStartingPose(alliance, auto), loadCommand(alliance, auto)));
        });
    }

    /**
     * Reset the caches behind this <code>AutoChooser</code>
     *
     * @param key Optional {@link edu.wpi.first.networktables.NetworkTable} key.
     *            If provided the selected value of the entry at this location will also be reset.
     */
    public void reset(final String key) {
        Stream.of(DriverStation.Alliance.values())
                .forEach(alliance -> commandCache.get(alliance).clear());

        if (key != null) {
            var table = NetworkTableInstance.getDefault().getTable(key);
            table.putValue("selected", NetworkTableValue.makeString("%s".formatted(Auto.IDLE)));
        }
    }

    /**
     * Get the {@link Command} for the selected autonomous program, if available.
     *
     * @return The {@link Command} for the selected autonomous program as an {@link Optional} if available,
     * otherwise {@link Optional#empty}.
     */
    public Optional<Command> getSelectedCommand() {
        var selected = getSelected();
        if (selected == null) {
            return Optional.empty();
        }
        var alliance = AllianceUtil.getAlliance();

        return Optional.ofNullable(commandCache.get(alliance).get(selected)).map(Pair::getSecond);
    }

    public Optional<Pose2d> getStartingPose() {
        var selected = getSelected();

        var alliance = AllianceUtil.getAlliance();

        return Optional.ofNullable(commandCache.get(alliance).get(selected)).map(Pair::getFirst);
    }

    public AutoProgram getProgram() {
        return programs.get(getSelected());
    }

    public static class AllianceUtil {
        // TODO (Jim): Please figure out how to sovle this problem
        public static DriverStation.Alliance getAlliance() {
            return DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue);
        }
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        super.initSendable(builder);

        builder.publishConstString("selected", "%s".formatted(Auto.IDLE));
    }

    private Command loadCommand(final DriverStation.Alliance alliance, final Auto auto) {
        var program = programs.get(auto);

        System.out.printf("Loading command %s/%s\n", alliance, auto);

        return program.getCommand(autoFactories.get(alliance));
    }

    private Pose2d loadStartingPose(final DriverStation.Alliance alliance, final Auto auto) {
        var program = programs.get(auto);

        System.out.printf("Loading command %s/%s\n", alliance, auto);

        return program.getStartingPose(autoFactories.get(alliance));
    }

    private final Map<Auto, AutoProgram> programs;

    private final Map<DriverStation.Alliance, Map<Auto, Pair<Pose2d, Command>>> commandCache;

    private final Map<DriverStation.Alliance, AutoFactory> autoFactories;

    private AutoChooser(
            final Map<Auto, AutoProgram> programs, final Map<DriverStation.Alliance, AutoFactory> autoFactories) {
        this.programs = programs;
        this.autoFactories = autoFactories;
        commandCache = Stream.of(DriverStation.Alliance.values())
                .map(alliance -> Map.entry(alliance, new HashMap<Auto, Pair<Pose2d, Command>>()))
                .collect(Collectors.toMap(Map.Entry::getKey, Map.Entry::getValue));
    }
}
