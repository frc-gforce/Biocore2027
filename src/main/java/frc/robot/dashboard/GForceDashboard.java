package frc.robot.dashboard;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringSubscriber;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.intakexshooter.SpeedLookupTable;
import frc.robot.subsystems.swervedrive.SwerveDriveSubsystem;
import frc.robot.utils.FieldUtils;
import frc.robot.utils.LimelightUtils;
import swervelib.SwerveModule;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleSupplier;

/**
 * Publishes everything the G-Force Elastic dashboard shows, under the NetworkTables table {@code /GForce}.
 * <p>
 * Call {@link #periodic()} every robot loop (from {@code Robot.robotPeriodic()}).
 * <p>
 * Topics (all under {@code /GForce}):
 * <ul>
 *   <li>{@code Match/*} – period, shift, time left, our hub timeline</li>
 *   <li>{@code Hub/*} – is our hub active, can we score, warning, time to next change, driver message</li>
 *   <li>{@code Shooter/*} – hub distance, aim error, RPM needed vs actual, ready to shoot</li>
 *   <li>{@code Motors/*} – arrays (one item per motor): names, output, RPM, current, temperature, connected</li>
 *   <li>{@code Robot/*} – battery, CAN, mode, speed, vision</li>
 *   <li>{@code Auto/*} – selected auto, distance from the auto's start pose</li>
 *   <li>{@code Checks/*} – pre-match checklist</li>
 * </ul>
 * The field (robot, auto path, start pose, hub, vision) is the Field2d {@code /SmartDashboard/GForce Field}.
 */
public class GForceDashboard {
    /** Start-pose check: robot must be this close (meters) to the auto start position... */
    private static final double START_TOLERANCE_METERS = 0.3;
    /** ...and facing within this many degrees of the start heading. */
    private static final double START_TOLERANCE_DEGREES = 10;
    /** Battery check threshold before a match. */
    private static final double MIN_BATTERY_VOLTS = 12.3;
    /** Slow data (motors, checks) is published every N loops (5 loops = 10 Hz). */
    private static final int SLOW_DIVIDER = 5;

    private static final String SHIFT_FMS = "FMS (real game data)";
    private static final String SHIFT_WE_WON = "Practice: we won AUTO";
    private static final String SHIFT_WE_LOST = "Practice: we lost AUTO";

    private final NetworkTable table = NetworkTableInstance.getDefault().getTable("GForce");
    private final StringSubscriber selectedAuto = NetworkTableInstance.getDefault()
            .getStringTopic("/SmartDashboard/Auto/active").subscribe("");

    private final SwerveDriveSubsystem swerveDrive;
    private final DoubleSupplier shooterRpm;
    private final AutoPreview autoPreview;
    private final SpeedLookupTable speedLookupTable = new SpeedLookupTable();
    private final Field2d field = new Field2d();
    private final SendableChooser<String> shiftOverride = new SendableChooser<>();
    private final List<MotorTelemetry> motors = new ArrayList<>();

    private int loop = 0;
    private boolean wasAuto = false;
    private boolean wasTeleop = false;
    private double modeStartTime = 0;
    /** DS match time when the current mode started, to detect a timer that counts up instead of down. */
    private double firstMatchTime = Double.NaN;

    private String previewedAuto = null;
    private Boolean previewedRed = null;
    private Optional<Pose2d> autoStartPose = Optional.empty();

    /**
     * @param swerveDrive the drivetrain (pose, speed, swerve motors)
     * @param shooterRpm  current flywheel speed in RPM
     * @param autoPreview paths of every auto, for the field preview and start-pose check
     */
    public GForceDashboard(SwerveDriveSubsystem swerveDrive, DoubleSupplier shooterRpm, AutoPreview autoPreview) {
        this.swerveDrive = swerveDrive;
        this.shooterRpm = shooterRpm;
        this.autoPreview = autoPreview;

        SmartDashboard.putData("GForce Field", field);

        // Lets the drive team practice shifts without an FMS. Ignored when the FMS is attached.
        shiftOverride.setDefaultOption(SHIFT_FMS, SHIFT_FMS);
        shiftOverride.addOption(SHIFT_WE_WON, SHIFT_WE_WON);
        shiftOverride.addOption(SHIFT_WE_LOST, SHIFT_WE_LOST);
        SmartDashboard.putData("Shift Override", shiftOverride);

        table.getEntry("Shooter/MinDistance").setDouble(SpeedLookupTable.MIN_DISTANCE);
        table.getEntry("Shooter/MaxDistance").setDouble(SpeedLookupTable.MAX_DISTANCE);

        for (SwerveModule module : swerveDrive.getSwerveDrive().getModules()) {
            String name = module.configuration.name;
            addMotor(name + " Drive", module.getDriveMotor().getMotor());
            addMotor(name + " Steer", module.getAngleMotor().getMotor());
        }
    }

    /**
     * Adds a motor to the dashboard's motor table.
     *
     * @param motor a raw controller ({@code TalonFX}, {@code SparkMax}...), e.g. {@code myMotor.getMotor()}
     */
    public void addMotor(String name, Object motor) {
        MotorTelemetry telemetry = MotorTelemetry.of(name, motor);
        if (telemetry != null) {
            motors.add(telemetry);
        }
    }

    public void periodic() {
        loop++;
        Pose2d pose = swerveDrive.getPose();
        boolean red = FieldUtils.isRedTeam();

        publishMatch();
        publishShooter(pose);
        publishField(pose, red);
        publishAuto(pose, red);

        if (loop % SLOW_DIVIDER == 0) {
            publishMotors();
            publishRobot();
            publishChecks();
        }
    }

    // ---------------------------------------------------------------- match / shifts

    private void publishMatch() {
        boolean auto = DriverStation.isAutonomousEnabled();
        boolean teleop = DriverStation.isTeleopEnabled();
        if (auto != wasAuto || teleop != wasTeleop) {
            modeStartTime = Timer.getFPGATimestamp();
            firstMatchTime = Double.NaN;
        }
        wasAuto = auto;
        wasTeleop = teleop;

        double matchTime = getMatchTime(auto, teleop);
        Alliance ours = DriverStation.getAlliance().orElse(null);
        Alliance firstInactive = getFirstInactive(ours);
        MatchShifts.State s = MatchShifts.compute(auto, teleop, matchTime, ours, firstInactive);

        table.getEntry("Match/Time").setDouble(auto || teleop ? matchTime : -1);
        table.getEntry("Match/Phase").setString(s.phase().label);
        table.getEntry("Match/PhaseIndex").setInteger(s.phase().ordinal());
        table.getEntry("Match/PhaseTimeLeft").setDouble(s.phaseTimeLeft());
        table.getEntry("Match/Timeline").setBooleanArray(s.timeline());
        table.getEntry("Match/ScheduleKnown").setBoolean(s.scheduleKnown());
        table.getEntry("Match/Alliance").setString(ours == null ? "?" : ours.name());
        table.getEntry("Match/FirstInactive").setString(firstInactive == null ? "?" : firstInactive.name());
        table.getEntry("Match/WonAuto").setBoolean(s.weWonAuto());

        table.getEntry("Hub/Active").setBoolean(s.ourActive());
        table.getEntry("Hub/OpponentActive").setBoolean(s.opponentActive());
        table.getEntry("Hub/CanScore").setBoolean(s.canScore());
        table.getEntry("Hub/Warning").setBoolean(s.warning());
        table.getEntry("Hub/ChangeIn").setDouble(s.secondsToChange());
        table.getEntry("Hub/Message").setString(driverMessage(s));
    }

    /**
     * Seconds left in the current period. With the FMS (or DS practice mode) this comes from the DS.
     * Otherwise (plain enable at home) the DS gives -1 or counts up, so we time the period ourselves.
     */
    private double getMatchTime(boolean auto, boolean teleop) {
        if (!auto && !teleop) {
            return -1;
        }
        double ds = DriverStation.getMatchTime();
        if (Double.isNaN(firstMatchTime)) {
            firstMatchTime = ds;
        }
        boolean countingUp = ds > firstMatchTime + 0.5;
        if (ds >= 0 && !countingUp && !(ds == 0 && !DriverStation.isFMSAttached())) {
            return ds;
        }
        double length = auto ? MatchShifts.AUTO_LENGTH : MatchShifts.TELEOP_LENGTH;
        return Math.max(0, length - (Timer.getFPGATimestamp() - modeStartTime));
    }

    private Alliance getFirstInactive(Alliance ours) {
        Alliance fromFms = MatchShifts.parseGameData(DriverStation.getGameSpecificMessage());
        if (fromFms != null || DriverStation.isFMSAttached() || ours == null) {
            return fromFms;
        }
        Alliance other = ours == Alliance.Red ? Alliance.Blue : Alliance.Red;
        String override = shiftOverride.getSelected();
        if (SHIFT_WE_WON.equals(override)) {
            return ours;
        }
        if (SHIFT_WE_LOST.equals(override)) {
            return other;
        }
        return null;
    }

    private static String driverMessage(MatchShifts.State s) {
        return switch (s.phase()) {
            case DISABLED -> "DISABLED";
            case AUTO -> "AUTO - SCORE!";
            case END_GAME -> "END GAME - SCORE + CLIMB";
            default -> {
                if (!s.scheduleKnown()) {
                    yield "SHIFT ORDER UNKNOWN";
                }
                // The countdown itself is shown under the message by the dashboard widget.
                if (s.ourActive() && s.warning()) {
                    yield "SHOOT NOW!";
                }
                if (s.ourActive()) {
                    yield "SHOOT";
                }
                if (s.canScore()) {
                    yield "LAST SHOTS";
                }
                yield "HOLD - COLLECT / DEFEND";
            }
        };
    }

    // ---------------------------------------------------------------- shooter

    private void publishShooter(Pose2d pose) {
        Translation2d hub = FieldUtils.getHubPose();
        double distance = pose.getTranslation().getDistance(hub);
        Rotation2d targetHeading = hub.minus(pose.getTranslation()).getAngle()
                .plus(Rotation2d.fromDegrees(ShooterConstants.HEADING_OFFSET_DEGREES));
        double angleError = MathUtil.inputModulus(targetHeading.minus(pose.getRotation()).getDegrees(), -180, 180);
        double neededRpm = speedLookupTable.getSpeed(distance);
        double actualRpm = shooterRpm.getAsDouble();

        boolean inRange = distance >= SpeedLookupTable.MIN_DISTANCE && distance <= SpeedLookupTable.MAX_DISTANCE;
        boolean aimed = Math.abs(angleError) <= 2.0;
        boolean atSpeed = Math.abs(neededRpm - actualRpm) < ShooterConstants.READY_TOLERANCE_RPM;

        table.getEntry("Shooter/HubDistance").setDouble(distance);
        table.getEntry("Shooter/AngleError").setDouble(angleError);
        table.getEntry("Shooter/NeededRPM").setDouble(neededRpm);
        table.getEntry("Shooter/ActualRPM").setDouble(actualRpm);
        table.getEntry("Shooter/InRange").setBoolean(inRange);
        table.getEntry("Shooter/Aimed").setBoolean(aimed);
        table.getEntry("Shooter/AtSpeed").setBoolean(atSpeed);
        table.getEntry("Shooter/InAllianceZone").setBoolean(FieldUtils.isInAllianceSide(pose));
    }

    // ---------------------------------------------------------------- field + auto

    private void publishField(Pose2d pose, boolean red) {
        field.setRobotPose(pose);
        field.getObject("Hub").setPose(new Pose2d(FieldUtils.getHubPose(), Rotation2d.kZero));
        if (LimelightUtils.hasTarget()) {
            field.getObject("Vision").setPose(LimelightUtils.getPose2d());
        } else {
            field.getObject("Vision").setPoses();
        }
    }

    private void publishAuto(Pose2d pose, boolean red) {
        String auto = selectedAuto.get();
        if (!auto.equals(previewedAuto) || previewedRed == null || previewedRed != red) {
            previewedAuto = auto;
            previewedRed = red;
            autoStartPose = autoPreview.getStartPose(auto, red);
            field.getObject("Auto Path").setPoses(autoPreview.getPoses(auto, red));
            autoStartPose.ifPresentOrElse(
                    p -> field.getObject("Auto Start").setPose(p),
                    () -> field.getObject("Auto Start").setPoses());
        }

        table.getEntry("Auto/Selected").setString(auto);
        table.getEntry("Auto/HasStartPose").setBoolean(autoStartPose.isPresent());
        if (autoStartPose.isPresent()) {
            Pose2d start = autoStartPose.get();
            double dist = pose.getTranslation().getDistance(start.getTranslation());
            double headingErr = Math.abs(MathUtil.inputModulus(
                    start.getRotation().minus(pose.getRotation()).getDegrees(), -180, 180));
            table.getEntry("Auto/StartDistance").setDouble(dist);
            table.getEntry("Auto/StartHeadingError").setDouble(headingErr);
            table.getEntry("Auto/AtStart").setBoolean(dist <= START_TOLERANCE_METERS && headingErr <= START_TOLERANCE_DEGREES);
        } else {
            table.getEntry("Auto/StartDistance").setDouble(-1);
            table.getEntry("Auto/StartHeadingError").setDouble(-1);
            table.getEntry("Auto/AtStart").setBoolean(false);
        }
    }

    // ---------------------------------------------------------------- motors / robot / checks

    private void publishMotors() {
        int n = motors.size();
        String[] names = new String[n];
        double[] output = new double[n];
        double[] rpm = new double[n];
        double[] current = new double[n];
        double[] temp = new double[n];
        boolean[] connected = new boolean[n];
        for (int i = 0; i < n; i++) {
            MotorTelemetry m = motors.get(i);
            m.update();
            names[i] = m.name;
            output[i] = m.output;
            rpm[i] = m.rpm;
            current[i] = m.current;
            temp[i] = m.temperature;
            connected[i] = m.connected;
        }
        table.getEntry("Motors/Names").setStringArray(names);
        table.getEntry("Motors/Output").setDoubleArray(output);
        table.getEntry("Motors/RPM").setDoubleArray(rpm);
        table.getEntry("Motors/Current").setDoubleArray(current);
        table.getEntry("Motors/Temperature").setDoubleArray(temp);
        table.getEntry("Motors/Connected").setBooleanArray(connected);
    }

    private boolean allMotorsConnected() {
        return motors.stream().allMatch(m -> m.connected);
    }

    private void publishRobot() {
        ChassisSpeeds speeds = swerveDrive.getSwerveDrive().getRobotVelocity();
        String mode = DriverStation.isEStopped() ? "E-STOP"
                : DriverStation.isDisabled() ? "Disabled"
                : DriverStation.isAutonomous() ? "Auto"
                : DriverStation.isTest() ? "Test" : "Teleop";

        table.getEntry("Robot/Battery").setDouble(RobotController.getBatteryVoltage());
        table.getEntry("Robot/BrownedOut").setBoolean(RobotController.isBrownedOut());
        table.getEntry("Robot/CANUtilization").setDouble(RobotController.getCANStatus().percentBusUtilization * 100.0);
        table.getEntry("Robot/Mode").setString(mode);
        table.getEntry("Robot/Speed").setDouble(Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond));
        table.getEntry("Robot/VisionTags").setInteger(LimelightUtils.getTagCount());
        table.getEntry("Robot/FMSAttached").setBoolean(DriverStation.isFMSAttached());
        table.getEntry("Robot/MatchNumber").setInteger(DriverStation.getMatchNumber());
        table.getEntry("Robot/EventName").setString(DriverStation.getEventName());
    }

    private void publishChecks() {
        String auto = selectedAuto.get();
        boolean autoChosen = !auto.isEmpty() && !auto.equalsIgnoreCase("None");
        boolean atStart = table.getEntry("Auto/AtStart").getBoolean(false);

        String[] names = {
                "Driver Station",
                "Alliance set",
                "Joystick (port 0)",
                "Auto selected",
                "Robot on auto start",
                String.format("Battery >= %.1fV", MIN_BATTERY_VOLTS),
                "All motors connected",
                "Vision sees tags",
                "FMS attached",
        };
        boolean[] pass = {
                DriverStation.isDSAttached(),
                DriverStation.getAlliance().isPresent(),
                DriverStation.isJoystickConnected(0),
                autoChosen,
                atStart,
                RobotController.getBatteryVoltage() >= MIN_BATTERY_VOLTS,
                allMotorsConnected(),
                LimelightUtils.getTagCount() > 0,
                DriverStation.isFMSAttached(),
        };
        boolean all = true;
        for (int i = 0; i < pass.length - 1; i++) { // FMS is info only
            all &= pass[i];
        }
        table.getEntry("Checks/Names").setStringArray(names);
        table.getEntry("Checks/Pass").setBooleanArray(pass);
        table.getEntry("Checks/AllPass").setBoolean(all);
    }
}
