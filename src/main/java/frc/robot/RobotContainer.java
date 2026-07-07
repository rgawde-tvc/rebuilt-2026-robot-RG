package frc.robot;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;

import frc.robot.aesthetic.candle.CandleSubsystem;
import frc.robot.build.BuildConstants;
import frc.robot.drivetrain.OdometryDrivetrain;
import frc.robot.field.FieldZoning;
import frc.robot.intake.IntakeSubsystem;
import frc.robot.launcher.LauncherAssembly;
import frc.robot.spindexer.SpindexerSubsystem;
import frc.robot.target.LaunchTarget;
import frc.robot.target.TargetSelector;
import frc.robot.time.HubStatus;
import frc.robot.time.MatchTime;
import frc.robot.trajectory.Trajectory;
import frc.robot.vision.VisionSubsystem;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

import java.util.Optional;
import java.util.Set;
import static edu.wpi.first.units.Units.Value;

public class RobotContainer {
    private final Pigeon2 pigeon = new Pigeon2(26); 
    private final OdometryDrivetrain drivetrain = new OdometryDrivetrain();
    private final CandleSubsystem candle = new CandleSubsystem();
    
    private final VisionSubsystem vision = new VisionSubsystem((pose, timestamp, distance, ambiguity, numTargets) -> {
        if (Constants.Toggles.USE_VISION && Constants.Toggles.DRIVEBASE_ENABLED) {
            drivetrain.addVisionMeasurement(pose, timestamp);
        }
    });
    
    private final LauncherAssembly launcher = new LauncherAssembly();
    private final SpindexerSubsystem spindexer = new SpindexerSubsystem();
    private final IntakeSubsystem intake = new IntakeSubsystem();

    private final CommandXboxController driverController =
            new CommandXboxController(DriveConfig.DRIVER_CONTROLLER_PORT);
    private final CommandXboxController operatorController =
            new CommandXboxController(DriveConfig.OPERATOR_CONTROLLER_PORT);

    private final Field2d field = new Field2d();
    private final StructPublisher<Pose2d> posePublisher = NetworkTableInstance.getDefault()
            .getStructTopic("Robot Pose2d", Pose2d.struct).publish();
    private final StructPublisher<Pose3d> pose3dPublisher = NetworkTableInstance.getDefault()
            .getStructTopic("Robot Pose3d", Pose3d.struct).publish();

    private final SendableChooser<Command> autoChooser;

    public RobotContainer() {
        initLogger();
        initAuto();
        autoChooser = AutoBuilder.buildAutoChooser();
        initDashboard();
        initBindings();
    }

    private void initLogger() {
        Logger.recordMetadata("gitSHA", BuildConstants.GIT_SHA);
        if (Robot.isReal()) {
            Logger.addDataReceiver(new WPILOGWriter()); 
            Logger.addDataReceiver(new NT4Publisher()); 
        }
        Logger.start();
    }

    private void initDashboard() {
        SmartDashboard.putData("Auto Chooser", autoChooser);
        SmartDashboard.putData("Drive Config", DriveConfig.getSendable());
        SmartDashboard.putData("Field", field);
        posePublisher.set(Pose2d.kZero);
        pose3dPublisher.set(Pose3d.kZero);
        SmartDashboard.putData("Field Zoning", FieldZoning.getSendable(drivetrain::getPose2d, () -> DriveConfig.trenchLauncherStowDistance));
        SmartDashboard.putData("Match Time", MatchTime.getSendable());
        SmartDashboard.putData("Hub Status", HubStatus.getSendable());
        SmartDashboard.putData("Target Selector", TargetSelector.getSendable());
        
        if (Constants.Toggles.DRIVEBASE_ENABLED) SmartDashboard.putData("Drivetrain", drivetrain);
        if (Constants.Toggles.USE_VISION) SmartDashboard.putData("Vision", vision);
        if (Constants.Toggles.SHOOTER_ENABLED || Constants.Toggles.FEEDER_ENABLED || Constants.Toggles.HOOD_ENABLED || Constants.Toggles.TURRET_ENABLED) {
            SmartDashboard.putData("Launcher", launcher);
        }
        if (Constants.Toggles.SPINDEXER_ENABLED) SmartDashboard.putData("Spindexer", spindexer);
        if (Constants.Toggles.INTAKE_ENABLED) SmartDashboard.putData("Intake", intake);
    }

    private void initBindings() {
        if (Constants.Toggles.DRIVEBASE_ENABLED) {
            drivetrain.setDefaultCommand(
                    drivetrain.applyRequest(
                            () -> getSwerveRequest(
                                    -driverController.getLeftY(),
                                    -driverController.getLeftX(),
                                    -driverController.getRightX())));
        }

        driverController.leftBumper().whileTrue(
                Commands.runEnd(
                        () -> DriveConfig.constantDriveEnabled = true,
                        () -> DriveConfig.constantDriveEnabled = false));

        driverController.back().or(operatorController.back()).onTrue(
                Commands.runOnce(() -> {
                    if (Constants.Toggles.DRIVEBASE_ENABLED) drivetrain.resetPose(DriveConfig.getResetPose());
                }).ignoringDisable(true));

        driverController.rightStick().or(operatorController.rightStick()).onTrue(
                Commands.runOnce(() -> {
                    if (Constants.Toggles.DRIVEBASE_ENABLED) {
                        drivetrain.resetRotation(DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Blue
                                ? Rotation2d.kZero : Rotation2d.fromDegrees(180.0));
                    }
                }).ignoringDisable(true));

        driverController.start().or(operatorController.start()).onTrue(
                Commands.run(this::stow, launcher.shooter, launcher.feeder, launcher.hood, launcher.turret, spindexer, intake)
                        .ignoringDisable(true));

        driverController.povDown().or(operatorController.povDown()).onTrue(
                Commands.runOnce(() -> { if (Constants.Toggles.INTAKE_ENABLED) intake.deploy(); }, intake));

        driverController.povUp().or(operatorController.povUp()).onTrue(
                Commands.runOnce(() -> { if (Constants.Toggles.INTAKE_ENABLED) intake.stow(); }, intake));

        driverController.povRight().or(operatorController.povRight()).onTrue(
                Commands.runOnce(() -> {
                    if (Constants.Toggles.INTAKE_ENABLED) {
                        intake.moveDown();
                        intake.rollersOff();
                    }
                }, intake));

        driverController.povLeft().or(operatorController.povLeft()).whileTrue(
                Commands.startEnd(
                        () -> { if (Constants.Toggles.INTAKE_ENABLED) intake.rollersReverse(); }, 
                        () -> { if (Constants.Toggles.INTAKE_ENABLED) intake.rollersOn(); }, intake));

        driverController.rightTrigger().or(operatorController.rightTrigger()).whileTrue(runShooting());

        driverController.rightBumper().or(operatorController.rightBumper())
                .whileTrue(Commands.run(() -> { if (Constants.Toggles.HOOD_ENABLED) launcher.launcherFixed(); }, launcher.hood, launcher.turret))
                .whileTrue(runShooting());

        driverController.leftTrigger().or(operatorController.leftTrigger()).whileTrue(
                Commands.run(() -> {
                    if (Constants.Toggles.SHOOTER_ENABLED || Constants.Toggles.FEEDER_ENABLED || Constants.Toggles.HOOD_ENABLED || Constants.Toggles.TURRET_ENABLED) {
                        launcher.stow();
                    }
                }, launcher.subsystems)
                .withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
                .ignoringDisable(true));

        driverController.a().or(operatorController.a()).whileTrue(runUnjamIntakeFuel());
        driverController.b().or(operatorController.b()).whileTrue(runUnjamHopperLauncherFuel());

        if (Constants.Toggles.SPINDEXER_ENABLED) spindexer.setDefaultCommand(spindexer.run(spindexer::start));
        if (Constants.Toggles.SHOOTER_ENABLED) launcher.shooter.disable();
    }

    private SwerveRequest getSwerveRequest(double xThrottle, double yThrottle, double rotThrottle) {
        if (!DriveConfig.enableDriving || !Constants.Toggles.DRIVEBASE_ENABLED) {
            return new SwerveRequest.Idle();
        }
        if (DriveConfig.constantDriveEnabled) {
            double throttleMagnitude = Math.hypot(xThrottle, yThrottle);
            double multiplier = throttleMagnitude > DriveConfig.constantDriveThrottleDeadband
                    ? DriveConfig.constantDriveSpeed.div(DriveConfig.maxSpeed).in(Value) / throttleMagnitude : 0.0;
            xThrottle *= multiplier;
            yThrottle *= multiplier;
        }
        return DriveConfig.swerveRequest
                .withVelocityX(DriveConfig.maxSpeed.times(xThrottle))
                .withVelocityY(DriveConfig.maxSpeed.times(yThrottle))
                .withRotationalRate(DriveConfig.maxAngularSpeed.times(rotThrottle));
    }

    private void stow() {
        if (Constants.Toggles.SHOOTER_ENABLED || Constants.Toggles.FEEDER_ENABLED || Constants.Toggles.HOOD_ENABLED || Constants.Toggles.TURRET_ENABLED) {
            launcher.stow();
        }
        if (Constants.Toggles.SPINDEXER_ENABLED) spindexer.stop();
        if (Constants.Toggles.INTAKE_ENABLED) intake.stow();
    }

    private Command runShooting() {
        return Commands.startEnd(
                () -> {
                    if (Constants.Toggles.FEEDER_ENABLED) launcher.feeder.start();
                    if (Constants.Toggles.SHOOTER_ENABLED) launcher.shooter.enable();
                },
                () -> {
                    if (Constants.Toggles.FEEDER_ENABLED) launcher.feeder.stop();
                    if (Constants.Toggles.SHOOTER_ENABLED) launcher.shooter.disable();
                }, launcher.feeder);
    }

    private Command runUnjamIntakeFuel() {
        return intake.startEnd(
                () -> {
                    if (Constants.Toggles.INTAKE_ENABLED) {
                        intake.moveUp();
                        intake.rollersReverse();
                    }
                },
                () -> { if (Constants.Toggles.INTAKE_ENABLED) intake.deploy(); });
    }

    private Command runUnjamHopperLauncherFuel() {
        return Commands.startEnd(
                () -> {
                    if (Constants.Toggles.FEEDER_ENABLED) launcher.feeder.reverse();
                    if (Constants.Toggles.SPINDEXER_ENABLED) spindexer.reverse();
                },
                () -> {
                    if (Constants.Toggles.FEEDER_ENABLED) launcher.feeder.stop();
                    if (Constants.Toggles.SPINDEXER_ENABLED) spindexer.stop();
                }, launcher.feeder, spindexer);
    }

    public Command runAutomaticTargeting() {
        return Commands.defer(() -> {
            if (!Constants.Toggles.DRIVEBASE_ENABLED || 
                !(Constants.Toggles.SHOOTER_ENABLED && Constants.Toggles.HOOD_ENABLED && Constants.Toggles.TURRET_ENABLED)) {
                return Commands.none();
            }
            Pose3d robotPose = drivetrain.getPose3d();
            Optional<LaunchTarget> target = TargetSelector.selectTarget(robotPose);
            if (target.isEmpty()) {
                return Commands.parallel(
                        asDefault(launcher.shooter.runOnce(launcher.shooter::stop)),
                        asDefault(launcher.hood.runOnce(launcher.hood::stow)),
                        asDefault(launcher.turret.runOnce(launcher.turret::stow)));
            }
            Trajectory trajectory = launcher.calculateTargetTrajectory(target.get(), robotPose, drivetrain.getFieldVelocity());
            return Commands.parallel(
                    asDefault(Commands.runOnce(() -> launcher.aimTrajectory(trajectory), launcher.hood, launcher.turret)),
                    asDefault(launcher.shooter.runOnce(() -> launcher.shootTrajectory(trajectory))));
        }, Set.of());
    }

    private Command asDefault(Command command) {
        return command.asProxy().onlyIf(() -> command.getRequirements().stream()
                .allMatch(req -> CommandScheduler.getInstance().requiring(req) == null));
    }

    private Command instantProxy(Command command) {
        return Commands.runOnce(() -> CommandScheduler.getInstance().schedule(command));
    }

    private void initAuto() {
        NamedCommands.registerCommand("deployIntake", Commands.runOnce(() -> { if (Constants.Toggles.INTAKE_ENABLED) intake.deploy(); }, intake));
        NamedCommands.registerCommand("stowIntake", Commands.runOnce(() -> { if (Constants.Toggles.INTAKE_ENABLED) intake.stow(); }, intake));

        final Command runStowLauncher = Commands.run(() -> {
            if (Constants.Toggles.SHOOTER_ENABLED || Constants.Toggles.FEEDER_ENABLED || Constants.Toggles.HOOD_ENABLED || Constants.Toggles.TURRET_ENABLED) {
                launcher.stow();
            }
        }, launcher.subsystems).withInterruptBehavior(InterruptionBehavior.kCancelIncoming);
                        
        NamedCommands.registerCommand("stowLauncher", instantProxy(runStowLauncher));
        NamedCommands.registerCommand("unstowLauncher", Commands.runOnce(runStowLauncher::cancel));

        final Command runShooting = runShooting();
        NamedCommands.registerCommand("startShooting", instantProxy(runShooting));
        NamedCommands.registerCommand("stopShooting", Commands.runOnce(runShooting::cancel));

        RobotModeTriggers.autonomous().onFalse(Commands.runOnce(() -> {
            runStowLauncher.cancel();
            runShooting.cancel();
        }));
    }

    public void updateTelemetry() {
        if (Constants.Toggles.DRIVEBASE_ENABLED) {
            field.setRobotPose(drivetrain.getPose2d());
            posePublisher.set(drivetrain.getPose2d());
            pose3dPublisher.set(drivetrain.getPose3d());
        }
    }

    public void handleTrenchStow() {
        if (Constants.Toggles.DRIVEBASE_ENABLED && 
           (Constants.Toggles.SHOOTER_ENABLED || Constants.Toggles.FEEDER_ENABLED || Constants.Toggles.HOOD_ENABLED || Constants.Toggles.TURRET_ENABLED)) {
            if (FieldZoning.isNearTrench(drivetrain.getPose2d().getTranslation(), DriveConfig.trenchLauncherStowDistance)) {
                launcher.stow();
                CommandScheduler.getInstance().schedule(
                        Commands.runOnce(launcher::stow, launcher.subsystems)
                                .withInterruptBehavior(InterruptionBehavior.kCancelIncoming));
            }
        }
    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
}