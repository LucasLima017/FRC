// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.config.HolonomicPathFollowerConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.ReplanningConfig;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.atirador;

public class RobotContainer {

    private final atirador atirar = new atirador();

    private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.15)
            .withRotationalDeadband(MaxAngularRate * 0.1)
            .withDriveRequestType(DriveRequestType.Velocity);

    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();
    private final SwerveRequest.FieldCentric giro = new SwerveRequest.FieldCentric();

    private final SwerveRequest.FieldCentricFacingAngle Facing = new SwerveRequest.FieldCentricFacingAngle()
            .withDeadband(MaxSpeed * 0.1)
            .withRotationalDeadband(MaxAngularRate * 0)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage)
            .withHeadingPID(4, 0, 0.05);

    public final Telemetry logger = new Telemetry(MaxSpeed);
    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    private final CommandXboxController joystick = new CommandXboxController(0);
    private final SendableChooser<Command> m_chooser = new SendableChooser<>();

    public RobotContainer() {
        configureBindings();
        configureAutonomous();

        // Controle do atirador
        joystick.rightTrigger().onTrue(new InstantCommand(() -> atirar.pegar(), atirar));
        joystick.leftTrigger().onTrue(new InstantCommand(() -> atirar.solta(), atirar));
        joystick.leftTrigger().onFalse(new InstantCommand(() -> atirar.cima2(), atirar));
    }

    private void configureBindings() {
        DataLogManager.start();
        DriverStation.startDataLog(DataLogManager.getLog(), true);
        DriverStation.silenceJoystickConnectionWarning(true);

        drivetrain.setDefaultCommand(
            drivetrain.applyRequest(() ->
                drive.withVelocityX(joystick.getLeftY() * MaxSpeed)
                     .withVelocityY(joystick.getLeftX() * MaxSpeed)
                     .withRotationalRate(joystick.getRightX() * -MaxAngularRate)
            )
        );

        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        joystick.b().whileTrue(drivetrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(0, 0))
        ));

        joystick.a().whileTrue(drivetrain.applyRequest(() ->
            giro.withVelocityX(0.5).withVelocityY(0)
        ));

        joystick.y().whileTrue(drivetrain.applyRequest(() ->
            Facing
                .withTargetDirection(new Rotation2d(drivetrain.getState().Pose.getX(),
                                                    drivetrain.getState().Pose.getY() - 4 + 0.290))
                .withVelocityX(joystick.getLeftY() * MaxSpeed)
                .withVelocityY(joystick.getLeftX() * MaxSpeed)
        ));

        joystick.back().and(joystick.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        joystick.back().and(joystick.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        joystick.start().and(joystick.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        joystick.start().and(joystick.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

        joystick.start().onTrue(drivetrain.runOnce(() -> drivetrain.resetRotation(new Rotation2d(0))));
        joystick.back().onTrue(drivetrain.runOnce(() -> drivetrain.resetPose(new Pose2d(8, 4, new Rotation2d(0)))));

        drivetrain.registerTelemetry(logger::telemeterize);
        drivetrain.resetPose(new Pose2d(0, 4, new Rotation2d(0)));
    }

    private void configureAutonomous() {
        // 🔹 Configura o PathPlanner para funcionar com o CommandSwerveDrivetrain
        AutoBuilder.configureHolonomic(
            drivetrain::getPose,                    // Pose atual do robô
            drivetrain::resetPose,                  // Reseta a pose
            drivetrain::getChassisSpeeds,           // Velocidade atual
            drivetrain::setChassisSpeeds,           // Aplica velocidade desejada
            new HolonomicPathFollowerConfig(
                new PIDConstants(5.0, 0.0, 0.0),     // PID X
                new PIDConstants(5.0, 0.0, 0.0),     // PID Y
                new PIDConstants(4.0, 0.0, 0.0),     // PID Rotação
                4.5,                                 // Velocidade máxima (m/s)
                0.4,                                 // Raio do robô (m)
                new ReplanningConfig()               // Configuração de replanejamento
            ),
            () -> DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red, // Espelha para lado vermelho
            drivetrain                                 // Subsystem do drivetrain
        );

        // 🔹 Registra comandos nomeados (usados nos eventos do PathPlanner)
        NamedCommands.registerCommand("Atirar", new InstantCommand(() -> atirar.pegar(), atirar));
        NamedCommands.registerCommand("Soltar", new InstantCommand(() -> atirar.solta(), atirar));

        // 🔹 Configura o seletor de modos autônomos
        m_chooser.setDefaultOption("Auto Principal", AutoBuilder.buildAuto("Auto_Principal"));
        m_chooser.addOption("Auto Secundário", AutoBuilder.buildAuto("Auto_Secundario"));

        SmartDashboard.putData("Escolher Autônomo", m_chooser);
    }

    public Command getAutonomousCommand() {
        return m_chooser.getSelected();
    }
}
