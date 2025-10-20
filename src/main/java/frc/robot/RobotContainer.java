// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import com.ctre.phoenix6.swerve.jni.SwerveJNI;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.util.sendable.SendableRegistry;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.atirador;

import com.pathplanner.lib.auto.AutoBuilder;

public class RobotContainer {

    private final atirador atirar= new atirador();

    private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.15).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.Velocity); // Use open-loop control for drive motors
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();
    
    private final CommandXboxController joystick = new CommandXboxController(0);
    
    private final SwerveRequest.FieldCentric giro = new SwerveRequest.FieldCentric();

    private final SwerveRequest.FieldCentricFacingAngle Facing = new SwerveRequest.FieldCentricFacingAngle()
       .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0) // Add a 10% deadband
        .withDriveRequestType(DriveRequestType.OpenLoopVoltage)
       // .withTargetDirection(new Rotation2d(Degrees.of(90).in(Radians)))
        .withHeadingPID(4, 0, 0.05); // Use open-loop control for drive motors
    
    public final Telemetry logger = new Telemetry(MaxSpeed);

    //private final CommandXboxController joystick = new CommandXboxController(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    

    //private final Pose2d posicao = drivetrain.getState().Pose;
    //public final Telemetry odometria = new Telemetry(8);



    public RobotContainer() {
        configureBindings();
        //joystick.rightBumper().whileTrue(new RunCommand(() -> atirar.girarEsquerda()));
        //joystick.rightBumper().whileTrue(new InstantCommand(() -> atirar.girarEsquerda(),atirar));
        //joystick.leftBumper().whileTrue(new RunCommand(() -> atirar.girarDireita()));
        joystick.rightTrigger().onTrue(new InstantCommand(() -> atirar.pegar(),atirar));
        //joystick.rightTrigger().onFalse(new InstantCommand(() -> atirar.cima(),atirar));
        joystick.leftTrigger().onTrue(new InstantCommand(() -> atirar.solta(),atirar));
        joystick.leftTrigger().onFalse(new InstantCommand(() -> atirar.cima(),atirar));    

    }

    private void configureBindings() {
        DataLogManager.start();
        DriverStation.startDataLog(DataLogManager.getLog(),true);
        DriverStation.silenceJoystickConnectionWarning(true);
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() ->
                drive.withVelocityX(joystick.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(joystick.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(joystick.getRightX() * MaxAngularRate*-1) // Drive counterclockwise with negative X (left)
            )
        );

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        //joystick.a().whileTrue(drivetrain.applyRequest(() -> brake));
        
        joystick.b().whileTrue(drivetrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(0, 0))
            
        ));

        //private final Pose2d posicao = drivetrain.getState().Pose;
        //drivetrain.getState().ModulePositions;

        joystick.a().whileTrue(drivetrain.applyRequest(() ->
            giro
                .withVelocityX(0.5)
                .withVelocityY(0)));




        joystick.y().whileTrue(drivetrain.applyRequest(() -> 
            Facing
                .withTargetDirection(new Rotation2d(drivetrain.getState().Pose.getX(),drivetrain.getState().Pose.getY()-4+0.290))
                .withVelocityX(joystick.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                .withVelocityY(joystick.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                
                //.withRotationalRate(joystick.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
        ));
        
        //joystick.b().whileTrue(drivetrain.applyRequest(() ->
        //    point.withModuleDirection(new Rotation2d(joystick.getLeftY(), joystick.getLeftX()))
        //));

        // Run SysId routines when holding back/start and X/Y.
        // Note that each routine should be run exactly once in a single log.
        joystick.back().and(joystick.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        joystick.back().and(joystick.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        joystick.start().and(joystick.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        joystick.start().and(joystick.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

        // reset the field-centric heading on left bumper press
        joystick.start().onTrue(drivetrain.runOnce(() -> drivetrain.resetRotation(new Rotation2d(0))));

        joystick.back().onTrue(drivetrain.runOnce(()-> drivetrain.resetPose(new Pose2d(8,4,new Rotation2d(0)))));


        drivetrain.registerTelemetry(logger::telemeterize);
        drivetrain.resetPose(new Pose2d(0, 4, new Rotation2d(0)));
    }

    public Command getAutonomousCommand() {
        return Commands.print("No autonomous command configured");
    }
}
