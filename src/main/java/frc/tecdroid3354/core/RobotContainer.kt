package frc.tecdroid3354.core

import com.pathplanner.lib.auto.AutoBuilder
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.CommandScheduler
import edu.wpi.first.wpilibj2.command.Commands
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller
import edu.wpi.first.wpilibj2.command.button.Trigger
import frc.tecdroid3354.RobotVisualizer
import frc.tecdroid3354.commands.DriveCommands
import frc.tecdroid3354.constants.FieldConstants.BoundaryLimits
import frc.tecdroid3354.constants.FieldConstants.TargetTranslations
import frc.tecdroid3354.constants.RobotConstants
import frc.tecdroid3354.constants.RobotConstants.IS_RED_ALLIANCE
import frc.tecdroid3354.constants.RobotMode
import frc.tecdroid3354.generated.SwerveTunerConstants
import frc.tecdroid3354.subsystems.templates.angularPosition.JointIO
import frc.tecdroid3354.subsystems.templates.angularPosition.JointIOSim
import frc.tecdroid3354.subsystems.templates.angularPosition.JointIOTalonFX
import frc.tecdroid3354.subsystems.templates.angularPosition.JointSubsystem
import frc.tecdroid3354.subsystems.drive.*
import frc.tecdroid3354.subsystems.templates.angularVelocity.IntakeRollersIO
import frc.tecdroid3354.subsystems.templates.angularVelocity.IntakeRollersIOSim
import frc.tecdroid3354.subsystems.templates.angularVelocity.IntakeRollersIOTalonFX
import frc.tecdroid3354.subsystems.templates.angularVelocity.IntakeRollersSubsystem
import frc.tecdroid3354.subsystems.templates.linearDisplacement.ElevatorIO
import frc.tecdroid3354.subsystems.templates.linearDisplacement.ElevatorIOSim
import frc.tecdroid3354.subsystems.templates.linearDisplacement.ElevatorIOTalonFX
import frc.tecdroid3354.subsystems.templates.linearDisplacement.ElevatorSubsystem
import frc.tecdroid3354.subsystems.vision.*
import frc.tecdroid3354.systems.Superstructure
import frc.tecdroid3354.utils.meters
import frc.tecdroid3354.utils.simulation.RobotBumpSim
import frc.tecdroid3354.visualization.ReefArmVisualization
import org.ironmaple.simulation.SimulatedArena
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation
import org.ironmaple.simulation.seasonspecific.rebuilt2026.Arena2026Rebuilt
import org.littletonrobotics.junction.Logger
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser
import java.util.Optional

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the [Robot]
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 *
 * In Kotlin, it is recommended that all your Subsystems are Kotlin objects. As such, there
 * can only ever be a single instance. This eliminates the need to create reference variables
 * to the various subsystems in this container to pass into to commands. The commands can just
 * directly reference the (single instance of the) object.
 */
object RobotContainer
{
    private val driverController = CommandPS5Controller(RobotConstants.MAIN_CONTROLLER_PORT)
    // ALL interactions (with maple sim drive exception) with subsystems will be done through this object.
    private val superstructure: Superstructure

    private val autoChooser: LoggedDashboardChooser<Command>

    private lateinit var drive                  : Drive
    private lateinit var mapleSimDrive          : SwerveDriveSimulation
    private lateinit var physicsBumpSim         : RobotBumpSim
    // The 'false' parameter prevents field bumps from being treated as obstacles (for RobotBumpSim to work)
    val simField                                : SimulatedArena = Arena2026Rebuilt(false)

    private lateinit var vision                 : Vision

    private lateinit var intakeRollersSubsystem : IntakeRollersSubsystem
    private lateinit var jointSubsystem         : JointSubsystem
    private lateinit var elevatorSubsystem      : ElevatorSubsystem

    lateinit var robotVisualizer                : RobotVisualizer

    /** Makes sure everything is initialized and configured */
    init
    {
        initializeSubsystems() // This method MUST be the first one called, otherwise you'll be accessing null objects

        superstructure = Superstructure( // Constructs the superstructure with initialized subsystems
            driverController,
            if (RobotConstants.IS_ROBOT_SIM) mapleSimDrive else null,
            drive,
            jointSubsystem,
            elevatorSubsystem,
            intakeRollersSubsystem,
            vision
        )

        // Must be called after superstructure was initialized, and before ANY auto is built. PathPlanner looks for the
        // Named Commands while building each auto, so those registered later are ignored.
        registerNamedCommandsInit()

        // Builds every auto in the deploy folder. AutoBuilder was already configured inside Drive.
        autoChooser = LoggedDashboardChooser("Auto Choices", AutoBuilder.buildAutoChooser())

        configureAutonomousCommands()   // Must be called after autoChooser was initialized
        configureBindings()             // Must be called after superstructure was initialized

    }

    /** For PathPlanner Named Commands. Called inside init, right before the autos are built */
    private fun registerNamedCommandsInit() {

    }

    /** Configurations that must be applied every time the robot is enabled, regardless of mode / phase */
    fun robotEnabledConfig() {

    }

    /** Configurations that must be applied every time the robot is disabled */
    fun robotDisabledConfig() {
        // Otherwise, an unfinished homing sequence would continue by itself when the robot is enabled again
        CommandScheduler.getInstance().schedule(superstructure.stopAllHomingSequences())
    }

    /** Configurations that must be applied at the start of teleop */
    fun robotTeleopInitConfig() {
        // Prevents the chassis from rotating to 0deg after the autonomous period
        DriveCommands.overrideLastJoystickAngle(drive.rotation)

        superstructure.setDriveDefaultCommand()
    }

    /** Configurations that must be applied at the start of autonomous */
    fun robotAutonomousInitConfig() {
        superstructure.removeDriveDefaultCommand()
    }

    /**
     * Adds every PathPlanner / Choreo auto to the auto chooser
     */
    private fun configureAutonomousCommands() {
        // If not configured, the autoChooser may return Null inside getAutonomousCommand()
        autoChooser.addDefaultOption("None", Commands.none())

        autoChooser.addOption("Test_Fixed_Square_2x2", AutoBuilder.buildAuto("Test_Fixed_Square_2x2"))
        autoChooser.addOption("Test_Rotating_Square_2x2", AutoBuilder.buildAuto("Test_Rotating_Square_2x2"))
        autoChooser.addOption("Test_Figure_8", AutoBuilder.buildAuto("Test_Figure_8"))
    }

    /**
     * Configures the commands for [driverController]. Every subsystem interaction is done through [superstructure].
     */
    private fun configureBindings() {
        if (RobotConstants.IS_ROBOT_SIM) {
            Trigger{ (BoundaryLimits.BLUE_TOWER_BOUNDARY.contains(mapleSimDrive.simulatedDriveTrainPose.translation)
                    || BoundaryLimits.RED_TOWER_BOUNDARY.contains(mapleSimDrive.simulatedDriveTrainPose.translation))
                    && DriverStation.isTeleop() }
                .whileTrue(superstructure.idleArm())
                .onFalse(superstructure.homeArm())

            // Keys 1 to 7: inverse kinematics example for the 2025 reef. Only drawings, it does not move any subsystem
            ReefArmVisualization().configureBindings()
        }

        driverController.options()
            .onTrue(superstructure.resetOdometryHeading(Optional.empty()))

        driverController.square()
            .whileTrue(superstructure.setArmManualControl())
            .onFalse(superstructure.homeArm())

        driverController.L2()
            .whileTrue(superstructure.setDriveTargetingCommand(
                { if (IS_RED_ALLIANCE.asBoolean) TargetTranslations.RED_HUB else TargetTranslations.BLUE_HUB }
            ))
            .onFalse(superstructure.setDriveTeleopCommand())

        // D-pad: motor safety. Stalled motors ignore every request until their stall state is cleared.
        driverController.povLeft()
            .onTrue(superstructure.clearAllStallStates())

        driverController.povUp()
            .onTrue(superstructure.startAllHomingSequences())

        driverController.povDown()
            .onTrue(superstructure.stopAllHomingSequences())
    }

    /** Returns the selected command in [autoChooser] */
    fun getAutonomousCommand(): Command {
        return autoChooser.get()
    }

    // --------------- ---------- -------- --------------- //
    // --------------- SIMULATION SPECIFIC --------------- //
    // --------------- ---------- -------- --------------- //

    /** Resets simulation odometry and field */
    fun resetSimulation() {
        if (RobotConstants.IS_ROBOT_SIM.not()) return

        // This is called from disabledInit(), so the command must be allowed to run while disabled
        CommandScheduler.getInstance().schedule(
            superstructure.resetOdometryPose(Pose2d(3.0, 3.0, Rotation2d())).ignoringDisable(true)
        )
        simField.resetFieldForAuto()
    }

    /** Updates [simField] and [mapleSimDrive], taking [physicsBumpSim] into account. Poses logged with [Logger] */
    fun updateSimulation() {
        if (RobotConstants.IS_ROBOT_SIM.not()) return
        simField.simulationPeriodic() // Must be called first

        // Physics update accounting for bump (must call after maple sim updates)
        val robotPose2d = mapleSimDrive.simulatedDriveTrainPose
        val fieldRelativeSpeeds = mapleSimDrive.driveTrainSimulatedChassisSpeedsFieldRelative

        val robotPose3d = physicsBumpSim.update(robotPose2d, fieldRelativeSpeeds, 5)

        // Only override maple sim pose if over ramp
        if (physicsBumpSim.isOnRamp) {
            mapleSimDrive.setSimulationWorldPose(physicsBumpSim.getSimWorldPose(robotPose2d))
        }

        // Log the robot and game pieces
        Logger.recordOutput("FieldSimulation/RobotPosition2d", mapleSimDrive.simulatedDriveTrainPose)
        Logger.recordOutput("FieldSimulation/RobotPosition3d", robotPose3d) // View this one in AdvantageScope
        Logger.recordOutput(
            "FieldSimulation/Fuel",
            *simField.getGamePiecesArrayByType("Fuel")
        )
    }

    // --------------- --------- -------------- --------------- //
    // --------------- SUBSYSTEM INITIALIZATION --------------- //
    // --------------- --------- -------------- --------------- //

    /**
     * Initializes all subsystems with the corresponding IOLayer, depending on [RobotConstants.ROBOT_MODE].
     *
     * [robotVisualizer] is also initialized here, unlike [superstructure] and [autoChooser] that are initialized in init.
     */
    private fun initializeSubsystems() {
        when(RobotConstants.ROBOT_MODE) {

            RobotMode.REAL -> {
                drive = Drive(
                    GyroIOPigeon2(),
                    ModuleIOTalonFX(SwerveTunerConstants.FrontLeft), ModuleIOTalonFX(SwerveTunerConstants.FrontRight),
                    ModuleIOTalonFX(SwerveTunerConstants.BackLeft), ModuleIOTalonFX(SwerveTunerConstants.BackRight),
                    {}
                )
                vision = Vision(
                    drive,
                    VisionIOLimelight(VisionConstants.leftCameraName, drive::getRotation, VisionConstants.robotToLeftCamera),
                    VisionIOLimelight(VisionConstants.rightCameraName, drive::getRotation, VisionConstants.robotToRightCamera),
                    VisionIOLimelight(VisionConstants.backCameraName, drive::getRotation, VisionConstants.robotToBackCamera),
                )

                jointSubsystem = JointSubsystem(JointIOTalonFX())
                elevatorSubsystem = ElevatorSubsystem(ElevatorIOTalonFX())
                intakeRollersSubsystem = IntakeRollersSubsystem(IntakeRollersIOTalonFX())
            }

            RobotMode.SIM -> {
                // Drive-specific simulation (maple-sim and RobotBumpSim)
                mapleSimDrive = SwerveDriveSimulation(
                    Drive.getMapleSimConfig(),
                    Pose2d(3.0.meters, 3.0.meters, Rotation2d())
                )
                simField.addDriveTrainSimulation(mapleSimDrive)

                physicsBumpSim = RobotBumpSim(Drive.getModuleTranslations())

                drive = Drive(
                    GyroIOSim(mapleSimDrive.gyroSimulation),
                    ModuleIOSim(mapleSimDrive.modules[0]), ModuleIOSim(mapleSimDrive.modules[1]),
                    ModuleIOSim(mapleSimDrive.modules[2]), ModuleIOSim(mapleSimDrive.modules[3]),
                    mapleSimDrive::setSimulationWorldPose
                )

                // Normal subsystems simulation
                vision = Vision(
                    drive,
                    VisionIOPhotonVisionSim(VisionConstants.leftCameraName, VisionConstants.robotToLeftCamera, mapleSimDrive::getSimulatedDriveTrainPose),
                    VisionIOPhotonVisionSim(VisionConstants.rightCameraName, VisionConstants.robotToRightCamera, mapleSimDrive::getSimulatedDriveTrainPose),
                    VisionIOPhotonVisionSim(VisionConstants.backCameraName, VisionConstants.robotToBackCamera, mapleSimDrive::getSimulatedDriveTrainPose),
                )

                jointSubsystem = JointSubsystem(JointIOSim())
                elevatorSubsystem = ElevatorSubsystem(ElevatorIOSim())
                intakeRollersSubsystem = IntakeRollersSubsystem(IntakeRollersIOSim())
            }

            RobotMode.REPLAY -> {
                drive = Drive(
                    object : GyroIO {},
                    object : ModuleIO {}, object : ModuleIO {}, object : ModuleIO {}, object : ModuleIO {},
                    {}
                )
                // One dummy IO for each camera on the robot
                vision = Vision(drive, object : VisionIO {}, object : VisionIO {}, object : VisionIO {})

                jointSubsystem = JointSubsystem(object : JointIO {})
                elevatorSubsystem = ElevatorSubsystem(object : ElevatorIO {})
                intakeRollersSubsystem = IntakeRollersSubsystem(object : IntakeRollersIO {})
            }
        }

        robotVisualizer = RobotVisualizer( // Independent of robot mode. Initialized at last to give it the parameters.
            { jointSubsystem.getJointPosition() },
            { elevatorSubsystem.getElevatorDisplacement() }
        )
    }
}