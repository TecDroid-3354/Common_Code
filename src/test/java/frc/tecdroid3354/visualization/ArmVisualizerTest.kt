package frc.tecdroid3354.visualization

import edu.wpi.first.hal.HAL
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.wpilibj.simulation.DriverStationSim
import edu.wpi.first.wpilibj2.command.CommandScheduler
import frc.tecdroid3354.constants.ArmVisualization
import frc.tecdroid3354.utils.metersPerSecond
import org.junit.jupiter.api.AfterEach
import org.junit.jupiter.api.Assertions.assertEquals
import org.junit.jupiter.api.Assertions.assertTrue
import org.junit.jupiter.api.BeforeEach
import org.junit.jupiter.api.Test
import org.junit.jupiter.params.ParameterizedTest
import org.junit.jupiter.params.provider.ValueSource

/** Uses the keys of the example, and checks that the arm does not get close to the reef */
internal class ArmVisualizerTest {
    private val scheduler = CommandScheduler.getInstance()
    private lateinit var visualizer: ArmVisualizer

    @BeforeEach
    fun start() = start(speed = 0.25)

    private fun start(speed: Double) {
        assertTrue(HAL.initialize(500, 0))
        DriverStationSim.setDsAttached(true)
        DriverStationSim.setEnabled(true) // The arm does not receive targets while disabled
        DriverStationSim.setJoystickButtonCount(ArmVisualization.CONTROLLER_PORT, 10)
        visualizer = ArmVisualizer(speed.metersPerSecond).also { it.configureBindings() }
        runLoops(1)
    }

    @AfterEach
    fun stop() {
        scheduler.cancelAll()
        scheduler.unregisterAllSubsystems()
        scheduler.activeButtonLoop.clear()
        DriverStationSim.resetData()
        DriverStationSim.notifyNewData()
    }

    private fun runLoops(loops: Int) = repeat(loops) {
        DriverStationSim.notifyNewData()
        scheduler.run()
        assertTrue(getClearance() > 0.08) { "%.3f m from the reef at ${visualizer.idealArm}".format(getClearance()) }
    }

    private fun press(key: Int, loopsAfter: Int = 0) {
        DriverStationSim.setJoystickButton(ArmVisualization.CONTROLLER_PORT, key, true)
        runLoops(2)
        DriverStationSim.setJoystickButton(ArmVisualization.CONTROLLER_PORT, key, false)
        runLoops(1 + loopsAfter)
    }

    /** From the arm to the closest line of the reef. Measured at points separated by about 1 cm */
    private fun getClearance(): Double {
        val (pivot, wrist, gamePiece, wristTip) = visualizer.getJoints(visualizer.idealArm)
        fun points(start: Translation2d, end: Translation2d) = (0..100).map { start.interpolate(end, it / 100.0) }

        return (points(pivot, wrist) + points(wrist, gamePiece) + points(wrist, wristTip)).minOf { point ->
            ArmVisualization.REEF_LINES.minOf { (start, end) ->
                val line = end - start
                point.getDistance(start + line * ((point - start).dot(line) / line.squaredNorm).coerceIn(0.0, 1.0))
            }
        }
    }

    private fun assertGamePieceIsAtTarget(message: String) {
        val gamePiece = visualizer.getJoints(visualizer.idealArm)[2]
        assertTrue(visualizer.armSystem.isAtTarget(), message)
        assertEquals(0.0, gamePiece.getDistance(visualizer.armSystem.getTarget()!!.endpoint!!), 1e-6, message)
    }

    @Test
    fun `the arm goes from any level to any other without touching the reef`() {
        for (start in 1..5) for (end in 1..4) {
            press(start, loopsAfter = 150)
            press(end, loopsAfter = 150)
            assertGamePieceIsAtTarget("$start -> $end")
        }
        press(5, loopsAfter = 150)
        assertTrue(visualizer.armSystem.isAtTarget())
    }

    @ParameterizedTest
    @ValueSource(doubles = [0.25, 0.5])
    fun `the arm corrects its position when the robot moves`(speed: Double) {
        stop()
        start(speed)
        for (level in 1..4) {
            press(level, loopsAfter = 150)
            press(6, loopsAfter = 100)
            assertGamePieceIsAtTarget("$level far")
            press(7, loopsAfter = 100)
            assertGamePieceIsAtTarget("$level ideal")
        }
    }

    @Test
    fun `the arm can change levels while the robot moves slowly`() {
        for (start in 1..4) for (end in 1..4) for (robotKey in 6..7) {
            press(13 - robotKey, loopsAfter = 50)
            press(start, loopsAfter = 150)
            press(robotKey)
            press(end, loopsAfter = 150)
            assertGamePieceIsAtTarget("$start -> $end with key $robotKey")
        }
    }
}
