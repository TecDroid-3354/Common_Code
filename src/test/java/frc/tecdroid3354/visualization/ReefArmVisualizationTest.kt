package frc.tecdroid3354.visualization

import edu.wpi.first.hal.HAL
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.wpilibj.simulation.DriverStationSim
import edu.wpi.first.wpilibj2.command.CommandScheduler
import frc.tecdroid3354.constants.ArmSystemConstants
import frc.tecdroid3354.constants.RobotTransformations
import frc.tecdroid3354.systems.ArmPosition
import frc.tecdroid3354.utils.meters
import org.junit.jupiter.api.AfterEach
import org.junit.jupiter.api.Assertions.assertEquals
import org.junit.jupiter.api.Assertions.assertTrue
import org.junit.jupiter.api.BeforeEach
import org.junit.jupiter.api.Test
import org.junit.jupiter.params.ParameterizedTest
import org.junit.jupiter.params.provider.EnumSource

/** If the constants of the arm change, these tests tell if the example of the reef still makes sense */
internal class ReefArmVisualizationTest {
    private val scheduler = CommandScheduler.getInstance()
    private lateinit var visualization: ReefArmVisualization

    @BeforeEach
    fun start() {
        assertTrue(HAL.initialize(500, 0))
        DriverStationSim.setDsAttached(true)
        DriverStationSim.setEnabled(false)
        DriverStationSim.setJoystickButtonCount(5, 10)
        visualization = ReefArmVisualization().also { it.configureBindings() }
        run(loops = 1)
    }

    @AfterEach
    fun stop() {
        scheduler.cancelAll()
        scheduler.unregisterAllSubsystems()
        scheduler.activeButtonLoop.clear()
        DriverStationSim.resetData()
        DriverStationSim.notifyNewData()
    }

    private fun run(loops: Int) = repeat(loops) {
        DriverStationSim.notifyNewData()
        scheduler.run()
    }

    /** A quick tap (0.1 s), and then enough time to arrive */
    private fun tap(key: Int) {
        DriverStationSim.setJoystickButton(5, key, true)
        run(loops = 5)
        DriverStationSim.setJoystickButton(5, key, false)
        run(loops = 250)
    }

    private fun assertArmIsAt(expected: ArmPosition, description: String) {
        assertEquals(0.0, expected.pivotToWrist.getDistance(visualization.idealArm.pivotToWrist), 1e-6, description)
        assertEquals(0.0, expected.wrist.getDistance(visualization.idealArm.wrist), 1e-6, description)
    }

    @Test
    fun `one tap takes the arm from any level to any other, and it stays there`() {
        for (start in ReefLevel.entries) for (end in ReefLevel.entries) {
            tap(start.button)
            tap(end.button)
            assertArmIsAt(end.solve().position, "$start -> $end")
        }
    }

    /** The distance between two segments. It is 0 if they cross. */
    private fun getDistance(first: Pair<Translation2d, Translation2d>, second: Pair<Translation2d, Translation2d>): Double {
        fun side(line: Pair<Translation2d, Translation2d>, point: Translation2d) = (line.second - line.first).cross(point - line.first)
        val cross = side(first, second.first) * side(first, second.second) < 0.0 &&
                side(second, first.first) * side(second, first.second) < 0.0
        if (cross) return 0.0

        fun toPoint(line: Pair<Translation2d, Translation2d>, point: Translation2d): Double {
            val direction = line.second - line.first
            val progress = ((point - line.first).dot(direction) / direction.squaredNorm).coerceIn(0.0, 1.0)
            return point.getDistance(line.first + direction * progress)
        }
        return minOf(toPoint(first, second.first), toPoint(first, second.second),
            toPoint(second, first.first), toPoint(second, first.second))
    }

    /** From the elevator, the wrist or the game piece to the closest part of the reef */
    private fun getClearance(arm: ArmPosition): Double {
        val pivot = ReefArmVisualization.getTagToRobot(visualization.distance) + RobotTransformations.ROBOT_TO_PIVOT_IN_TAG_AXES
        val wrist = pivot + arm.pivotToWrist
        val gamePiece = wrist + arm.getWristToGamePiece(ArmSystemConstants.WRIST_OFFSET)
        val armSegments = listOf(pivot to wrist, wrist to gamePiece, wrist to wrist + arm.wrist)

        return Reef.SHAPES.values.flatMap { it.zipWithNext() }
            .minOf { reefSegment -> armSegments.minOf { getDistance(it, reefSegment) } }
    }

    @Test
    fun `the arm never gets close to the reef between levels`() {
        for (start in ReefLevel.entries) for (end in ReefLevel.entries) {
            tap(start.button)
            DriverStationSim.setJoystickButton(5, end.button, true)

            repeat(150) {
                run(loops = 1)
                val clearance = getClearance(visualization.idealArm)
                assertTrue(clearance > 0.10) { "$start -> $end: %.3f m at ${visualization.idealArm}".format(clearance) }
            }
            DriverStationSim.setJoystickButton(5, end.button, false)
            assertArmIsAt(end.solve().position, "$start -> $end")
        }
    }

    @Test
    fun `the elevator does not retract more than necessary between levels`() {
        for (start in ReefLevel.entries) for (end in ReefLevel.entries) {
            val shortest = minOf(start.solve().elevatorDisplacement.meters, end.solve().elevatorDisplacement.meters)
            tap(start.button)
            DriverStationSim.setJoystickButton(5, end.button, true)

            repeat(150) {
                run(loops = 1)
                assertTrue(visualization.idealArm.elevatorDisplacement.meters >= shortest - 1e-6) { "$start -> $end" }
            }
            DriverStationSim.setJoystickButton(5, end.button, false)
        }
    }

    //
    // WITH THE ROBOT MOVING
    //

    private fun press(key: Int) {
        DriverStationSim.setJoystickButton(5, key, true)
        run(loops = 1)
        DriverStationSim.setJoystickButton(5, key, false)
    }

    /** Runs until the robot reaches [distance], and calls [onEveryLoop] while it moves */
    private fun runUntilDistance(distance: Distance, onEveryLoop: () -> Unit) {
        var loops = 0
        while (visualization.distance.meters != distance.meters) {
            run(loops = 1)
            onEveryLoop()
            assertTrue(++loops < 500, "The robot never arrived")
        }
    }

    @ParameterizedTest
    @EnumSource(ReefLevel::class)
    fun `the game piece stays at the target while the robot moves`(level: ReefLevel) {
        tap(level.button)
        val closeArm = visualization.idealArm

        for ((key, distance) in listOf(6 to ReefArmVisualization.FAR_DISTANCE, 7 to ReefArmVisualization.IDEAL_DISTANCE)) {
            press(key)
            runUntilDistance(distance) {
                assertEquals(0.0, visualization.getEndpointError()!!.meters, 1e-6, "$level at ${visualization.distance}")
                assertTrue(getClearance(visualization.idealArm) > 0.10)
            }
            // The robot moved 20 cm, so the arm must be in another position to keep the game piece still
            if (key == 6) assertTrue(visualization.idealArm.pivotToWrist.getDistance(closeArm.pivotToWrist) > 0.19)
        }
        assertArmIsAt(level.solve().position, "$level after returning")
    }

    @ParameterizedTest
    @EnumSource(ReefLevel::class)
    fun `the arm can go to a level while the robot approaches`(level: ReefLevel) {
        press(6)
        runUntilDistance(ReefArmVisualization.FAR_DISTANCE) { }

        // It leaves idle at the same time as the robot starts to approach
        press(7)
        press(level.button)
        runUntilDistance(ReefArmVisualization.IDEAL_DISTANCE) { assertTrue(getClearance(visualization.idealArm) > 0.10) }

        run(loops = 100)
        assertArmIsAt(level.solve().position, "$level after approaching")
    }

    @Test
    fun `the arm can change levels while the robot moves`() {
        for (start in ReefLevel.entries) for (end in ReefLevel.entries) for (approaching in listOf(true, false)) {
            press(if (approaching) 6 else 7)
            tap(start.button)

            press(if (approaching) 7 else 6)
            press(end.button)
            repeat(150) {
                run(loops = 1)
                val clearance = getClearance(visualization.idealArm)
                assertTrue(clearance > 0.10) { "$start -> $end, approaching: $approaching, %.3f m".format(clearance) }
            }
            assertArmIsAt(end.solve(visualization.distance).position, "$start -> $end, approaching: $approaching")
        }
    }

    @Test
    fun `key 5 takes the arm to the idle position`() {
        for (level in ReefLevel.entries) {
            tap(level.button)
            tap(5)
            assertArmIsAt(ReefArmVisualization.IDLE_POSITION, "$level -> idle")
        }
    }

    @ParameterizedTest
    @EnumSource(ReefLevel::class)
    fun `the arm can go to every level`(level: ReefLevel) {
        val solution = level.solve()

        assertTrue(solution.isReachable) { "Outside the limits: ${solution.position}" }
        assertTrue(solution.brokenRules.isEmpty()) { "Breaks ${solution.brokenRules}" }
        assertTrue(solution.isSafeToMove)
    }

    @ParameterizedTest
    @EnumSource(ReefLevel::class)
    fun `the game piece stops 15 cm before the scoring point and points at it`(level: ReefLevel) {
        val remaining = level.scoringPoint - level.target.tagToEndpoint
        val gamePiece = level.solve().vectors.wristToGamePiece

        assertEquals(0.15, remaining.norm, 1e-9)
        assertEquals(remaining.norm * gamePiece.norm, remaining.dot(gamePiece), 1e-9) // Same direction
    }

    @Test
    fun `the idle position is safe`() {
        assertTrue(ReefArmVisualization.IDLE_POSITION.isWithinLimits)
        assertTrue(ReefArmVisualization.IDLE_POSITION.getBrokenRules().isEmpty())
    }

    @Test
    fun `the heights from the floor match the game manual`() {
        fun heightFromFloor(level: ReefLevel) = level.scoringPoint.y + Reef.TAG_HEIGHT.meters

        assertEquals(0.81, heightFromFloor(ReefLevel.L2), 0.005)
        assertEquals(1.21, heightFromFloor(ReefLevel.L3), 0.005)
        assertEquals(1.83, heightFromFloor(ReefLevel.L4), 0.005)
    }
}
