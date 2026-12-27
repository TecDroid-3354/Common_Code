package frc.tecdroid3354.systems

import frc.tecdroid3354.constants.ArmSystemConstants
import frc.tecdroid3354.constants.SubsystemsMotionTargets
import frc.tecdroid3354.utils.degrees
import frc.tecdroid3354.utils.meters
import frc.tecdroid3354.utils.safety.MeasureLimits
import edu.wpi.first.math.geometry.Translation2d
import org.junit.jupiter.api.Assertions.assertEquals
import org.junit.jupiter.api.Assertions.assertFalse
import org.junit.jupiter.api.Assertions.assertTrue
import org.junit.jupiter.api.Test
import kotlin.math.abs
import kotlin.math.sign

/**
 * Tests the order of the movements. The rule and thresholds are written here, so these tests do not change with the constants of
 * the robot, except for the limits of each mechanism, the tolerances and [ArmTestPosition].
 */
internal class ArmMotionPlannerTest {
    // The case of the 2025 robot: with the pivot below 40 degrees, the wrist cannot go below -30 degrees
    private val rule = ArmRule("Low pivot", MeasureLimits((-90.0).degrees..40.0.degrees), MeasureLimits((-30.0).degrees..135.0.degrees))
    private val travel = 0.25
    private val smallMovement = 5.0

    private val stored = position(90.0, 0.0, 0.0)

    private fun createPlanner(rules: List<ArmRule> = listOf(rule), travelDisplacement: Double = travel) =
        ArmMotionPlanner(rules, travelDisplacement.meters, smallMovement.degrees)

    private fun position(pivotDegrees: Double, elevatorMeters: Double, wristDegrees: Double) =
        ArmPosition(pivotDegrees.degrees, elevatorMeters.meters, wristDegrees.degrees)

    /** What happened during a simulated movement */
    private class Movement(val end: ArmPosition, val phases: List<ArmMotionPhase>, val problems: List<String>, val seconds: Double)

    /**
     * Moves an ideal arm at constant speed, and writes down every moment in which it does something dangerous.
     *
     * @param restingError Each mechanism stops this far below its setpoint (negative: above), in degrees or centimeters.
     * @param canExtend False if the chassis may move. Targets beyond the travel displacement would never be reached.
     */
    private fun simulate(planner: ArmMotionPlanner, start: ArmPosition, restingError: Double = 0.0, maximumSeconds: Double = 10.0,
                         canExtend: Boolean = true, getTarget: (Double) -> ArmPosition?): Movement {
        val loop = 0.02
        var current = start
        val phases = mutableListOf<ArmMotionPhase>()
        val problems = mutableListOf<String>()
        var seconds = 0.0

        fun move(from: Double, to: Double, speed: Double): Double =
            if (abs(to - from) <= speed * loop) to else from + sign(to - from) * speed * loop

        while (seconds < maximumSeconds) {
            val target = getTarget(seconds)
            val setpoints = planner.update(target, current, canExtend)
            if (phases.lastOrNull() != setpoints.phase) phases += setpoints.phase
            if (setpoints.phase == ArmMotionPhase.AT_TARGET) break

            val next = position(
                move(current.pivotAngle.degrees, setpoints.pivotAngle.degrees - restingError, 90.0),
                move(current.elevatorDisplacement.meters, setpoints.elevatorDisplacement.meters - restingError / 100.0, 1.2),
                move(current.wristAngleFromElevator.degrees, setpoints.wristAngleFromElevator.degrees - restingError, 180.0),
            )

            val wristMargin = ArmSystemConstants.WRIST_TOLERANCE.degrees + 1e-6
            if (next.pivotAngle.degrees < 40.0 && next.wristAngleFromElevator.degrees < -30.0 - wristMargin)
                problems += "Collision at $next"

            val elevatorMargin = ArmSystemConstants.ELEVATOR_TOLERANCE.meters + 1e-6
            val isPivotMoving = abs(setpoints.pivotAngle.degrees - current.pivotAngle.degrees) > smallMovement + 1e-6
            val isExtended = current.elevatorDisplacement.meters > travel + elevatorMargin
            val mustRetract = target != null && current.elevatorDisplacement > target.elevatorDisplacement + elevatorMargin.meters
            val isExtending = next.elevatorDisplacement.meters > maxOf(current.elevatorDisplacement.meters, travel) + 0.01 + 1e-6

            if (isPivotMoving && isExtended && (mustRetract || !canExtend)) problems += "Pivot moved before retracting at $current"
            if (isPivotMoving && isExtending) problems += "Extended before the pivot was close at $current"

            current = next
            seconds += loop
        }
        return Movement(current, phases, problems, seconds)
    }

    private fun assertSafeArrival(movement: Movement, description: String) {
        assertTrue(movement.problems.isEmpty()) { "$description: ${movement.problems.first()}" }
        assertEquals(ArmMotionPhase.AT_TARGET, movement.phases.last()) { "$description stopped at ${movement.end}" }
    }

    //
    // COMPLETE MOVEMENTS
    //

    @Test
    fun `the arm moves safely between all the test positions`() {
        val positions = ArmTestPosition.entries.associate { it.name to it.solve().position } + ("STORED" to stored)

        for ((startName, start) in positions) for ((endName, end) in positions) {
            // Exact mechanisms, and others that stop slightly below or above their setpoint
            for (error in listOf(0.0, 1.0, -1.0)) {
                assertSafeArrival(simulate(createPlanner(), start, error) { end }, "$startName -> $endName with error $error")
            }
        }
    }

    @Test
    fun `the arm moves safely to a preset while the chassis may move`() {
        for (start in ArmTestPosition.entries) for (error in listOf(0.0, 1.0, -1.0)) {
            val movement = simulate(createPlanner(), start.solve().position, error, canExtend = false) { stored }
            assertSafeArrival(movement, "${start.name} -> STORED with error $error")
        }
    }

    @Test
    fun `the arm moves safely if the target changes during the movement`() {
        val positions = ArmTestPosition.entries.map { it.solve().position } + stored

        for (start in positions) for (first in positions) for (second in positions) for (change in listOf(0.1, 0.4, 0.8)) {
            // If the arm arrives at the first target before the change, the simulation ends there
            val movement = simulate(createPlanner(), start) { seconds -> if (seconds < change) first else second }
            assertSafeArrival(movement, "$start -> $first -> $second at $change s")
        }
    }

    @Test
    fun `without the planner's guards the same movements are dangerous`() {
        // Confirms that the simulation really detects problems
        val high = position(60.0, 1.0, -75.0)
        val low = position(25.0, 0.0, -10.0)

        val withoutRules = simulate(createPlanner(rules = emptyList()), low) { position(60.0, 0.2, -75.0) }
        assertTrue(withoutRules.problems.any { it.startsWith("Collision") })

        val withoutTravelLimit = simulate(createPlanner(travelDisplacement = 2.0), high) { stored }
        assertTrue(withoutTravelLimit.problems.any { it.startsWith("Pivot moved") })

        val extendsEarly = simulate(createPlanner(travelDisplacement = 2.0), stored) { high }
        assertTrue(extendsEarly.problems.any { it.startsWith("Extended before") })
    }

    //
    // ORDER
    //

    @Test
    fun `a short extension moves everything at the same time`() {
        val setpoints = createPlanner().update(position(60.0, 0.12, -20.0), stored, canExtend = true)

        assertEquals(ArmMotionPhase.PIVOTING, setpoints.phase)
        assertEquals(60.0, setpoints.pivotAngle.degrees, 1e-9)
        assertEquals(0.12, setpoints.elevatorDisplacement.meters, 1e-9)
        assertEquals(-20.0, setpoints.wristAngleFromElevator.degrees, 1e-9)
    }

    @Test
    fun `a long extension waits for the pivot`() {
        val target = position(60.0, 0.76, -20.0)

        val far = createPlanner().update(target, stored, canExtend = true)
        assertEquals(60.0, far.pivotAngle.degrees, 1e-9)
        assertEquals(travel, far.elevatorDisplacement.meters, 1e-9)

        val close = createPlanner().update(target, position(63.0, travel, -20.0), canExtend = true)
        assertEquals(ArmMotionPhase.FINISHING, close.phase)
        assertEquals(0.76, close.elevatorDisplacement.meters, 1e-9)
    }

    @Test
    fun `an extended elevator retracts before the pivot moves`() {
        val movement = simulate(createPlanner(), position(60.0, 0.76, -20.0)) { stored }

        assertSafeArrival(movement, "Extended to stored")
        assertEquals(ArmMotionPhase.PREPARING, movement.phases.first())
        assertTrue(ArmMotionPhase.PIVOTING in movement.phases)
    }

    @Test
    fun `to a shorter extension the elevator retracts first and only to its target`() {
        val planner = createPlanner()
        val target = position(60.0, 0.7, -10.0)

        val retracting = planner.update(target, position(72.0, 1.25, -10.0), canExtend = true)
        assertEquals(ArmMotionPhase.PREPARING, retracting.phase)
        assertEquals(72.0, retracting.pivotAngle.degrees, 1e-9)
        assertEquals(0.7, retracting.elevatorDisplacement.meters, 1e-9)

        // It does not need to retract to the travel displacement
        val pivoting = planner.update(target, position(72.0, 0.7, -10.0), canExtend = true)
        assertEquals(ArmMotionPhase.PIVOTING, pivoting.phase)
        assertEquals(60.0, pivoting.pivotAngle.degrees, 1e-9)
        assertEquals(0.7, pivoting.elevatorDisplacement.meters, 1e-9)
    }

    @Test
    fun `to a longer extension the pivot moves first and the elevator waits without retracting`() {
        val planner = createPlanner()
        val target = position(72.0, 1.25, -10.0)

        val pivoting = planner.update(target, position(60.0, 0.7, -10.0), canExtend = true)
        assertEquals(ArmMotionPhase.PIVOTING, pivoting.phase)
        assertEquals(72.0, pivoting.pivotAngle.degrees, 1e-9)
        assertEquals(0.7, pivoting.elevatorDisplacement.meters, 1e-9)

        // It holds the same extension, although gravity lowers it a little
        assertEquals(0.7, planner.update(target, position(64.0, 0.69, -10.0), canExtend = true).elevatorDisplacement.meters, 1e-9)

        // When 5 degrees are left, it extends
        assertEquals(1.25, planner.update(target, position(67.5, 0.69, -10.0), canExtend = true).elevatorDisplacement.meters, 1e-9)
    }

    @Test
    fun `the pivot is slower with the elevator extended`() {
        val target = position(72.0, 1.25, -10.0)
        val short = createPlanner().update(target, position(45.0, travel, -10.0), canExtend = true)
        val extended = createPlanner().update(target, position(60.0, 0.7, -10.0), canExtend = true)

        assertEquals(SubsystemsMotionTargets.JOINT_PRIMARY_MOTION_TARGETS, short.pivotMotionTargets)
        assertEquals(ArmSystemConstants.EXTENDED_PIVOT_MOTION_TARGETS, extended.pivotMotionTargets)
        assertTrue(extended.pivotMotionTargets.cruiseVelocity < short.pivotMotionTargets.cruiseVelocity)
    }

    @Test
    fun `an extended elevator allows small corrections of the pivot`() {
        val setpoints = createPlanner().update(position(63.0, 0.8, -20.0), position(60.0, 0.76, -20.0), canExtend = true)

        assertEquals(63.0, setpoints.pivotAngle.degrees, 1e-9)
        assertEquals(0.8, setpoints.elevatorDisplacement.meters, 1e-9)
    }

    @Test
    fun `the pivot goes down only after the wrist is safe`() {
        val setpoints = createPlanner().update(position(25.0, 0.0, -10.0), position(60.0, 0.0, -75.0), canExtend = true)

        assertEquals(ArmMotionPhase.PREPARING, setpoints.phase)
        assertEquals(60.0, setpoints.pivotAngle.degrees, 1e-9)
        assertEquals(-10.0, setpoints.wristAngleFromElevator.degrees, 1e-9)
    }

    @Test
    fun `the wrist goes down only after the pivot is high`() {
        val target = position(60.0, 0.0, -75.0)

        val low = createPlanner().update(target, position(25.0, 0.0, -10.0), canExtend = true)
        assertEquals(60.0, low.pivotAngle.degrees, 1e-9)
        assertEquals(-30.0, low.wristAngleFromElevator.degrees, 1e-9)

        val high = createPlanner().update(target, position(41.0, 0.0, -30.0), canExtend = true)
        assertEquals(-75.0, high.wristAngleFromElevator.degrees, 1e-9)
    }

    //
    // WAITING
    //

    @Test
    fun `if the chassis stops being aligned the whole arm holds its position`() {
        val planner = createPlanner()
        val solution = ArmTestPosition.HIGH.solve()
        assertEquals(ArmMotionPhase.AT_TARGET, planner.update(solution, solution.position).phase)

        val setpoints = planner.update(ArmTestPosition.HIGH.solve(chassisAlignment = null), solution.position)
        assertEquals(ArmMotionPhase.WAITING, setpoints.phase)
        assertEquals(solution.pivotAngle.degrees, setpoints.pivotAngle.degrees, 1e-9)
        assertEquals(solution.elevatorDisplacement.meters, setpoints.elevatorDisplacement.meters, 1e-9)
        assertEquals(solution.wristAngleFromElevator.degrees, setpoints.wristAngleFromElevator.degrees, 1e-9)

        // It continues as soon as the chassis is aligned again
        assertEquals(ArmMotionPhase.AT_TARGET, planner.update(solution, solution.position).phase)
    }

    @Test
    fun `if the robot starts too far the arm waits and moves when it can reach`() {
        val planner = createPlanner()
        val target = ArmTestPosition.HIGH.target
        fun solve(distance: Double) = ArmSystem.solve(target, Translation2d(distance, ArmTestPosition.HIGH.tagToRobot.y),
            ArmPoseSource.VISION, ALIGNED_CHASSIS, ArmSystemConstants.WRIST_OFFSET)

        assertEquals(ArmMotionPhase.WAITING, planner.update(solve(1.6), stored).phase)
        assertEquals(stored.pivotAngle.degrees, planner.update(solve(1.5), stored).pivotAngle.degrees, 1e-9)

        val close = solve(0.9)
        val setpoints = planner.update(close, stored)
        assertEquals(ArmMotionPhase.PIVOTING, setpoints.phase)
        assertEquals(close.pivotAngle.degrees, setpoints.pivotAngle.degrees, 1e-9)
    }

    @Test
    fun `going to idle after scoring retracts the elevator before moving the pivot`() {
        val planner = createPlanner()
        val scoring = ArmTestPosition.HIGH.solve()
        planner.update(scoring, scoring.position)

        // The driver releases the button: the chassis may move, so the elevator cannot stay extended
        val setpoints = planner.update(stored, scoring.position, canExtend = false)
        assertEquals(ArmMotionPhase.PREPARING, setpoints.phase)
        assertEquals(scoring.pivotAngle.degrees, setpoints.pivotAngle.degrees, 1e-9)
        assertEquals(stored.elevatorDisplacement.meters, setpoints.elevatorDisplacement.meters, 1e-9)
    }

    @Test
    fun `holding does not follow an arm that falls`() {
        val planner = createPlanner()
        planner.update(null, position(60.0, 0.1, -20.0), canExtend = true)
        val setpoints = planner.update(null, position(58.0, 0.08, -22.0), canExtend = true)

        assertEquals(60.0, setpoints.pivotAngle.degrees, 1e-9)
        assertEquals(0.1, setpoints.elevatorDisplacement.meters, 1e-9)
        assertEquals(-20.0, setpoints.wristAngleFromElevator.degrees, 1e-9)

        planner.reset()
        assertEquals(58.0, planner.update(null, position(58.0, 0.08, -22.0), canExtend = true).pivotAngle.degrees, 1e-9)
    }

    @Test
    fun `it does not move to unsafe targets`() {
        val brokenRule = position(30.0, 0.0, -75.0)
        val outsideLimits = position(60.0, 9.0, 0.0)

        for (target in listOf(brokenRule, outsideLimits)) {
            val setpoints = createPlanner().update(target, stored, canExtend = true)
            assertEquals(ArmMotionPhase.WAITING, setpoints.phase)
            assertEquals(90.0, setpoints.pivotAngle.degrees, 1e-9)
        }
    }

    @Test
    fun `it does not extend while the chassis may move`() {
        val setpoints = createPlanner().update(position(60.0, 0.76, -20.0), position(60.0, travel, -20.0), canExtend = false)

        assertEquals(travel, setpoints.elevatorDisplacement.meters, 1e-9)
        assertFalse(setpoints.phase == ArmMotionPhase.AT_TARGET)
    }

    @Test
    fun `both wrist angles describe the same position`() {
        val current = position(60.0, 0.0, -20.0)
        val setpoints = createPlanner().update(position(80.0, 0.0, -45.0), current, canExtend = true)

        val fromHorizontal = ArmPosition.fromHorizontalWrist(current.pivotAngle, 0.0.meters, setpoints.wristAngle)
        assertEquals(setpoints.wristAngleFromElevator.degrees, fromHorizontal.wristAngleFromElevator.degrees, 1e-9)
    }
}
