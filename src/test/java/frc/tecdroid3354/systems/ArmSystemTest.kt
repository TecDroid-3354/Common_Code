package frc.tecdroid3354.systems

import edu.wpi.first.hal.HAL
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.geometry.Transform2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.wpilibj2.command.CommandScheduler
import frc.tecdroid3354.constants.ArmSystemConstants
import frc.tecdroid3354.constants.RobotDimensions
import frc.tecdroid3354.constants.RobotTransformations
import frc.tecdroid3354.utils.degrees
import frc.tecdroid3354.utils.meters
import frc.tecdroid3354.utils.metersPerSecond
import frc.tecdroid3354.utils.radians
import org.junit.jupiter.api.AfterEach
import org.junit.jupiter.api.Assertions.assertEquals
import org.junit.jupiter.api.Assertions.assertFalse
import org.junit.jupiter.api.Assertions.assertNotEquals
import org.junit.jupiter.api.Assertions.assertTrue
import org.junit.jupiter.api.Test
import org.junit.jupiter.params.ParameterizedTest
import org.junit.jupiter.params.provider.EnumSource
import kotlin.math.absoluteValue
import kotlin.math.cos
import kotlin.math.sin
import kotlin.random.Random

internal class ArmSystemTest {
    private val ideal = ArmSystemConstants.IDEAL_DISTANCE.meters

    // What the robot reports. Each test changes what it needs
    private val stow = ArmTarget.STOW.fixedPosition!!
    private var arm = stow
    private var error = Transform2d()
    private var speed = 0.0
    private var tagDistance: Distance? = null

    init {
        assertTrue(HAL.initialize(500, 0))
    }

    private val armSystem = ArmSystem({ arm }, { error }, { speed.metersPerSecond }, { tagDistance })

    @AfterEach
    fun stop() = CommandScheduler.getInstance().unregisterAllSubsystems()

    private fun position(pivotDegrees: Double, elevatorMeters: Double, wristDegrees: Double) =
        ArmPosition(pivotDegrees.degrees, elevatorMeters.meters, wristDegrees.degrees)

    private fun go(target: ArmTarget?) = (if (target != null) armSystem.setTarget(target) else armSystem.setIdle()).initialize()

    private fun setDistanceError(meters: Double) {
        error = Transform2d(meters, 0.0, Rotation2d.kZero)
        tagDistance = (ideal + meters).meters
    }

    private fun getSavedPosition(target: ArmTarget) = target.fixedPosition ?: armSystem.calculatePosition(target, ideal.meters)

    /** Places the arm at [position], and returns the setpoint of the next loop */
    private fun runLoop(position: ArmPosition = arm): ArmPosition {
        arm = position
        armSystem.periodic()
        return armSystem.getCurrentSetpoint()
    }

    private fun assertPosition(expected: ArmPosition, actual: ArmPosition, message: String = "") {
        assertEquals(expected.pivotAngle.degrees, actual.pivotAngle.degrees, 1e-6, message)
        assertEquals(expected.elevatorDisplacement.meters, actual.elevatorDisplacement.meters, 1e-6, message)
        assertEquals(expected.wristAngle.degrees, actual.wristAngle.degrees, 1e-6, message)
    }

    //
    // KINEMATICS
    //

    /** The opposite calculation: where the game piece is. The wrist is at 90 degrees from the elevator, and the game piece is opposite */
    @ParameterizedTest
    @EnumSource(ArmTarget::class, names = ["L1", "L2", "L3", "L4"])
    fun `the game piece reaches the target at the entrance angle`(target: ArmTarget) {
        for (distance in listOf(0.7, 0.8, 0.95)) {
            val position = armSystem.calculatePosition(target, distance.meters)
            val pivot = position.pivotAngle.radians
            val gamePiece = pivot + position.wristAngle.radians + Math.PI / 2.0 - Math.PI
            val elevator = RobotDimensions.ELEVATOR_MINIMUM_LENGTH.meters + position.elevatorDisplacement.meters
            val length = RobotDimensions.WRIST_TO_GAME_PIECE_LENGTH.meters

            val forward = RobotTransformations.ROBOT_TO_PIVOT.x + elevator * cos(pivot) + length * cos(gamePiece)
            val up = RobotTransformations.ROBOT_TO_PIVOT.z + elevator * sin(pivot) + length * sin(gamePiece)

            assertEquals(0.0, target.endpoint!!.getDistance(Translation2d(distance - forward, up - ArmSystemConstants.TAG_HEIGHT.meters)), 1e-9)
            assertEquals(-target.entranceAngle.degrees, gamePiece.radians.degrees, 1e-9)
        }
    }

    /** The table of the document. If a constant changes, update both */
    @Test
    fun `the saved positions are the ones of the document`() {
        val expected = mapOf(ArmTarget.L1 to position(41.4, 0.082, 33.6), ArmTarget.L2 to position(55.2, 0.373, -0.2),
            ArmTarget.L3 to position(63.8, 0.719, -8.8), ArmTarget.L4 to position(71.9, 1.250, -11.9))

        for ((target, position) in expected) {
            val actual = armSystem.calculatePosition(target, ideal.meters)
            assertEquals(position.pivotAngle.degrees, actual.pivotAngle.degrees, 0.06)
            assertEquals(position.elevatorDisplacement.meters, actual.elevatorDisplacement.meters, 0.0006)
            assertEquals(position.wristAngle.degrees, actual.wristAngle.degrees, 0.06)
        }
    }

    //
    // SAVED POSITIONS AND VISION
    //

    @ParameterizedTest
    @EnumSource(ArmTarget::class, names = ["L1", "L2", "L3", "L4"])
    fun `inside the tolerance it always uses the saved position and ignores vision`(target: ArmTarget) {
        val saved = armSystem.calculatePosition(target, ideal.meters)
        go(target)

        repeat(100) {
            setDistanceError(Random.nextDouble(-0.029, 0.029))
            tagDistance = Random.nextDouble(0.0, 3.0).meters // Vision could say anything
            assertPosition(saved, runLoop(saved))
        }
        assertTrue(armSystem.isAtTarget())
    }

    /** Moves the robot at 0.25 m/s, and returns the distance for which each setpoint was calculated. Vision reads [getReading] */
    private fun approach(from: Double, to: Double, getReading: (loop: Int, distance: Double) -> Double?): List<Double> {
        val step = if (to > from) 0.005 else -0.005
        return (0..((to - from) / step).toInt() + 20).map { loop ->
            val distance = if (step > 0) minOf(from + loop * step, to) else maxOf(from + loop * step, to)
            setDistanceError(distance - ideal)
            tagDistance = getReading(loop, distance)?.meters
            val position = runLoop(armSystem.getCurrentSetpoint())
            (70..110).map { it / 100.0 }.zipWithNext().firstNotNullOf { (near, far) -> // The pivot is lower from farther away
                val nearPivot = armSystem.calculatePosition(ArmTarget.L4, near.meters).pivotAngle.degrees
                val farPivot = armSystem.calculatePosition(ArmTarget.L4, far.meters).pivotAngle.degrees
                if (position.pivotAngle.degrees in farPivot..nearPivot)
                    near + (far - near) * (nearPivot - position.pivotAngle.degrees) / (nearPivot - farPivot) else null
            }
        }
    }

    private fun assertSmooth(distances: List<Double>) = distances.zipWithNext().forEach { (previous, next) ->
        assertTrue((next - previous).absoluteValue < 0.0062) { "The arm jumped from $previous to $next m" }
    }

    @Test
    fun `outside the tolerance vision corrects the arm continuously`() {
        arm = getSavedPosition(ArmTarget.L4)
        go(ArmTarget.L4)
        runLoop()

        val away = approach(from = 0.8, to = 1.0) { _, distance -> distance }
        assertSmooth(away)
        assertEquals(away.sorted(), away) { "It went back: $away" }
        assertPosition(armSystem.calculatePosition(ArmTarget.L4, 1.0.meters), armSystem.getCurrentSetpoint())

        val back = approach(from = 1.0, to = 0.8) { _, distance -> distance }
        assertSmooth(back)
        assertEquals(back.sortedDescending(), back) { "It went back: $back" }
        assertPosition(getSavedPosition(ArmTarget.L4), armSystem.getCurrentSetpoint())
    }

    @Test
    fun `bad readings do not swing the arm`() {
        arm = getSavedPosition(ArmTarget.L4)
        go(ArmTarget.L4)
        runLoop()

        // Outside the saved positions: completely ignored
        val outside = listOf(0.0, -1.0, 0.3, 0.79, 1.01, 5.0, Double.NaN, null)
        assertSmooth(approach(from = 0.8, to = 0.9) { loop, distance -> if (loop % 2 == 0) outside[loop / 2 % outside.size] else distance })
        val corrected = armSystem.getCurrentSetpoint()
        for (reading in outside) {
            tagDistance = reading?.meters
            assertPosition(corrected, runLoop(corrected), "$reading m")
        }

        // Between the saved positions: 1 of every 5 readings is wrong, and the arm moves less than 1 cm
        val inside = approach(from = 0.9, to = 0.9) { loop, distance -> if (loop % 5 == 0) listOf(0.81, 0.99)[loop % 2] else distance }
        assertSmooth(inside)
        assertTrue(inside.all { (it - 0.9).absoluteValue < 0.01 }) { "$inside" }
    }

    @Test
    fun `it is not at the target until the correction ends`() {
        arm = getSavedPosition(ArmTarget.L3)
        setDistanceError(0.15)
        go(ArmTarget.L3)
        runLoop(armSystem.getCurrentSetpoint())
        assertFalse(armSystem.isAtTarget())

        repeat(30) { runLoop(armSystem.getCurrentSetpoint()) }
        assertTrue(armSystem.isAtTarget())
        assertPosition(armSystem.calculatePosition(ArmTarget.L3, (ideal + 0.15).meters), arm)
    }

    @Test
    fun `an error close to the tolerance does not alternate between the saved position and the corrected one`() {
        val saved = getSavedPosition(ArmTarget.L3)
        arm = saved
        go(ArmTarget.L3)

        val isSaved = List(200) {
            setDistanceError(0.03 + Random.nextDouble(-0.01, 0.01))
            runLoop(saved).pivotAngle.degrees == saved.pivotAngle.degrees
        }
        assertTrue(isSaved.zipWithNext().count { (previous, next) -> previous != next } <= 1) { "$isSaved" }
    }

    @Test
    fun `outside the tolerance it holds if the robot is fast, there is no tag, or it cannot reach`() {
        fun assertHolds(message: String) {
            go(null)
            go(ArmTarget.L3)
            assertPosition(stow, runLoop(stow), message)
            assertFalse(armSystem.isAtTarget())
        }

        setDistanceError(0.10)
        speed = 0.31
        assertHolds("Fast")
        speed = 0.29
        go(ArmTarget.L3)
        assertNotEquals(arm.pivotAngle, runLoop().pivotAngle)

        tagDistance = null
        assertHolds("Without a tag")
        tagDistance = 0.0.meters
        assertHolds("Without a 3D position")
        setDistanceError(2.0)
        assertHolds("Too far")
    }

    @Test
    fun `it holds with a lateral or heading error, also in the middle of a movement`() {
        val middle = position(60.0, 0.5, -10.0)

        for (unsafe in listOf(Transform2d(0.0, -0.04, Rotation2d.kZero), Transform2d(0.0, 0.0, Rotation2d.fromDegrees(1.5)))) {
            error = Transform2d()
            go(ArmTarget.L4)
            assertEquals(71.9, runLoop(middle).pivotAngle.degrees, 0.06)

            error = unsafe
            assertPosition(middle, runLoop(middle))
            assertPosition(middle, runLoop(position(59.0, 0.48, -12.0))) // It does not follow an arm that falls

            error = Transform2d()
            assertEquals(71.9, runLoop(middle).pivotAngle.degrees, 0.06)
        }
    }

    @Test
    fun `if the robot speeds up, the arm goes to the saved position unless it did not start yet`() {
        val corrected = armSystem.calculatePosition(ArmTarget.L3, (ideal + 0.10).meters)
        setDistanceError(0.10)
        go(ArmTarget.L3)
        repeat(20) { runLoop(corrected) }
        assertPosition(corrected, runLoop(corrected))

        speed = 1.0
        assertEquals(getSavedPosition(ArmTarget.L3).elevatorDisplacement, runLoop(corrected).elevatorDisplacement)
        assertPosition(getSavedPosition(ArmTarget.L3), runLoop(corrected.copy(elevatorDisplacement = 0.72.meters, pivotAngle = 62.0.degrees)))

        speed = 0.0
        repeat(20) { runLoop(corrected) }
        assertPosition(corrected, runLoop(corrected))

        go(ArmTarget.STOW)
        runLoop(stow)
        speed = 1.0
        go(ArmTarget.L3)
        assertPosition(stow, runLoop(stow))
    }

    @ParameterizedTest
    @EnumSource(ArmTarget::class, names = ["HOME", "STOW", "INTAKE"])
    fun `the fixed targets do not depend on the chassis or vision`(target: ArmTarget) {
        error = Transform2d(3.0, 2.0, Rotation2d.kCCW_90deg)
        speed = 3.0
        arm = position(45.0, 0.0, 0.0)
        go(target)
        repeat(200) { moveArm(restingError = 0.0) }

        assertPosition(target.fixedPosition!!, arm)
        assertTrue(armSystem.isAtTarget())
    }

    @Test
    fun `idle stops the arm wherever it is`() {
        val middle = position(60.0, 0.5, -10.0)
        go(ArmTarget.L4)
        runLoop(middle)
        go(null)

        assertPosition(middle, runLoop(middle))
        assertPosition(middle, runLoop(position(59.0, 0.48, -12.0)))
    }

    //
    // ORDER OF THE MOVEMENTS
    //

    @Test
    fun `to a shorter extension the elevator retracts first`() {
        val l4 = armSystem.calculatePosition(ArmTarget.L4, ideal.meters)
        val l3 = armSystem.calculatePosition(ArmTarget.L3, ideal.meters)
        arm = l4
        go(ArmTarget.L3)

        assertPosition(l3.copy(pivotAngle = l4.pivotAngle), runLoop(l4))
        assertPosition(l3, runLoop(l3.copy(pivotAngle = l4.pivotAngle)))
    }

    @Test
    fun `to a longer extension the pivot moves first and slower`() {
        val l4 = armSystem.calculatePosition(ArmTarget.L4, ideal.meters)
        val l3 = armSystem.calculatePosition(ArmTarget.L3, ideal.meters)
        arm = l3
        go(ArmTarget.L4)

        assertPosition(l4.copy(elevatorDisplacement = l3.elevatorDisplacement), runLoop(l3))
        assertEquals(ArmSystemConstants.EXTENDED_PIVOT_MOTION_TARGETS, armSystem.getPivotMotionTargets())
        assertPosition(l4, runLoop(l3.copy(pivotAngle = l4.pivotAngle - 4.9.degrees)))
    }

    @Test
    fun `with a low pivot the wrist moves to a safe angle first`() {
        arm = position(25.0, 0.0, -75.0)
        go(ArmTarget.STOW)

        assertEquals(25.0, runLoop().pivotAngle.degrees, 1e-6)
        assertEquals(-30.0, armSystem.getCurrentSetpoint().wristAngle.degrees, 1e-6)
        assertEquals(45.0, runLoop(position(25.0, 0.0, -30.0)).pivotAngle.degrees, 1e-6)
        assertEquals(-35.0, runLoop(position(36.0, 0.0, -30.0)).wristAngle.degrees, 1e-6)
    }

    /** Ideal arm at constant speed. The mechanisms can stop [restingError] away from the setpoint (degrees, and centimeters) */
    private fun moveArm(restingError: Double) {
        fun move(from: Double, to: Double, step: Double) = from + (to - from).coerceIn(-step, step)
        val setpoint = armSystem.getCurrentSetpoint()
        val start = arm

        runLoop(position(
            move(arm.pivotAngle.degrees, setpoint.pivotAngle.degrees - restingError, 1.8),
            move(arm.elevatorDisplacement.meters, setpoint.elevatorDisplacement.meters - restingError / 100.0, 0.024),
            move(arm.wristAngle.degrees, setpoint.wristAngle.degrees - restingError, 3.6),
        ))

        val goal = getSavedPosition(armSystem.getTarget()!!)
        val isPivotFar = (goal.pivotAngle.degrees - start.pivotAngle.degrees).absoluteValue > 5.0
        val maximumExtension = maxOf(goal.elevatorDisplacement.meters, 0.254) + 0.0201
        val isPivotMoving = (setpoint.pivotAngle.degrees - start.pivotAngle.degrees).absoluteValue > 1.01

        assertFalse(isPivotFar && isPivotMoving && start.elevatorDisplacement.meters > maximumExtension) { "Not retracted: $start" }
        assertFalse(arm.pivotAngle.degrees < 35.0 && arm.wristAngle.degrees < -33.1) { "Collision: $arm" }
    }

    @Test
    fun `the arm always arrives safely, also if the target changes in the middle`() {
        val targets = ArmTarget.entries

        for (first in targets) for (second in targets) for (change in listOf(5, 20, 40, 100)) for (restingError in listOf(-1.0, 0.0, 1.0)) {
            arm = position(25.0, 0.0, -20.0)
            go(first)
            repeat(change) { moveArm(restingError) }
            go(second)
            repeat(200) { moveArm(restingError) }
            assertTrue(armSystem.isAtTarget()) { "$first -> $second after $change loops stopped at $arm" }
        }
    }

    @Test
    fun `the horizontal wrist setpoint points opposite to the game piece`() {
        arm = armSystem.calculatePosition(ArmTarget.L2, ideal.meters)
        go(ArmTarget.L2)

        assertEquals(180.0 - 35.0, armSystem.getHorizontalWristSetpoint().degrees, 1e-6)
    }
}
