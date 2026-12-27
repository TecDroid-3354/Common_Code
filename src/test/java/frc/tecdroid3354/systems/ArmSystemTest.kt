package frc.tecdroid3354.systems

import edu.wpi.first.hal.HAL
import edu.wpi.first.math.MathUtil
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Pose3d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.geometry.Rotation3d
import edu.wpi.first.math.geometry.Transform2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.units.measure.Angle
import frc.tecdroid3354.constants.ArmSystemConstants
import frc.tecdroid3354.constants.RobotDimensions
import frc.tecdroid3354.constants.RobotTransformations
import frc.tecdroid3354.subsystems.vision.Vision
import frc.tecdroid3354.subsystems.vision.VisionConstants
import frc.tecdroid3354.subsystems.vision.VisionIO
import frc.tecdroid3354.utils.degrees
import frc.tecdroid3354.utils.meters
import frc.tecdroid3354.utils.radians
import org.junit.jupiter.api.Assertions.assertEquals
import org.junit.jupiter.api.Assertions.assertFalse
import org.junit.jupiter.api.Assertions.assertNull
import org.junit.jupiter.api.Assertions.assertTrue
import org.junit.jupiter.api.Test
import org.junit.jupiter.params.ParameterizedTest
import org.junit.jupiter.params.provider.EnumSource
import org.junit.jupiter.params.provider.ValueSource
import java.util.function.Supplier
import kotlin.math.cos
import kotlin.math.sin

/** Tests the inverse kinematics, the choice between vision and odometry, and when a solution is safe */
internal class ArmSystemTest {
    private val delta = 1e-9

    /**
     * The opposite calculation: where the game piece is, relative to the tag, with the given mechanisms. It uses the wrist relative to
     * the elevator, as a real arm does, so it also checks that angle. At 0 degrees, the wrist is perpendicular to the elevator towards
     * the back of the robot, and the game piece comes out to the front.
     */
    private fun forwardKinematics(position: ArmPosition, tagToRobot: Translation2d): Translation2d {
        val pivot = position.pivotAngle.radians
        val wrist = pivot + Math.PI / 2.0 + position.wristAngleFromElevator.radians
        val gamePiece = wrist - Math.PI
        val elevatorLength = RobotDimensions.ELEVATOR_MINIMUM_LENGTH.meters + position.elevatorDisplacement.meters
        val gamePieceLength = RobotDimensions.WRIST_TO_GAME_PIECE_LENGTH.meters

        val forward = RobotTransformations.ROBOT_TO_PIVOT.x + elevatorLength * cos(pivot) + gamePieceLength * cos(gamePiece)
        val up = RobotTransformations.ROBOT_TO_PIVOT.z + elevatorLength * sin(pivot) + gamePieceLength * sin(gamePiece)

        return Translation2d(tagToRobot.x - forward, tagToRobot.y + up) // The robot faces the tag
    }

    //
    // INVERSE KINEMATICS
    //

    @ParameterizedTest
    @EnumSource(ArmTestPosition::class)
    fun `the game piece reaches the target`(position: ArmTestPosition) {
        val endpoint = forwardKinematics(position.solve().position, position.tagToRobot)

        assertEquals(position.target.tagToEndpoint.x, endpoint.x, delta)
        assertEquals(position.target.tagToEndpoint.y, endpoint.y, delta)
    }

    @ParameterizedTest
    @EnumSource(ArmTestPosition::class)
    fun `the game piece points at the entrance angle and the wrist to the opposite side`(position: ArmTestPosition) {
        val solution = position.solve()

        assertEquals(-position.target.entranceAngle.degrees, solution.gamePieceAngle.degrees, delta)
        assertSameAngle(180.0 - position.target.entranceAngle.degrees, solution.wristAngle.degrees)
        assertSameAngle(solution.pivotAngle.degrees + 90.0 + solution.wristAngleFromElevator.degrees, solution.wristAngle.degrees)
    }

    @ParameterizedTest
    @ValueSource(doubles = [-90.0, 0.0, 37.0, 180.0])
    fun `the offset only changes the wrist`(offset: Double) {
        val position = ArmTestPosition.MIDDLE
        fun solve(wristOffset: Angle?) =
            ArmSystem.solve(position.target, position.tagToRobot, ArmPoseSource.VISION, ALIGNED_CHASSIS, wristOffset)
        val default = solve(null)
        val solution = solve(offset.degrees)

        // The game piece, the pivot and the elevator are the same
        assertSameVector(default.vectors.wristToGamePiece, solution.vectors.wristToGamePiece)
        assertEquals(default.gamePieceAngle.degrees, solution.gamePieceAngle.degrees, delta)
        assertEquals(default.pivotAngle.degrees, solution.pivotAngle.degrees, delta)
        assertEquals(default.elevatorDisplacement.meters, solution.elevatorDisplacement.meters, delta)

        assertSameAngle(solution.gamePieceAngle.degrees + offset, solution.wristAngle.degrees)
        assertSameAngle(default.wristAngleFromElevator.degrees + offset, solution.wristAngleFromElevator.degrees)
        assertSameVector(solution.vectors.wrist, solution.position.wrist)
        assertSameVector(solution.vectors.wristToGamePiece, solution.position.getWristToGamePiece(offset.degrees))
    }

    @Test
    fun `without an offset the wrist points in the same direction as the game piece`() {
        val position = ArmTestPosition.MIDDLE
        val solution = ArmSystem.solve(position.target, position.tagToRobot, ArmPoseSource.VISION, ALIGNED_CHASSIS)

        assertEquals(solution.gamePieceAngle.degrees, solution.wristAngle.degrees, delta)
        assertSameVector(solution.vectors.wristToGamePiece, solution.vectors.wrist)
    }

    /** 180 and -180 degrees are the same angle */
    private fun assertSameAngle(expectedDegrees: Double, actualDegrees: Double) =
        assertEquals(0.0, MathUtil.inputModulus(expectedDegrees - actualDegrees, -180.0, 180.0), delta) {
            "Expected $expectedDegrees but was $actualDegrees"
        }

    private fun assertSameVector(expected: Translation2d, actual: Translation2d) =
        assertEquals(0.0, expected.getDistance(actual), delta) { "Expected $expected but was $actual" }

    @ParameterizedTest
    @EnumSource(ArmTestPosition::class)
    fun `every path of vectors ends at the target`(position: ArmTestPosition) {
        val vectors = position.solve().vectors

        assertSameVector(vectors.tagToEndpoint, vectors.tagToRobot + vectors.robotToEndpoint)                               // T1 + F
        assertSameVector(vectors.tagToEndpoint, vectors.tagToRobot + vectors.robotToPivot + vectors.pivotToEndpoint)        // T1 + T2 + r
        assertSameVector(vectors.tagToEndpoint,
            vectors.tagToRobot + vectors.robotToPivot + vectors.pivotToWrist + vectors.wristToGamePiece)                    // T1 + T2 + e + g
    }

    @ParameterizedTest
    @EnumSource(ArmTestPosition::class)
    fun `the vectors calculated back from the mechanisms are the same`(position: ArmTestPosition) {
        val solution = position.solve()

        assertSameVector(solution.vectors.pivotToWrist, solution.position.pivotToWrist)
        assertSameVector(solution.vectors.wristToGamePiece, solution.position.getWristToGamePiece(ArmSystemConstants.WRIST_OFFSET))
        assertSameVector(solution.vectors.wrist, solution.position.wrist)
    }

    @ParameterizedTest
    @EnumSource(ArmTestPosition::class)
    fun `every test position is safe`(position: ArmTestPosition) {
        val solution = position.solve()

        assertTrue(solution.isReachable, "Outside the limits: $solution")
        assertTrue(solution.brokenRules.isEmpty(), "Breaks ${solution.brokenRules}")
        assertTrue(solution.isSafeToMove)
    }

    @Test
    fun `the pivot is 90 degrees when the wrist is exactly above it`() {
        // The game piece points straight up, so the endpoint is also above the pivot
        val target = ArmTarget(1, Translation2d(1.0 - RobotTransformations.ROBOT_TO_PIVOT.x, 1.0), (-90.0).degrees)
        val solution = ArmSystem.solve(target, Translation2d(1.0, -0.5), ArmPoseSource.VISION, ALIGNED_CHASSIS,
            ArmSystemConstants.WRIST_OFFSET)

        assertEquals(90.0, solution.pivotAngle.degrees, delta)
        assertEquals(90.0, solution.gamePieceAngle.degrees, delta)
        assertEquals(-90.0, solution.wristAngle.degrees, delta)
        assertEquals(90.0, solution.wristAngleFromElevator.degrees, delta) // The game piece is aligned with the elevator
    }

    @Test
    fun `the wrist is at 0 degrees when it is perpendicular to the elevator`() {
        // With a vertical elevator, perpendicular to it is also horizontal
        val vertical = ArmPosition.fromHorizontalWrist(90.0.degrees, 0.0.meters, 180.0.degrees)
        assertEquals(0.0, vertical.wristAngleFromElevator.degrees, delta)

        // With the elevator at 30 degrees, its back side points to 120 degrees
        val low = ArmPosition.fromHorizontalWrist(30.0.degrees, 0.0.meters, 120.0.degrees)
        assertEquals(0.0, low.wristAngleFromElevator.degrees, delta)
        assertEquals(0.0, low.pivotToWrist.dot(low.wrist), delta)
    }

    @Test
    fun `the pivot is 0 degrees when the wrist is exactly in front of it`() {
        val target = ArmTarget(1, Translation2d(0.0, -0.5 + RobotTransformations.ROBOT_TO_PIVOT.z), 0.0.degrees)
        val solution = ArmSystem.solve(target, Translation2d(2.0, -0.5), ArmPoseSource.VISION, ALIGNED_CHASSIS)

        assertEquals(0.0, solution.pivotAngle.degrees, delta)
        assertEquals(0.0, solution.gamePieceAngle.degrees, delta)
    }

    //
    // SAFETY OF THE SOLUTION
    //

    @Test
    fun `it is not safe without a report of the chassis`() {
        assertFalse(ArmTestPosition.MIDDLE.solve(chassisAlignment = null).isSafeToMove)
    }

    @Test
    fun `it is not safe if any error of the chassis is outside its tolerance`() {
        for (sign in listOf(-1.0, 1.0)) {
            val distance = ArmSystemConstants.DISTANCE_TOLERANCE.times(sign)
            val lateral = ArmSystemConstants.LATERAL_TOLERANCE.times(sign)
            val heading = ArmSystemConstants.HEADING_TOLERANCE.times(sign)

            assertTrue(ChassisAlignment(distance * 0.9, lateral * 0.9, heading * 0.9).isAligned)
            assertFalse(ALIGNED_CHASSIS.copy(distanceError = distance * 1.1).isAligned)
            assertFalse(ALIGNED_CHASSIS.copy(lateralError = lateral * 1.1).isAligned)
            assertFalse(ALIGNED_CHASSIS.copy(headingError = heading * 1.1).isAligned)
        }
        assertFalse(ALIGNED_CHASSIS.copy(headingError = Double.NaN.degrees).isAligned)
    }

    @Test
    fun `it is not safe if the target is too far for the elevator`() {
        val solution = ArmSystem.solve(ArmTestPosition.MIDDLE.target, Translation2d(4.0, -0.5), ArmPoseSource.VISION, ALIGNED_CHASSIS)

        assertFalse(solution.isReachable)
        assertFalse(solution.isSafeToMove)
    }

    @Test
    fun `it is not safe if a reachable solution breaks a rule between mechanisms`() {
        // Takes the wrist beyond the first rule, but keeps every mechanism inside its own limits
        val rule = ArmSystemConstants.COLLISION_RULES.first()
        val lowPivot = 35.0
        val solution = ArmTestPosition.LOW.solve().copy(
            pivotAngle = lowPivot.degrees, elevatorDisplacement = 0.0.meters, wristAngle = (-75.0 + lowPivot + 90.0).degrees)

        assertTrue(solution.isReachable)
        assertEquals(listOf(rule), solution.brokenRules)
        assertFalse(solution.isSafeToMove)

        // The same wrist angle is safe with a high pivot
        assertTrue(solution.copy(pivotAngle = 60.0.degrees, wristAngle = (-75.0 + 60.0 + 90.0).degrees).isSafeToMove)
    }

    //
    // VISION FIRST, ODOMETRY AS FALLBACK
    //

    /** A camera with the values that each test needs */
    private class FakeCamera(var tagId: Int, var distance: Double, var botPose: Pose3d) : VisionIO {
        var isConnected = true

        override fun updateInputs(inputs: VisionIO.VisionIOInputs) {
            inputs.connected = isConnected
            inputs.latestTargetObservation = VisionIO.TargetObservation(Rotation2d(), Rotation2d(), distance, tagId, botPose)
        }
    }

    @Test
    fun `it uses vision first and odometry when the tag is not available`() {
        assertTrue(HAL.initialize(500, 0))
        val tag = VisionConstants.aprilTagLayout.tags.first()
        val target = ArmTestPosition.MIDDLE.target.copy(tagId = tag.ID)

        // They disagree on purpose, to know which one was used
        val visionX = 1.2
        val odometryX = 1.0
        val visibleTag = Pose3d(0.0, tag.pose.z, visionX, Rotation3d()) // Limelight's axes: X right, Y down, Z out
        val robotPose = tag.pose.toPose2d().transformBy(Transform2d(odometryX, 0.0, Rotation2d.k180deg))

        val camera = FakeCamera(tag.ID, visionX, visibleTag)
        val vision = Vision({ _, _, _ -> }, camera)
        val armSystem = ArmSystem(vision, Supplier<Pose2d> { robotPose }, Supplier { ALIGNED_CHASSIS })

        fun assertSource(source: ArmPoseSource, x: Double, reason: String) {
            vision.periodic()
            val solution = armSystem.solve(target)!!
            val expected = ArmSystem.solve(target, Translation2d(x, -tag.pose.z), source, ALIGNED_CHASSIS)

            assertEquals(source, solution.source, reason)
            assertEquals(expected.pivotAngle.degrees, solution.pivotAngle.degrees, delta, reason)
            assertEquals(expected.elevatorDisplacement.meters, solution.elevatorDisplacement.meters, delta, reason)
        }

        assertSource(ArmPoseSource.VISION, visionX, "The tag is visible")

        camera.tagId = tag.ID + 1
        assertSource(ArmPoseSource.ODOMETRY, odometryX, "Another tag is visible")
        camera.tagId = tag.ID

        camera.distance = ArmSystemConstants.MAXIMUM_VISION_DISTANCE.meters + 0.1
        assertSource(ArmPoseSource.ODOMETRY, odometryX, "The tag is too far")
        camera.distance = visionX

        camera.isConnected = false
        assertSource(ArmPoseSource.ODOMETRY, odometryX, "The camera is disconnected")
        camera.isConnected = true

        camera.botPose = Pose3d()
        assertSource(ArmPoseSource.ODOMETRY, odometryX, "The camera has no 3D position")
        camera.botPose = visibleTag

        assertSource(ArmPoseSource.VISION, visionX, "The tag is visible again")
        assertNull(armSystem.solve(target.copy(tagId = 999)), "The tag does not exist")
    }

    @Test
    fun `the game piece stays at the target while the real robot pose changes`() {
        assertTrue(HAL.initialize(500, 0))

        // With several tags, which are in different places and heights of the field, and point in different directions
        for (tag in VisionConstants.aprilTagLayout.tags) {
            val idealDistance = 0.8
            var distance = 0.0
            fun getRobotPose() = tag.pose.toPose2d().transformBy(Transform2d(distance, 0.0, Rotation2d.k180deg))

            val camera = FakeCamera(tag.ID, 0.0, Pose3d())
            val vision = Vision({ _, _, _ -> }, camera)
            val armSystem = ArmSystem(vision, { getRobotPose() },
                { ALIGNED_CHASSIS.copy(distanceError = (distance - idealDistance).meters) })

            // 1 m above the floor, and 10 cm in front of the tag
            val target = ArmTarget(tag.ID, Translation2d(0.1, 1.0 - tag.pose.z), 35.0.degrees)
            val pivotAngles = mutableListOf<Double>()

            for (centimeters in 115 downTo 80) {
                distance = centimeters / 100.0
                camera.distance = distance
                camera.botPose = Pose3d(0.0, tag.pose.z, distance, Rotation3d())
                camera.isConnected = centimeters > 95 // The tag is lost in the middle of the approach
                vision.periodic()

                val solution = armSystem.solve(target, ArmSystemConstants.WRIST_OFFSET)!!
                val endpoint = forwardKinematics(solution.position, Translation2d(distance, -tag.pose.z))

                assertEquals(if (centimeters > 95) ArmPoseSource.VISION else ArmPoseSource.ODOMETRY, solution.source)
                assertTrue(solution.isSafeToMove, "Tag ${tag.ID} at $distance m: $solution")
                assertEquals(0.0, target.tagToEndpoint.getDistance(endpoint), 1e-6, "Tag ${tag.ID} at $distance m")
                pivotAngles += solution.pivotAngle.degrees
            }
            assertEquals(pivotAngles.sorted(), pivotAngles, "The pivot must go up on every step")
        }
    }
}
