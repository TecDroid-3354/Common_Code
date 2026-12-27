package frc.tecdroid3354.commands

import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.math.kinematics.ChassisSpeeds
import frc.tecdroid3354.utils.metersPerSecond
import org.junit.jupiter.api.Assertions.assertEquals
import org.junit.jupiter.api.Test

/** Tests the velocities towards and around a target, which also draw their arrows */
internal class DriveCommandsTest {
    private val robot = Pose2d(3.0, 3.0, Rotation2d.fromDegrees(40.0)) // The heading must not matter
    private val target = Translation2d(5.0, 3.0)                       // In front of the robot, along the X axis of the field

    private fun getRadial(vx: Double, vy: Double) =
        DriveCommands.getRobotRadialVelocity(ChassisSpeeds(vx, vy, 0.0), robot, target, "Test").metersPerSecond

    private fun getTangential(vx: Double, vy: Double) =
        DriveCommands.getRobotTangentialVelocity(ChassisSpeeds(vx, vy, 0.0), robot, target, "Test").metersPerSecond

    @Test
    fun `the radial velocity is positive towards the target`() {
        assertEquals(2.0, getRadial(2.0, 1.0), 1e-9)
        assertEquals(-2.0, getRadial(-2.0, 1.0), 1e-9)
    }

    @Test
    fun `the tangential velocity is the part that does not approach the target`() {
        assertEquals(1.0, getTangential(2.0, 1.0), 1e-9)
        assertEquals(-1.0, getTangential(2.0, -1.0), 1e-9)
    }

    @Test
    fun `both are zero over the target`() {
        val overTarget = Pose2d(target, Rotation2d())
        val speeds = ChassisSpeeds(2.0, 1.0, 0.0)

        assertEquals(0.0, DriveCommands.getRobotRadialVelocity(speeds, overTarget, target, "Test").metersPerSecond, 1e-9)
        assertEquals(0.0, DriveCommands.getRobotTangentialVelocity(speeds, overTarget, target, "Test").metersPerSecond, 1e-9)
    }
}
