package frc.tecdroid3354.utils.simulation

import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.math.geometry.Translation3d
import edu.wpi.first.wpilibj.util.Color8Bit
import frc.tecdroid3354.utils.meters
import org.junit.jupiter.api.Assertions.assertEquals
import org.junit.jupiter.api.Assertions.assertTrue
import org.junit.jupiter.api.Test
import org.littletonrobotics.junction.LogTable
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d

/** Reads the logged values and follows them in the same way as AdvantageScope, to check where each line is drawn */
internal class VectorArrowTest {
    private val delta = 1e-9
    private val canvas = LoggedMechanism2d(3.0, 3.0)

    private fun log(): LogTable = LogTable(0).also { canvas.logOutput(it) }.getSubtable("Arrow")

    private fun LogTable.start() = Translation2d(get("x", Double.NaN), get("y", Double.NaN))

    /** Where a line ends. The angle of each line is added to the angle of the previous one */
    private fun LogTable.end(start: Translation2d, parentDegrees: Double = 0.0) =
        start + Translation2d(get("length", Double.NaN), Rotation2d.fromDegrees(parentDegrees + get("angle", Double.NaN)))

    private fun assertSamePoint(expected: Translation2d, actual: Translation2d) =
        assertEquals(0.0, expected.getDistance(actual), delta) { "Expected $expected but was $actual" }

    @Test
    fun `the arrow goes from its start to its tip in every direction`() {
        val arrow = VectorArrow(canvas, "Arrow", Color8Bit(255, 0, 0), 4.0)
        val start = Translation2d(1.5, 1.0)

        for (degrees in -180..180 step 15) {
            val vector = Translation2d(0.7, Rotation2d.fromDegrees(degrees.toDouble()))
            arrow.update(start, vector)

            val table = log()
            assertSamePoint(start, table.start())
            assertSamePoint(start + vector, table.getSubtable("Shaft").end(table.start()))
        }
    }

    @Test
    fun `the head starts at the tip and goes backwards on both sides`() {
        val vector = Translation2d(-0.4, 0.9)
        VectorArrow(canvas, "Arrow", Color8Bit(255, 0, 0), 4.0).update(Translation2d.kZero, vector)

        val shaft = log().getSubtable("Shaft")
        val sides = listOf("Head 1", "Head 2").map { shaft.getSubtable(it).end(vector, shaft.get("angle", Double.NaN)) - vector }

        assertTrue(sides.all { it.norm > 0.0 && it.dot(vector) < 0.0 })
        assertEquals(0.0, sides[0].cross(vector) + sides[1].cross(vector), delta)
    }

    @Test
    fun `a hidden arrow has no width until it is updated`() {
        val arrow = VectorArrow(canvas, "Arrow", Color8Bit(255, 0, 0), 4.0)
        fun widths() = log().getSubtable("Shaft").let { shaft ->
            listOf(shaft, shaft.getSubtable("Head 1"), shaft.getSubtable("Head 2")).map { it.get("weight", Double.NaN) }
        }

        arrow.update(Translation2d.kZero, Translation2d(1.0, 1.0))
        assertEquals(listOf(4.0, 4.0, 4.0), widths())
        arrow.hide()
        assertEquals(listOf(0.0, 0.0, 0.0), widths())
        arrow.update(Translation2d.kZero, Translation2d(1.0, 1.0))
        assertEquals(listOf(4.0, 4.0, 4.0), widths())
    }

    @Test
    fun `a vector of zero does not fail`() {
        VectorArrow(canvas, "Arrow", Color8Bit(255, 0, 0), 4.0).update(Translation2d(1.0, 1.0), Translation2d.kZero)

        assertSamePoint(Translation2d(1.0, 1.0), log().let { it.getSubtable("Shaft").end(it.start()) })
    }

    //
    // FIELD ARROWS
    //

    @Test
    fun `a field arrow has the same shape as one in a canvas`() {
        val start = Translation2d(8.0, 4.0)
        val arrow = VectorArrow(canvas, "Arrow", Color8Bit(255, 0, 0), 4.0)

        for (degrees in -180..180 step 15) {
            // Short enough for the head to have the same proportion in both
            val vector = Translation2d(0.1, Rotation2d.fromDegrees(degrees.toDouble()))
            arrow.update(start, vector)

            val shaft = log().getSubtable("Shaft")
            val sides = listOf("Head 1", "Head 2").map { shaft.getSubtable(it).end(start + vector, shaft.get("angle", Double.NaN)) }
            val points = VectorArrow.getFieldArrow(start, vector, 0.5.meters)

            assertTrue(points.all { it.z == 0.5 })
            assertEquals(5, points.size)
            assertSamePoint(start, points[0].toTranslation2d())
            assertSamePoint(start + vector, points[1].toTranslation2d())
            assertSamePoint(start + vector, points[3].toTranslation2d())
            for (side in listOf(points[2], points[4])) {
                assertEquals(0.0, sides.minOf { it.getDistance(side.toTranslation2d()) }, delta)
            }
            assertTrue(points[2].getDistance(points[4]) > 0.01, "The two sides of the head must be different")
        }
    }

    @Test
    fun `a field arrow without velocity is only a point`() {
        val points = VectorArrow.getFieldArrow(Translation2d(1.0, 2.0), Translation2d.kZero, 0.5.meters)

        assertTrue(points.all { it == Translation3d(1.0, 2.0, 0.5) })
    }
}
