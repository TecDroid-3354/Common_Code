package frc.tecdroid3354.utils.simulation

import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.math.geometry.Translation3d
import edu.wpi.first.math.util.Units
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.wpilibj.util.Color8Bit
import frc.tecdroid3354.utils.meters
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d
import kotlin.math.atan2
import kotlin.math.min

/**
 * Draws a vector as an arrow inside a [LoggedMechanism2d], which AdvantageScope shows in its "Mechanism" tab. That tab can only draw
 * lines, so the head of the arrow is made of two short ones.
 *
 * Each arrow has its own origin, and its angle is measured from the horizontal of the canvas. Therefore, moving an arrow does not
 * move the others, unlike the ligaments of a normal mechanism.
 *
 * To draw a vector on the field instead, seen from above, use [getFieldArrow].
 *
 * @param canvas Where to draw it. It must be logged by whoever created it.
 * @param name Must be unique inside [canvas].
 * @param hasHead False to draw a simple line, such as a part of the field.
 */
class VectorArrow(canvas: LoggedMechanism2d, name: String, color: Color8Bit, private val lineWidth: Double, hasHead: Boolean = true) {
    private val origin: LoggedMechanismRoot2d = canvas.getRoot(name, 0.0, 0.0)
    private val shaft: LoggedMechanismLigament2d =
        origin.append(LoggedMechanismLigament2d("Shaft", 0.0, 0.0, lineWidth, color))

    // Both start at the tip and go backwards. Their angle is relative to the shaft, so it never changes
    private val head: List<LoggedMechanismLigament2d> = if (!hasHead) emptyList() else listOf(
        shaft.append(LoggedMechanismLigament2d("Head 1", 0.0, 180.0 - HEAD_ANGLE_DEGREES, lineWidth, color)),
        shaft.append(LoggedMechanismLigament2d("Head 2", 0.0, 180.0 + HEAD_ANGLE_DEGREES, lineWidth, color)),
    )

    /**
     * Moves the arrow, and shows it if it was hidden.
     *
     * @param start Where the vector begins, in meters, from the bottom left corner of the canvas.
     * @param vector From [start] to the tip of the arrow, in meters.
     */
    fun update(start: Translation2d, vector: Translation2d) {
        origin.setPosition(start.x, start.y)
        shaft.setLength(vector.norm)
        shaft.setAngle(Units.radiansToDegrees(atan2(vector.y, vector.x)))
        head.forEach { it.setLength(getHeadLength(vector, HEAD_LENGTH_METERS)) }
        setLineWidth(lineWidth)
    }

    /** Hides the arrow until the next [update] */
    fun hide() {
        setLineWidth(0.0)
    }

    private fun setLineWidth(width: Double) {
        shaft.setLineWeight(width)
        head.forEach { it.setLineWeight(width) }
    }

    companion object {
        private const val HEAD_ANGLE_DEGREES: Double = 25.0
        private const val HEAD_LENGTH_METERS: Double = 0.08
        private const val FIELD_HEAD_LENGTH_METERS: Double = 0.3 // Larger, because the field is much larger than a canvas
        private const val MAXIMUM_HEAD_PROPORTION: Double = 0.4  // So that the head of a short vector is not larger than its shaft

        private fun getHeadLength(vector: Translation2d, maximumMeters: Double): Double =
            min(maximumMeters, vector.norm * MAXIMUM_HEAD_PROPORTION)

        /**
         * The same arrow, but for the field. Log the result and add it to a 2D or 3D field of AdvantageScope as a **"Trajectory"**, which
         * connects the points in order. With other types, such as "Vision Target", the head is not drawn correctly.
         *
         * @param start Where the vector begins, in field coordinates.
         * @param vector From [start] to the tip of the arrow, in meters. To draw a velocity, 1 m/s is 1 meter.
         * @param height From the floor, only visible in the 3D field.
         * @return The start, the tip, one side of the head, the tip again and the other side.
         */
        @JvmStatic
        fun getFieldArrow(start: Translation2d, vector: Translation2d, height: Distance): Array<Translation3d> {
            val tip = start + vector
            val backwards = if (vector.norm > 0.0) vector.unaryMinus() / vector.norm else Translation2d.kZero
            val (firstSide, secondSide) = listOf(-HEAD_ANGLE_DEGREES, HEAD_ANGLE_DEGREES).map {
                tip + backwards.rotateBy(Rotation2d.fromDegrees(it)) * getHeadLength(vector, FIELD_HEAD_LENGTH_METERS)
            }

            return arrayOf(start, tip, firstSide, tip, secondSide).map { Translation3d(it.x, it.y, height.meters) }.toTypedArray()
        }
    }
}
