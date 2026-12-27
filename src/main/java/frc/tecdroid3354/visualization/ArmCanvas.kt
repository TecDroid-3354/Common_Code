package frc.tecdroid3354.visualization

import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.wpilibj.util.Color8Bit
import frc.tecdroid3354.constants.ArmVisualization
import frc.tecdroid3354.utils.meters
import frc.tecdroid3354.utils.simulation.VectorArrow
import org.littletonrobotics.junction.Logger
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d

/**
 * The vertical plane of the arm, like the drawing of docs/INVERSE_KINEMATICS_3DOF.md: the tag to the left, and the robot to the right
 * facing it. To see it, drag its log key to a "Mechanism" tab of AdvantageScope.
 *
 * Every canvas has the same size and the tag in the same place, so several of them can be dragged to the same tab to compare them.
 *
 * All positions are measured from the point of the floor below the tag: X out of the tag, Y up. To draw something that moves with the
 * robot, add [robot] to its position.
 *
 * @param logKey Where it is logged. Two canvases must not use the same one.
 */
class ArmCanvas(private val logKey: String) {
    private val canvas = LoggedMechanism2d(
        ArmVisualization.CANVAS_WIDTH.meters, ArmVisualization.CANVAS_HEIGHT.meters, ArmVisualization.CANVAS_COLOR)
    private val shapes = mutableMapOf<String, VectorArrow>()

    /** Draws an arrow, or moves it if [name] already exists. The color and width cannot change after the first time. */
    fun drawVector(name: String, start: Translation2d, vector: Translation2d, color: Color8Bit,
                   lineWidth: Double = ArmVisualization.NORMAL_LINE) {
        shapes.getOrPut(name) { VectorArrow(canvas, name, color, lineWidth) }
            .update(ArmVisualization.TAG_ON_CANVAS + start, vector)
    }

    /** Draws connected lines that go through all the [points] */
    fun drawPath(name: String, points: List<Translation2d>, color: Color8Bit, lineWidth: Double = ArmVisualization.NORMAL_LINE) {
        points.zipWithNext().forEachIndexed { index, (start, end) ->
            shapes.getOrPut("$name $index") { VectorArrow(canvas, "$name $index", color, lineWidth, hasHead = false) }
                .update(ArmVisualization.TAG_ON_CANVAS + start, end - start)
        }
    }

    /** Hides everything until it is drawn again */
    fun hide() {
        shapes.values.forEach { it.hide() }
    }

    /** Call it after drawing or hiding, or AdvantageScope will not see the changes */
    fun log() {
        Logger.recordOutput(logKey, canvas)
    }

    companion object {
        /**
         * Where the center of the robot is drawn, at floor level. [frc.tecdroid3354.systems.ArmSystem] updates it with every solution.
         * Only for the drawings: nothing that moves the arm must read it.
         */
        var robot: Translation2d = Translation2d(1.0, 0.0)
            private set

        /** @param tagToRobot T1: X out of the tag, Y up. */
        fun moveRobot(tagToRobot: Translation2d) {
            robot = Translation2d(tagToRobot.x, 0.0)
        }
    }
}
