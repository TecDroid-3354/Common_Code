package frc.tecdroid3354.utils.safety

import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.AngularVelocity
import edu.wpi.first.units.measure.Current
import edu.wpi.first.units.measure.Time
import edu.wpi.first.units.measure.Voltage
import frc.tecdroid3354.utils.amps
import frc.tecdroid3354.utils.rotations
import frc.tecdroid3354.utils.rotationsPerSecond
import frc.tecdroid3354.utils.seconds
import frc.tecdroid3354.utils.volts

/** Only stores the direction at which the motor moves for homing. This follows your inverted configuration. */
enum class HomingDirection(val sign: Double) {
    FORWARD(1.0),
    BACKWARD(-1.0),
}

/** Stores the configuration to home a motor.
 * @param homingVoltage The voltage magnitude applied to the motor when homing.
 * @param homingDirection The direction at which [homingVoltage] will be requested.
 * @param homedMotorPosition Measure this in subsystem units and convert it to motor units with the motor wrapper.
 * @param stallCurrent The torque current at which the motor is considered at stall. At this position, it's homed.
 * @param stallVelocity The max velocity magnitude of the motor when stalled (homed).
 * @param debounceTime Time for the motor to meet configuration before being considered homed.
 */
data class HomingConfig(
    val homingVoltage: Voltage = 2.0.volts,
    val homingDirection: HomingDirection = HomingDirection.FORWARD,
    val homedMotorPosition: Angle = 0.0.rotations,
    val stallCurrent: Current = 20.0.amps,
    val stallVelocity: AngularVelocity = 0.5.rotationsPerSecond,
    val debounceTime: Time = 0.15.seconds
)

/** Stores the configuration to detect a motor stall.
 * @param enabled If stall checks should be performed on the motor.
 * @param stallCurrent The torque current at which the motor is considered at stall.
 * @param stallVelocity The max velocity magnitude of the motor when stalled.
 * @param debounceTime Time for the motor to meet configuration before being considered stall.
 */
data class StallConfig(
    val enabled: Boolean = false,
    val stallCurrent: Current = 30.0.amps,
    val stallVelocity: AngularVelocity = 0.5.rotationsPerSecond,
    val debounceTime: Time = 0.2.seconds
)