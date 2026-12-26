package frc.tecdroid3354.utils.devices

import com.ctre.phoenix6.CANBus
import com.ctre.phoenix6.configs.CurrentLimitsConfigs
import com.ctre.phoenix6.configs.MotionMagicConfigs
import com.ctre.phoenix6.configs.MotorOutputConfigs
import com.ctre.phoenix6.configs.Slot0Configs
import com.ctre.phoenix6.configs.Slot1Configs
import com.ctre.phoenix6.configs.Slot2Configs
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.hardware.TalonFX
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.NeutralModeValue
import edu.wpi.first.math.MathUtil
import edu.wpi.first.units.measure.Current
import frc.tecdroid3354.utils.Sprocket
import frc.tecdroid3354.utils.amps
import frc.tecdroid3354.utils.controlProfiles.AngularMotionTargets
import frc.tecdroid3354.utils.controlProfiles.ControlGains
import frc.tecdroid3354.utils.controlProfiles.LinearMotionTargets
import frc.tecdroid3354.utils.mechanical.Reduction

/**
 * Class meant to provide an easier, more concise way to configure [TalonFX] motor controllers within the project.
 * Please be aware of the default config written in this file, as that is the configuration that would be applied
 * for any missing user-provided configuration when creating a [TalonFX].
 */
object KrakenMotors {
    private val defaultConfig = TalonFXConfiguration()

    /**
     * Called after the primary constructor. Used to initialize the default config for all [TalonFX] motor controllers.
     */
    init {
        with(defaultConfig) {
            MotorOutput
                .withNeutralMode(NeutralModeValue.Brake)
                .withInverted(InvertedValue.CounterClockwise_Positive)
            CurrentLimits
                .withSupplyCurrentLimitEnable(true)
                .withSupplyCurrentLimit(40.0.amps)
                .withStatorCurrentLimitEnable(true)
                .withStatorCurrentLimit(120.0.amps)
        }
    }

    /**
     * Creates a [TalonFX] with project default, not Talon's, configuration, this means:
     * [NeutralModeValue] = Brake.
     * [InvertedValue] = CounterClockwise Positive.
     * [CurrentLimitsConfigs] = Supply current limit enabled with 40 amps, stator current limit disabled.
     * @param id The ID for the motor controller.
     * @param canBus The canBus that the motor is in.
     * @return A [TalonFX] motor controller with the configuration described above. Sticky faults are cleared.
     */
    fun createDefaultTalon(id: Int, canBus: CANBus): TalonFX {
        val talon = TalonFX(id, canBus)
        talon.clearStickyFaults()
        talon.configurator.apply(defaultConfig)
        return talon
    }

    /**
     * Creates a custom [TalonFXConfiguration]. Note that you can leave [null] for any configuration, causing
     * it to stay with the project's default config in said configuration, if applicable.
     * To avoid confusion, please use named arguments.
     * @param motorOutputs The desired [MotorOutputConfigs]. Please use [configureMotorOutputs].
     * @param currentLimits The desired [CurrentLimitsConfigs]. Please use [configureCurrentLimits].
     * @param slot0 The desired [Slot0Configs]. Please use [configureSlot0].
     * @param motionMagic The desired [MotionMagicConfigs]. Please use [configureAngularMotionMagic] or [configureLinearMotionMagic]
     * @return A [TalonFXConfiguration] with the desired configurations.
     */
    fun createTalonFXConfiguration(motorOutputs: MotorOutputConfigs? = null, currentLimits: CurrentLimitsConfigs? = null,
                                   slot0: Slot0Configs? = null, slot1: Slot1Configs? = null, slot2: Slot2Configs? = null,
                                   motionMagic: MotionMagicConfigs? = null)
            : TalonFXConfiguration {
        val talonConfig = TalonFXConfiguration()

        if (motorOutputs != null) {
            talonConfig.MotorOutput = motorOutputs
        } else { talonConfig.MotorOutput = defaultConfig.MotorOutput }

        if (currentLimits != null) {
            talonConfig.CurrentLimits = currentLimits
        } else { talonConfig.CurrentLimits = defaultConfig.CurrentLimits }

        if (slot0 != null) {
            talonConfig.Slot0 = slot0
        } else { talonConfig.Slot0 = defaultConfig.Slot0 }

        if (slot1 != null) {
            talonConfig.Slot1 = slot1
        } else { talonConfig.Slot1 = defaultConfig.Slot1 }

        if (slot2 != null) {
            talonConfig.Slot2 = slot2
        } else { talonConfig.Slot2 = defaultConfig.Slot2 }

        if (motionMagic != null) {
            talonConfig.MotionMagic = motionMagic
        } else { talonConfig.MotionMagic = defaultConfig.MotionMagic }

        return talonConfig
    }

    /**
     * Takes the desired motor outputs of a [TalonFXConfiguration] and returns a [MotorOutputConfigs] with said
     * configurations.
     * @param neutralModeValue The desired [NeutralModeValue], either Brake or Coast.
     * @param invertedValue The desired [InvertedValue], either CounterClockwise_Positive or Clockwise_Positive.
     * @param peakForwardDutyCycle (optional) The maximum duty cycle output for the motors. Keep this value positive, it is automatically
     *          changed to negative for peak reverse duty cycle. Values for this parameter are [0.0, 1.0].
     * @return A [MotorOutputConfigs] with the desired [NeutralModeValue] and [InvertedValue].
     */
    fun configureMotorOutputs(neutralModeValue: NeutralModeValue, invertedValue: InvertedValue,
                              peakForwardDutyCycle: Double = 1.0): MotorOutputConfigs {
        return MotorOutputConfigs()
            .withNeutralMode(neutralModeValue)
            .withInverted(invertedValue)
            .withPeakForwardDutyCycle(MathUtil.clamp(peakForwardDutyCycle, 0.0, 1.0))
            .withPeakReverseDutyCycle(MathUtil.clamp(peakForwardDutyCycle.unaryMinus(), -1.0, 0.0))
    }

    /**
     * Takes the desired current limits and returns a [CurrentLimitsConfigs] with said configurations.
     * Both Supply and Stator limits are enabled and must be configured.
     * @param supplyCurrentLimit The desired supply current limit.
     * @param statorCurrentLimit The desired stator current limit.
     * @return A [CurrentLimitsConfigs] with the desired supply and stator current limits.
     */
    fun configureCurrentLimits(supplyCurrentLimit: Current, statorCurrentLimit: Current): CurrentLimitsConfigs {
        return CurrentLimitsConfigs()
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLimit(supplyCurrentLimit)
            .withStatorCurrentLimitEnable(true)
            .withStatorCurrentLimit(statorCurrentLimit)
    }

    /**
     * Takes the desired [ControlGains] and returns a [Slot0Configs] with said configurations.
     * @param controlGains The desired [ControlGains].
     * @return A [Slot0Configs] with the applied [ControlGains].
     */
    fun configureSlot0(controlGains: ControlGains): Slot0Configs {
        return Slot0Configs()
            .withKP(controlGains.p)
            .withKI(controlGains.i)
            .withKD(controlGains.d)
            .withKS(controlGains.s)
            .withKV(controlGains.v)
            .withKA(controlGains.a)
            .withKG(controlGains.g)
    }

    /**
     * Takes the desired [ControlGains] and returns a [Slot1Configs] with said configurations.
     * @param controlGains The desired [ControlGains].
     * @return A [Slot1Configs] with the applied [ControlGains].
     */
    fun configureSlot1(controlGains: ControlGains): Slot1Configs {
        return Slot1Configs()
            .withKP(controlGains.p)
            .withKI(controlGains.i)
            .withKD(controlGains.d)
            .withKS(controlGains.s)
            .withKV(controlGains.v)
            .withKA(controlGains.a)
            .withKG(controlGains.g)
    }

    /**
     * Takes the desired [ControlGains] and returns a [Slot2Configs] with said configurations.
     * @param controlGains The desired [ControlGains].
     * @return A [Slot2Configs] with the applied [ControlGains].
     */
    fun configureSlot2(controlGains: ControlGains): Slot2Configs {
        return Slot2Configs()
            .withKP(controlGains.p)
            .withKI(controlGains.i)
            .withKD(controlGains.d)
            .withKS(controlGains.s)
            .withKV(controlGains.v)
            .withKA(controlGains.a)
            .withKG(controlGains.g)

    }

    /**
     * Takes the desired cruise velocity, acceleration and jerk of the subsystem, then corrects for the reduction.
     * @param angularMotionTargets [AngularMotionTargets] containing the desired configuration.
     * @param reduction The subsystem's [Reduction].
     * @return A [MotionMagicConfigs] with the applied configuration.
     */
    fun configureAngularMotionMagic(angularMotionTargets: AngularMotionTargets,
                                    reduction: Reduction): MotionMagicConfigs {
        return MotionMagicConfigs()
                .withMotionMagicCruiseVelocity(reduction.unapply(angularMotionTargets.cruiseVelocity))
                .withMotionMagicAcceleration(reduction.unapply(angularMotionTargets.acceleration))
                .withMotionMagicJerk(reduction.unapply(angularMotionTargets.jerk))
    }

    /**
     * Takes the desired cruise velocity, acceleration and jerk of the subsystem, then transforms lineal to rotational
     * targets with the [Sprocket] and corrects for the reduction.
     * @param linearMotionTargets [LinearMotionTargets] containing the desired configuration.
     * @param reduction The subsystem's [Reduction].
     * @param sprocket The subsystem's [Sprocket] to convert from linear to rotational targets.
     * @return A [MotionMagicConfigs] with the applied configuration.
     */
    fun configureLinearMotionMagic(linearMotionTargets: LinearMotionTargets,
                                   reduction: Reduction, sprocket: Sprocket): MotionMagicConfigs {
        return MotionMagicConfigs()
                .withMotionMagicCruiseVelocity(reduction.unapply(linearMotionTargets.angularVelocity(sprocket)))
                .withMotionMagicAcceleration(reduction.unapply(linearMotionTargets.angularAcceleration(sprocket)))
                .withMotionMagicJerk(reduction.unapply(linearMotionTargets.angularJerk(sprocket)))
    }
}
