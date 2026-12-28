package org.firstinspires.ftc.teamcode.subsystems

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.PIDFCoefficients
import org.firstinspires.ftc.teamcode.config.Config

/**
 * Two independently controlled velocity-mode shooter motors.
 * FTC's DcMotorEx velocity loop applies the configured PIDF coefficients while
 * setVelocity() supplies the requested encoder ticks per second.
 */
class Shooters(hmap: HardwareMap) {
    private val shooter1: DcMotorEx = hmap.get(DcMotorEx::class.java, Config.SHOOTER_1)
    private val shooter2: DcMotorEx = hmap.get(DcMotorEx::class.java, Config.SHOOTER_2)

    private var shooter1TargetRPM: Double = 0.0
    private var shooter2TargetRPM: Double = 0.0

    var smallPIDFOriginal: PIDFCoefficients
        private set
    var largePIDFOriginal: PIDFCoefficients
        private set

    var smallPIDFNew: PIDFCoefficients
        private set
    var largePIDFNew: PIDFCoefficients
        private set

    var smallP: Double = Config.SHOOTER_1_P
        set(value) { field = value; updateShooter1PIDF() }
    var smallI: Double = Config.SHOOTER_1_I
        set(value) { field = value; updateShooter1PIDF() }
    var smallD: Double = Config.SHOOTER_1_D
        set(value) { field = value; updateShooter1PIDF() }
    var smallF: Double = Config.SHOOTER_1_F
        set(value) { field = value; updateShooter1PIDF() }

    var largeP: Double = Config.SHOOTER_2_P
        set(value) { field = value; updateShooter2PIDF() }
    var largeI: Double = Config.SHOOTER_2_I
        set(value) { field = value; updateShooter2PIDF() }
    var largeD: Double = Config.SHOOTER_2_D
        set(value) { field = value; updateShooter2PIDF() }
    var largeF: Double = Config.SHOOTER_2_F
        set(value) { field = value; updateShooter2PIDF() }

    init {
        configureMotor(shooter1, Config.SHOOTER_1_DIRECTION)
        configureMotor(shooter2, Config.SHOOTER_2_DIRECTION)

        smallPIDFOriginal = shooter1.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER)
        largePIDFOriginal = shooter2.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER)

        smallPIDFNew = makeShooter1PIDF()
        largePIDFNew = makeShooter2PIDF()
        shooter1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, smallPIDFNew)
        shooter2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, largePIDFNew)
        shooter1.velocity = 0.0
        shooter2.velocity = 0.0
    }

    private fun configureMotor(motor: DcMotorEx, direction: DcMotorSimple.Direction) {
        motor.direction = direction
        motor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
        motor.mode = DcMotor.RunMode.RUN_USING_ENCODER
    }

    companion object {
        @JvmStatic
        fun rpmToTicks(rpm: Double): Double {
            return rpm * Config.SHOOTER_ENCODER_TICKS_PER_REV / 60.0
        }

        @JvmStatic
        fun ticksToRPM(ticksPerSecond: Double): Double {
            return ticksPerSecond * 60.0 / Config.SHOOTER_ENCODER_TICKS_PER_REV
        }
    }

    /** Set independent RPM targets for the lower and upper shooter motors. */
    @JvmOverloads
    fun shootBoth(
        shooter1RPM: Double = Config.SHOOTER_1_RPM,
        shooter2RPM: Double = Config.SHOOTER_2_RPM
    ) {
        shooter1TargetRPM = shooter1RPM.coerceAtLeast(0.0)
        shooter2TargetRPM = shooter2RPM.coerceAtLeast(0.0)
        shooter1.velocity = rpmToTicks(shooter1TargetRPM)
        shooter2.velocity = rpmToTicks(shooter2TargetRPM)
    }

    /** Compatibility method: run both motors using the configured paired targets. */
    @JvmOverloads
    fun shootSmall(targetRPM: Double = Config.SHOOTER_1_RPM) {
        shootBoth(targetRPM, Config.SHOOTER_2_RPM)
    }

    /** Compatibility method: set only the upper shooter target. */
    @JvmOverloads
    fun shootLarge(targetRPM: Double = Config.SHOOTER_2_RPM) {
        shooter2TargetRPM = targetRPM.coerceAtLeast(0.0)
        shooter2.velocity = rpmToTicks(shooter2TargetRPM)
    }

    fun stopBoth() {
        shooter1TargetRPM = 0.0
        shooter2TargetRPM = 0.0
        shooter1.velocity = 0.0
        shooter2.velocity = 0.0
    }

    // Legacy stop methods are retained for existing autonomous source files.
    fun stopSmall() = stopBoth()
    fun stopLarge() {
        shooter2TargetRPM = 0.0
        shooter2.velocity = 0.0
    }

    fun getSmallRPM(): Double = ticksToRPM(shooter1.velocity)
    fun getLargeRPM(): Double = ticksToRPM(shooter2.velocity)
    fun getShooter1RPM(): Double = getSmallRPM()
    fun getShooter2RPM(): Double = getLargeRPM()

    fun getShooter1TargetRPM(): Double = shooter1TargetRPM
    fun getShooter2TargetRPM(): Double = shooter2TargetRPM

    fun setShooter1PIDF(p: Double, i: Double, d: Double, f: Double) {
        smallP = p
        smallI = i
        smallD = d
        smallF = f
    }

    fun setShooter2PIDF(p: Double, i: Double, d: Double, f: Double) {
        largeP = p
        largeI = i
        largeD = d
        largeF = f
    }

    private fun makeShooter1PIDF() = PIDFCoefficients(smallP, smallI, smallD, smallF)
    private fun makeShooter2PIDF() = PIDFCoefficients(largeP, largeI, largeD, largeF)

    private fun updateShooter1PIDF() {
        smallPIDFNew = makeShooter1PIDF()
        shooter1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, smallPIDFNew)
    }

    private fun updateShooter2PIDF() {
        largePIDFNew = makeShooter2PIDF()
        shooter2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, largePIDFNew)
    }
}
