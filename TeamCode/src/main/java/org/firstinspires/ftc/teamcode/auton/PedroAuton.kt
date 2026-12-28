package org.firstinspires.ftc.teamcode.auton

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.*
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import org.firstinspires.ftc.teamcode.config.Config
import org.firstinspires.ftc.teamcode.utilities.SubsystemManager

/** Shared mechanism commands for Pedro autonomous routines. */
open class PedroAuton : LinearOpMode() {
    public lateinit var subsystemManager: SubsystemManager

    @JvmField
    public var runShooter: Command = instant(Runnable {
        subsystemManager.shooters.shootBoth(Config.SHOOTER_1_RPM, Config.SHOOTER_2_RPM)
    })

    @JvmField
    public var runShooterSlower: Command = instant(Runnable {
        subsystemManager.shooters.shootBoth(
            Config.SHOOTER_1_RPM - Config.SHOOTER_AUTON_RPM_DROP,
            Config.SHOOTER_2_RPM - Config.SHOOTER_AUTON_RPM_DROP
        )
    })

    @JvmField
    var runIntake: Command = instant(Runnable { subsystemManager.intake.intakeRun() })

    @JvmField
    var stopShooter: Command = instant(Runnable { subsystemManager.shooters.stopBoth() })

    @JvmField
    var stopIntake: Command = instant(Runnable { subsystemManager.intake.intakeStop() })

    @JvmField
    var flowerBarDown: Command = instant(Runnable { subsystemManager.flowerPlunger.lower() })

    @JvmField
    var flowerBarUp: Command = instant(Runnable { subsystemManager.flowerPlunger.raise() })

    @JvmField
    var revIntake: Command = instant(Runnable { subsystemManager.intake.intakeReversed() })

    override fun runOpMode() {
        subsystemManager = SubsystemManager(hardwareMap, telemetry)
    }
}
