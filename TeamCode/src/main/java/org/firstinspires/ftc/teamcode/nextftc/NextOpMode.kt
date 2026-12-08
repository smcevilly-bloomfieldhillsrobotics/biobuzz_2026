package org.firstinspires.ftc.teamcode.nextftc

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.OpMode

/**
 * NextFTC Base OpMode (https://nextftc.dev/).
 * Manages background subsystems, event-driven gamepads, and command execution automatically.
 * Inherits from LinearOpMode instead of OpMode so that third-party tools like Panels or FTC Dashboard
 * natively detect it via reflection when scanning the package.
 */
abstract class NextOpMode : LinearOpMode() {

    companion object {
        private val registeredSubsystems = mutableListOf<NextSubsystem>()

        fun registerSubsystem(subsystem: NextSubsystem) {
            if (!registeredSubsystems.contains(subsystem)) {
                registeredSubsystems.add(subsystem)
            }
        }

        fun clearSubsystems() {
            registeredSubsystems.clear()
        }
    }

    protected lateinit var driver1: NextGamepad
    protected lateinit var driver2: NextGamepad

    private var activeCommand: NextCommand? = null

    override fun runOpMode() {
        clearSubsystems()
        driver1 = NextGamepad(gamepad1)
        driver2 = NextGamepad(gamepad2)

        val allHubs: List<LynxModule> = try {
            hardwareMap?.getAll(LynxModule::class.java)?.also { hubs ->
                hubs.forEach { it.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL }
            } ?: emptyList()
        } catch (_: Throwable) {
            emptyList()
        }

        onInit()

        // Loop while INIT
        while (opModeInInit()) {
            allHubs.forEach { it.clearBulkCache() }
            driver1.update()
            driver2.update()
            onInitLoop()
            sleep(20)
        }

        if (isStopRequested) return

        // Reset runtime at PLAY start so `runtime` measures elapsed match/play time,
        // not time spent waiting in INIT.
        resetRuntime()

        // Started
        allHubs.forEach { it.clearBulkCache() }
        activeCommand = onStartCommand()
        activeCommand?.start()

        try {
            // Loop while PLAYING (high-rate unthrottled loop with 1 bulk-read per cycle)
            while (opModeIsActive()) {
                allHubs.forEach { it.clearBulkCache() }
                driver1.update()
                driver2.update()
                onPreCommandLoop()

                // Tick active commands
                activeCommand?.let { cmd ->
                    cmd.execute()
                    if (cmd.isFinished()) {
                        cmd.end(false)
                        activeCommand = null
                    }
                }

                // Tick all registered subsystems
                registeredSubsystems.forEach { it.periodic() }

                onLoop()
            }
        } finally {
            // Stopped (guaranteed execution even on DS stop / auto timer expiration)
            activeCommand?.end(true)
            registeredSubsystems.forEach { it.stop() }
            try {
                onStop()
            } catch (_: Throwable) {}
            clearSubsystems()
        }
    }

    /**
     * Schedules a command to run asynchronously during TeleOp or Auto.
     * Cancels any previously running command.
     */
    fun scheduleCommand(command: NextCommand) {
        activeCommand?.end(true)
        activeCommand = command
        activeCommand?.start()
    }

    /**
     * Cancels any currently executing command.
     */
    fun cancelActiveCommand() {
        activeCommand?.end(true)
        activeCommand = null
    }

    /**
     * Returns true if an automated command is currently executing.
     */
    val isCommandActive: Boolean
        get() = activeCommand != null

    open fun onInit() {}
    open fun onInitLoop() {}
    open fun onStartCommand(): NextCommand? = null
    open fun onPreCommandLoop() {}
    open fun onLoop() {}
    open fun onStop() {}
}
