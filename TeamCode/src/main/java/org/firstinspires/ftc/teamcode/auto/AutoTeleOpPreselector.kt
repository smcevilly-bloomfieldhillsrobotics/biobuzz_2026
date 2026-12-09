package org.firstinspires.ftc.teamcode.auto

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import android.app.Activity
import com.qualcomm.robotcore.eventloop.opmode.AnnotatedOpModeManager
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar
import com.qualcomm.robotcore.robocol.Command
import com.qualcomm.robotcore.util.RobotLog
import org.firstinspires.ftc.robotcore.internal.collections.SimpleGson
import org.firstinspires.ftc.robotcore.internal.network.NetworkConnectionHandler
import org.firstinspires.ftc.robotcore.internal.network.RobotCoreCommandList
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMetaAndClass
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMetaAndInstance
import org.firstinspires.ftc.robotcore.internal.opmode.RegisteredOpModes
import org.firstinspires.ftc.robotcore.internal.system.AppUtil
import java.util.concurrent.atomic.AtomicLong

/**
 * Coordinates both FTC SDK 12.0 Autonomous-to-TeleOp metadata preselection (`OpModeMeta.autoTransition`)
 * AND Robot-Controller-driven post-Autonomous TeleOp initialization (`OpModeManagerImpl.initOpMode`)
 * for BIOBUZZ alliance TeleOp OpModes.
 *
 * Why both mechanisms are required:
 * 1. Driver Station `preselectTeleOp` (`OpModeMeta.autoTransition`) is only read by the Driver Station UI
 *    at the moment an Autonomous OpMode is tapped in the dropdown. It ignores `CMD_NOTIFY_OP_MODE_LIST`
 *    updates sent when changing `Alliance` during `INIT`, requires DS "OpMode Auto Queue" to be enabled,
 *    and never initializes TeleOp.
 * 2. [armTransitionOnStop] hooks [OpModeManagerImpl] once Autonomous `PLAY` begins. When Autonomous ends
 *    and transitions to `$Stop$Robot$`, the Robot Controller automatically initializes the matching
 *    alliance TeleOp (`BioBuzz Teleop - RED ALLIANCE` or `BioBuzz Teleop - BLUE ALLIANCE`) and sends
 *    `CMD_NOTIFY_INIT_OP_MODE` to the Driver Station, placing the DS directly on the right TeleOp with
 *    the `PLAY` button ready (while [BioBuzzBaseTeleop] keeps all motors and servos unpowered in `INIT`
 *    for full `G403` transition compliance).
 */
object AutoTeleOpPreselector {
    private const val TAG = "AutoTeleOpPreselector"

    const val COMPETITION_GROUP = "Competition"
    const val UNIVERSAL_AUTO_NAME = "Universal Configurable Auto"
    const val BLUE_AUTO_NAME = "Universal Auto - BLUE ALLIANCE"
    const val RED_AUTO_NAME = "Universal Auto - RED ALLIANCE"

    const val BLUE_TELEOP_NAME = "BioBuzz Teleop - BLUE ALLIANCE"
    const val RED_TELEOP_NAME = "BioBuzz Teleop - RED ALLIANCE"

    internal const val DEFAULT_SETTLE_DELAY_MS = 200L
    internal const val DEFAULT_WAIT_FOR_STOP_TIMEOUT_MS = 1_500L

    internal interface OpModeTransitionController {
        val activeOpModeName: String
        fun registerListener(listener: OpModeManagerNotifier.Notifications): OpMode?
        fun unregisterListener(listener: OpModeManagerNotifier.Notifications)
        fun initOpMode(opModeName: String, onlyInitIfDefaultIsRunning: Boolean)
    }

    private class SdkOpModeTransitionController(
        private val manager: OpModeManagerImpl
    ) : OpModeTransitionController {
        override val activeOpModeName: String
            get() = manager.activeOpModeName

        override fun registerListener(listener: OpModeManagerNotifier.Notifications): OpMode? =
            manager.registerListener(listener)

        override fun unregisterListener(listener: OpModeManagerNotifier.Notifications) {
            manager.unregisterListener(listener)
        }

        override fun initOpMode(opModeName: String, onlyInitIfDefaultIsRunning: Boolean) {
            manager.initOpMode(opModeName, onlyInitIfDefaultIsRunning)
        }
    }

    private val transitionGeneration = AtomicLong(0L)

    // Strong reference required because OpModeManagerImpl stores listeners in a WeakReferenceSet!
    @Volatile
    private var activeListener: OpModeManagerNotifier.Notifications? = null

    @Volatile
    private var activeController: OpModeTransitionController? = null

    @JvmStatic
    fun teleOpForAlliance(alliance: AllianceColor): String =
        if (alliance == AllianceColor.BLUE) BLUE_TELEOP_NAME else RED_TELEOP_NAME

    /**
     * Registers [UniversalAutoOpMode] at Robot Controller boot with `autoTransition` set to the
     * persisted alliance's TeleOp before the operator even selects an OpMode on the Driver Station.
     */
    @JvmStatic
    @OpModeRegistrar
    fun registerUniversalAutoWithSavedTransition(manager: AnnotatedOpModeManager) {
        val savedAlliance = try {
            AutoConfigManager.loadConfig().alliance
        } catch (_: Throwable) {
            AllianceColor.RED
        }
        val meta = OpModeMeta.Builder()
            .setFlavor(OpModeMeta.Flavor.AUTONOMOUS)
            .setName(UNIVERSAL_AUTO_NAME)
            .setGroup(COMPETITION_GROUP)
            .setTransitionTarget(teleOpForAlliance(savedAlliance))
            .build()
        manager.register(meta, UniversalAutoOpMode::class.java)
    }

    /**
     * Explicitly registers all active competition TeleOp, Alliance Auto, and Tuning OpModes so that
     * Android Gradle Plugin 9.0 multi-DEX bucketing (`classes10+.dex`) or incremental IDE deploys
     * can never omit TeleOp classes from Driver Station discovery (`AnnotatedOpModeClassFilter`
     * natively deduplicates by `Class` via `isKnown`).
     */
    @JvmStatic
    @OpModeRegistrar
    fun registerAllTeamTeleOpAndTuningOpModes(manager: AnnotatedOpModeManager) {
        val activeOpModeClasses: List<Class<out OpMode>> = listOf(
            BioBuzzRedTeleop::class.java,
            BioBuzzBlueTeleop::class.java,
            BioBuzzMecanumTeleop::class.java,
            BioBuzzSoloTeleop::class.java,
            UniversalRedAutoOpMode::class.java,
            UniversalBlueAutoOpMode::class.java,
            BioBuzzTeleopTuning::class.java,
            LauncherPIDFTuner::class.java,
            AutoAimPIDTuner::class.java,
            BioBuzzCalibrationTeleop::class.java,
            BioBuzzLauncherTeleop::class.java,
            MecanumWheelTestTeleop::class.java,
            PanelsToggleTeleop::class.java
        )
        for (opModeClass in activeOpModeClasses) {
            try {
                manager.register(opModeClass)
            } catch (_: Throwable) {
            }
        }
    }

    /**
     * Arms an automatic Robot-Controller transition from [autoOpMode] to the matching [alliance]
     * TeleOp (`INIT` state) as soon as [autoOpMode] stops.
     *
     * Call this from `onStartCommand()` (when `PLAY` is pressed), never from `onInit()`, so
     * cancelling an Autonomous OpMode during `INIT` does not trigger a TeleOp transition.
     */
    @JvmStatic
    fun armTransitionOnStop(autoOpMode: OpMode, alliance: AllianceColor): String {
        val targetTeleOp = teleOpForAlliance(alliance)
        syncPreselectedTeleOp(alliance = alliance)
        val manager = resolveOpModeManager(autoOpMode)
        if (manager != null) {
            armTransitionOnStopInternal(
                autoOpMode = autoOpMode,
                alliance = alliance,
                controller = SdkOpModeTransitionController(manager),
                settleDelayMs = DEFAULT_SETTLE_DELAY_MS,
                waitForStopTimeoutMs = DEFAULT_WAIT_FOR_STOP_TIMEOUT_MS,
                runAsync = true
            )
        }
        return targetTeleOp
    }

    @Synchronized
    internal fun armTransitionOnStopInternal(
        autoOpMode: OpMode,
        alliance: AllianceColor,
        controller: OpModeTransitionController,
        settleDelayMs: Long = DEFAULT_SETTLE_DELAY_MS,
        waitForStopTimeoutMs: Long = DEFAULT_WAIT_FOR_STOP_TIMEOUT_MS,
        runAsync: Boolean = true
    ): String {
        clearActiveListenerLocked()

        val generation = transitionGeneration.incrementAndGet()
        val targetTeleOp = teleOpForAlliance(alliance)

        val listener = object : OpModeManagerNotifier.Notifications {
            override fun onOpModePreInit(opMode: OpMode) {
                if (opMode !== autoOpMode && opMode.javaClass.simpleName != "DefaultOpMode") {
                    // Another user OpMode was explicitly initialized; disarm cleanly.
                    disarmGeneration(generation, this, controller)
                }
            }

            override fun onOpModePreStart(opMode: OpMode) = Unit

            override fun onOpModePostStop(opMode: OpMode) {
                if (opMode !== autoOpMode) return
                controller.unregisterListener(this)
                synchronized(this@AutoTeleOpPreselector) {
                    if (activeListener === this) {
                        activeListener = null
                        activeController = null
                    }
                }

                val transitionTask = Runnable {
                    executePostStopTransition(
                        generation = generation,
                        targetTeleOp = targetTeleOp,
                        controller = controller,
                        settleDelayMs = settleDelayMs,
                        waitForStopTimeoutMs = waitForStopTimeoutMs
                    )
                }

                if (runAsync) {
                    Thread(transitionTask, "AutoTeleOpTransitioner-$generation").apply {
                        isDaemon = true
                        start()
                    }
                } else {
                    transitionTask.run()
                }
            }
        }

        activeListener = listener
        activeController = controller
        controller.registerListener(listener)
        return targetTeleOp
    }

    @Synchronized
    private fun disarmGeneration(
        generation: Long,
        listener: OpModeManagerNotifier.Notifications,
        controller: OpModeTransitionController
    ) {
        if (transitionGeneration.get() == generation) {
            transitionGeneration.incrementAndGet()
        }
        controller.unregisterListener(listener)
        if (activeListener === listener) {
            activeListener = null
            activeController = null
        }
    }

    @Synchronized
    private fun clearActiveListenerLocked() {
        val prevListener = activeListener
        val prevController = activeController
        if (prevListener != null && prevController != null) {
            try {
                prevController.unregisterListener(prevListener)
            } catch (_: Throwable) {
            }
        }
        activeListener = null
        activeController = null
    }

    private fun executePostStopTransition(
        generation: Long,
        targetTeleOp: String,
        controller: OpModeTransitionController,
        settleDelayMs: Long,
        waitForStopTimeoutMs: Long
    ) {
        try {
            // OpModeManagerImpl.stopActiveOpMode() calls onOpModePostStop() right BEFORE queuing
            // DEFAULT_OP_MODE_NAME ("$Stop$Robot$"). Wait until "$Stop$Robot$" becomes active.
            val deadlineNs = System.nanoTime() + waitForStopTimeoutMs * 1_000_000L
            while (transitionGeneration.get() == generation &&
                controller.activeOpModeName != OpModeManager.DEFAULT_OP_MODE_NAME
            ) {
                if (System.nanoTime() >= deadlineNs) {
                    return
                }
                Thread.sleep(20L)
            }

            if (transitionGeneration.get() != generation) return

            // Allow trailing DS "$Stop$Robot$" UDP packets to settle before broadcasting INIT truth.
            if (settleDelayMs > 0L) {
                Thread.sleep(settleDelayMs)
            }

            if (transitionGeneration.get() != generation) return
            if (controller.activeOpModeName != OpModeManager.DEFAULT_OP_MODE_NAME) return

            controller.initOpMode(targetTeleOp, true)
            try {
                RobotLog.ii(TAG, "Auto-initializing post-autonomous TeleOp '%s'", targetTeleOp)
            } catch (_: Throwable) {
            }
        } catch (_: InterruptedException) {
            Thread.currentThread().interrupt()
        } catch (t: Throwable) {
            try {
                RobotLog.ee(TAG, t, "Failed to auto-initialize TeleOp '%s'", targetTeleOp)
            } catch (_: Throwable) {
            }
        }
    }

    private fun resolveOpModeManager(opMode: OpMode): OpModeManagerImpl? {
        try {
            val hwActivity = opMode.hardwareMap?.appContext as? Activity
            if (hwActivity != null) {
                OpModeManagerImpl.getOpModeManagerOfActivity(hwActivity)?.let { return it }
            }
        } catch (_: Throwable) {
        }

        try {
            val activity = AppUtil.getInstance().activity ?: AppUtil.getInstance().rootActivity
            if (activity != null) {
                OpModeManagerImpl.getOpModeManagerOfActivity(activity)?.let { return it }
            }
        } catch (_: Throwable) {
        }

        try {
            var cls: Class<*>? = opMode.javaClass
            while (cls != null) {
                try {
                    val field = cls.getDeclaredField("internalOpModeServices")
                    field.isAccessible = true
                    val services = field.get(opMode)
                    if (services is OpModeManagerImpl) {
                        return services
                    }
                    break
                } catch (_: NoSuchFieldException) {
                    cls = cls.superclass
                }
            }
        } catch (_: Throwable) {
        }

        return null
    }

    /**
     * Updates the registered [OpModeMeta.autoTransition] for [opModeName] to match [alliance]
     * and notifies the connected Driver Station via [RobotCoreCommandList.CMD_NOTIFY_OP_MODE_LIST]
     * whenever the transition target changes (or [forceBroadcast] is true).
     */
    @JvmStatic
    @JvmOverloads
    fun syncPreselectedTeleOp(
        opModeName: String = UNIVERSAL_AUTO_NAME,
        alliance: AllianceColor,
        forceBroadcast: Boolean = false
    ): String {
        val targetTeleOp = teleOpForAlliance(alliance)
        try {
            val registered = RegisteredOpModes.getInstance()
            var metadataChanged = false
            registered.lockOpModesWhile {
                metadataChanged = updateRegisteredMetaLocked(registered, opModeName, targetTeleOp)
            }
            if (metadataChanged || forceBroadcast) {
                val opModeListJson = SimpleGson.getInstance().toJson(registered.opModes)
                NetworkConnectionHandler.getInstance().sendCommand(
                    Command(RobotCoreCommandList.CMD_NOTIFY_OP_MODE_LIST, opModeListJson)
                )
            }
        } catch (_: Throwable) {
            // Safe no-op in headless JVM unit tests where Android AppUtil context is unavailable
        }
        return targetTeleOp
    }

    @Suppress("UNCHECKED_CAST")
    internal fun updateRegisteredMetaLocked(
        registered: RegisteredOpModes,
        opModeName: String,
        targetTeleOp: String
    ): Boolean {
        val classesField = RegisteredOpModes::class.java.getDeclaredField("opModeClasses").apply {
            isAccessible = true
        }
        val opModeClasses = classesField.get(registered) as MutableMap<String, OpModeMetaAndClass>
        if (updateOpModeClassesMap(opModeClasses, opModeName, targetTeleOp)) {
            return true
        }

        val instancesField = RegisteredOpModes::class.java.getDeclaredField("opModeInstances").apply {
            isAccessible = true
        }
        val opModeInstances = instancesField.get(registered) as MutableMap<String, OpModeMetaAndInstance>
        return updateOpModeInstancesMap(opModeInstances, opModeName, targetTeleOp)
    }

    internal fun updateOpModeClassesMap(
        opModeClasses: MutableMap<String, OpModeMetaAndClass>,
        opModeName: String,
        targetTeleOp: String
    ): Boolean {
        val existing = opModeClasses[opModeName] ?: return false
        if (existing.meta.autoTransition == targetTeleOp) {
            return false
        }
        val updatedMeta = OpModeMeta.Builder.wrap(existing.meta)
            .setTransitionTarget(targetTeleOp)
            .build()
        @Suppress("UNCHECKED_CAST")
        opModeClasses[opModeName] = OpModeMetaAndClass(updatedMeta, existing.clazz as Class<OpMode>)
        return true
    }

    internal fun updateOpModeInstancesMap(
        opModeInstances: MutableMap<String, OpModeMetaAndInstance>,
        opModeName: String,
        targetTeleOp: String
    ): Boolean {
        val existing = opModeInstances[opModeName] ?: return false
        if (existing.meta.autoTransition == targetTeleOp) {
            return false
        }
        val updatedMeta = OpModeMeta.Builder.wrap(existing.meta)
            .setTransitionTarget(targetTeleOp)
            .build()
        opModeInstances[opModeName] = OpModeMetaAndInstance(
            updatedMeta,
            existing.instance,
            existing.instanceOpModeRegistrar
        )
        return true
    }
}
