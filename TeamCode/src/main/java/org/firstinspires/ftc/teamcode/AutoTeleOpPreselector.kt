package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.eventloop.opmode.AnnotatedOpModeManager
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar
import com.qualcomm.robotcore.robocol.Command
import org.firstinspires.ftc.robotcore.internal.collections.SimpleGson
import org.firstinspires.ftc.robotcore.internal.network.NetworkConnectionHandler
import org.firstinspires.ftc.robotcore.internal.network.RobotCoreCommandList
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMetaAndClass
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMetaAndInstance
import org.firstinspires.ftc.robotcore.internal.opmode.RegisteredOpModes

/**
 * Coordinates FTC SDK 12.0 Autonomous-to-TeleOp preselection (`OpModeMeta.autoTransition`)
 * for BIOBUZZ alliance TeleOp OpModes.
 *
 * Why this exists:
 * - `OpMode` in the FTC SDK has NO `nextOpModeName` field; preselection is driven by
 *   `OpModeMeta.autoTransition` inside [RegisteredOpModes] and sent to the Driver Station via
 *   [RobotCoreCommandList.CMD_NOTIFY_OP_MODE_LIST].
 * - At Robot Controller startup, [registerUniversalAutoWithSavedTransition] registers
 *   [UniversalAutoOpMode] with `autoTransition` already matching the persisted [AutoConfig.alliance]
 *   so selecting `"Universal Configurable Auto"` on the Driver Station immediately queues the
 *   saved alliance's TeleOp.
 * - Whenever the alliance is updated in `INIT` or saved via [AutoConfigManager],
 *   [syncPreselectedTeleOp] updates `OpModeMeta.autoTransition` in-place and broadcasts the
 *   refreshed OpMode list to the Driver Station.
 */
object AutoTeleOpPreselector {
    const val COMPETITION_GROUP = "Competition"
    const val UNIVERSAL_AUTO_NAME = "Universal Configurable Auto"
    const val BLUE_AUTO_NAME = "Universal Auto - BLUE ALLIANCE"
    const val RED_AUTO_NAME = "Universal Auto - RED ALLIANCE"

    const val BLUE_TELEOP_NAME = "BioBuzz Teleop - BLUE ALLIANCE"
    const val RED_TELEOP_NAME = "BioBuzz Teleop - RED ALLIANCE"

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
