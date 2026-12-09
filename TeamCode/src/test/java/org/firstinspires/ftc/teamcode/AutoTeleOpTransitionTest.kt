package org.firstinspires.ftc.teamcode

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.qualcomm.robotcore.eventloop.opmode.AnnotatedOpModeManager
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.Disabled
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.robotcore.internal.collections.SimpleGson
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMetaAndClass
import org.firstinspires.ftc.teamcode.nextftc.NextCommand
import org.firstinspires.ftc.teamcode.nextftc.NextOpMode
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.lang.reflect.Modifier
import java.util.concurrent.CopyOnWriteArrayList

class AutoTeleOpTransitionTest {

    private class FakeTransitionController(
        @Volatile override var activeOpModeName: String = AutoTeleOpPreselector.UNIVERSAL_AUTO_NAME
    ) : AutoTeleOpPreselector.OpModeTransitionController {
        val listeners = CopyOnWriteArrayList<OpModeManagerNotifier.Notifications>()
        @Volatile var lastInitializedOpMode: String? = null
        @Volatile var lastOnlyIfDefaultFlag: Boolean? = null

        override fun registerListener(listener: OpModeManagerNotifier.Notifications): OpMode? {
            listeners.add(listener)
            return null
        }

        override fun unregisterListener(listener: OpModeManagerNotifier.Notifications) {
            listeners.remove(listener)
        }

        override fun initOpMode(opModeName: String, onlyInitIfDefaultIsRunning: Boolean) {
            if (onlyInitIfDefaultIsRunning && activeOpModeName != OpModeManager.DEFAULT_OP_MODE_NAME) {
                return
            }
            lastInitializedOpMode = opModeName
            lastOnlyIfDefaultFlag = onlyInitIfDefaultIsRunning
            activeOpModeName = opModeName
        }

        fun simulateAutoStopToDefault(stoppedAuto: OpMode) {
            // Mirrors OpModeManagerImpl.stopActiveOpMode():
            // 1. onOpModePostStop(stoppedAuto) fires while activeOpModeName is still the Auto name,
            // 2. immediately afterward activeOpModeName switches to DEFAULT_OP_MODE_NAME ("$Stop$Robot$").
            Thread {
                Thread.sleep(15L)
                activeOpModeName = OpModeManager.DEFAULT_OP_MODE_NAME
            }.start()
            for (l in listeners.toList()) {
                l.onOpModePostStop(stoppedAuto)
            }
        }
    }

    private class DummyOpMode : OpMode() {
        override fun init() = Unit
        override fun loop() = Unit
    }

    @Test
    fun allianceTeleOpNamesMatchRegisteredTeleOpAnnotations() {
        val blueTeleOpAnnotation = BioBuzzBlueTeleop::class.java.getAnnotation(TeleOp::class.java)
        val redTeleOpAnnotation = BioBuzzRedTeleop::class.java.getAnnotation(TeleOp::class.java)

        assertNotNull("BioBuzzBlueTeleop must be annotated with @TeleOp", blueTeleOpAnnotation)
        assertNotNull("BioBuzzRedTeleop must be annotated with @TeleOp", redTeleOpAnnotation)
        assertFalse("BioBuzzBlueTeleop must not be @Disabled", BioBuzzBlueTeleop::class.java.isAnnotationPresent(Disabled::class.java))
        assertFalse("BioBuzzRedTeleop must not be @Disabled", BioBuzzRedTeleop::class.java.isAnnotationPresent(Disabled::class.java))

        assertEquals(blueTeleOpAnnotation!!.name, AutoTeleOpPreselector.teleOpForAlliance(AllianceColor.BLUE))
        assertEquals(redTeleOpAnnotation!!.name, AutoTeleOpPreselector.teleOpForAlliance(AllianceColor.RED))
    }

    @Test
    fun competitionAutonomousOpModesHaveValidConstructorsAndPreselectTargets() {
        val blueAuto = UniversalBlueAutoOpMode::class.java.getAnnotation(Autonomous::class.java)
        val redAuto = UniversalRedAutoOpMode::class.java.getAnnotation(Autonomous::class.java)
        val universalAuto = UniversalAutoOpMode::class.java.getAnnotation(Autonomous::class.java)

        assertNotNull(blueAuto)
        assertNotNull(redAuto)
        assertNotNull(universalAuto)

        assertEquals(AutoTeleOpPreselector.BLUE_TELEOP_NAME, blueAuto!!.preselectTeleOp)
        assertEquals(AutoTeleOpPreselector.RED_TELEOP_NAME, redAuto!!.preselectTeleOp)
        assertEquals(AutoTeleOpPreselector.RED_TELEOP_NAME, universalAuto!!.preselectTeleOp)

        // RegisteredOpModes instantiates OpModes via public zero-arg constructor
        assertNotNull(UniversalAutoOpMode::class.java.getConstructor())
        assertNotNull(UniversalBlueAutoOpMode::class.java.getConstructor())
        assertNotNull(UniversalRedAutoOpMode::class.java.getConstructor())
    }

    @Test
    fun postAutoTransitionAutoInitializesRedAndBlueTeleOpCorrectly() {
        // 1. RED alliance Autonomous -> must auto-init BioBuzz Teleop - RED ALLIANCE (never stuck on Blue!)
        val redAutoInstance = DummyOpMode()
        val redController = FakeTransitionController(AutoTeleOpPreselector.UNIVERSAL_AUTO_NAME)
        val redTarget = AutoTeleOpPreselector.armTransitionOnStopInternal(
            autoOpMode = redAutoInstance,
            alliance = AllianceColor.RED,
            controller = redController,
            settleDelayMs = 20L,
            waitForStopTimeoutMs = 500L,
            runAsync = false
        )
        assertEquals(AutoTeleOpPreselector.RED_TELEOP_NAME, redTarget)
        redController.simulateAutoStopToDefault(redAutoInstance)
        assertEquals(AutoTeleOpPreselector.RED_TELEOP_NAME, redController.lastInitializedOpMode)
        assertEquals(true, redController.lastOnlyIfDefaultFlag)
        assertTrue(redController.listeners.isEmpty())

        // 2. BLUE alliance Autonomous -> must auto-init BioBuzz Teleop - BLUE ALLIANCE
        val blueAutoInstance = DummyOpMode()
        val blueController = FakeTransitionController(AutoTeleOpPreselector.BLUE_AUTO_NAME)
        val blueTarget = AutoTeleOpPreselector.armTransitionOnStopInternal(
            autoOpMode = blueAutoInstance,
            alliance = AllianceColor.BLUE,
            controller = blueController,
            settleDelayMs = 20L,
            waitForStopTimeoutMs = 500L,
            runAsync = false
        )
        assertEquals(AutoTeleOpPreselector.BLUE_TELEOP_NAME, blueTarget)
        blueController.simulateAutoStopToDefault(blueAutoInstance)
        assertEquals(AutoTeleOpPreselector.BLUE_TELEOP_NAME, blueController.lastInitializedOpMode)
        assertEquals(true, blueController.lastOnlyIfDefaultFlag)
        assertTrue(blueController.listeners.isEmpty())
    }

    @Test
    fun postAutoTransitionDisarmsIfOperatorSelectsAnotherOpModeDirectly() {
        val autoInstance = DummyOpMode()
        val manualOtherOpMode = DummyOpMode()
        val controller = FakeTransitionController(AutoTeleOpPreselector.UNIVERSAL_AUTO_NAME)

        AutoTeleOpPreselector.armTransitionOnStopInternal(
            autoOpMode = autoInstance,
            alliance = AllianceColor.RED,
            controller = controller,
            settleDelayMs = 10L,
            waitForStopTimeoutMs = 200L,
            runAsync = false
        )

        // Simulate operator explicitly initializing a different OpMode directly
        controller.activeOpModeName = "1. Pedro Localization Test"
        for (l in controller.listeners.toList()) {
            l.onOpModePreInit(manualOtherOpMode)
        }
        for (l in controller.listeners.toList()) {
            l.onOpModePostStop(autoInstance)
        }

        assertNull("Must not overwrite an explicitly chosen OpMode", controller.lastInitializedOpMode)
        assertEquals("1. Pedro Localization Test", controller.activeOpModeName)
    }

    @Test
    fun nextOpModeResetsRuntimeAtPlayStartSoInitWaitDoesNotPrematurelyStopAuto() {
        var runtimeAtPlayStart = -1.0

        val testOpMode = object : NextOpMode() {
            override fun onInit() {
                // Simulate 25+ seconds elapsed during INIT by backdating OpMode's startTime field
                val startTimeField = OpMode::class.java.getDeclaredField("startTime").apply {
                    isAccessible = true
                }
                startTimeField.setLong(this, System.nanoTime() - 28_000_000_000L)
                assertTrue("Precondition: runtime during INIT reflects 28s wait", runtime >= 27.5)

                // Mark OpMode as started + stop after capturing play start runtime
                val isStartedField = OpMode::class.java.superclass!!.getDeclaredField("isStarted").apply {
                    isAccessible = true
                }
                isStartedField.setBoolean(this, true)
            }

            override fun onStartCommand(): NextCommand? {
                runtimeAtPlayStart = runtime
                val stopReqField = OpMode::class.java.superclass!!.getDeclaredField("stopRequested").apply {
                    isAccessible = true
                }
                stopReqField.setBoolean(this, true)
                return null
            }
        }

        // Provide non-null gamepads as OpModeManagerImpl does
        testOpMode.gamepad1 = com.qualcomm.robotcore.hardware.Gamepad()
        testOpMode.gamepad2 = com.qualcomm.robotcore.hardware.Gamepad()

        testOpMode.runOpMode()

        assertTrue(
            "NextOpMode must reset runtime when PLAY begins (got ${runtimeAtPlayStart}s)",
            runtimeAtPlayStart in 0.0..0.5
        )
    }

    @Test
    fun opModeRegistrarMeetsFtcSdkStaticSignatureRequirements() {
        val method = AutoTeleOpPreselector::class.java.getDeclaredMethod(
            "registerUniversalAutoWithSavedTransition",
            AnnotatedOpModeManager::class.java
        )
        assertTrue(method.isAnnotationPresent(OpModeRegistrar::class.java))
        assertTrue(Modifier.isPublic(method.modifiers))
        assertTrue(Modifier.isStatic(method.modifiers))

        var registeredMeta: OpModeMeta? = null
        var registeredClass: Class<*>? = null
        val fakeManager = object : AnnotatedOpModeManager {
            override fun register(clazz: Class<*>?) {
                registeredClass = clazz
            }

            override fun register(name: String?, clazz: Class<out OpMode>?) {
                registeredClass = clazz
            }

            override fun register(meta: OpModeMeta?, clazz: Class<out OpMode>?) {
                registeredMeta = meta
                registeredClass = clazz
            }

            override fun register(name: String?, opModeInstance: OpMode?) = Unit
            override fun register(meta: OpModeMeta?, opModeInstance: OpMode?) = Unit
        }

        AutoTeleOpPreselector.registerUniversalAutoWithSavedTransition(fakeManager)

        assertEquals(UniversalAutoOpMode::class.java, registeredClass)
        assertNotNull(registeredMeta)
        assertEquals(AutoTeleOpPreselector.UNIVERSAL_AUTO_NAME, registeredMeta!!.name)
        assertEquals(OpModeMeta.Flavor.AUTONOMOUS, registeredMeta!!.flavor)
        assertTrue(
            registeredMeta!!.autoTransition == AutoTeleOpPreselector.RED_TELEOP_NAME ||
                registeredMeta!!.autoTransition == AutoTeleOpPreselector.BLUE_TELEOP_NAME
        )

        // Also verify explicit multi-DEX TeleOp & Tuning registrar registers all key TeleOp classes
        val allRegistrar = AutoTeleOpPreselector::class.java.getDeclaredMethod(
            "registerAllTeamTeleOpAndTuningOpModes",
            AnnotatedOpModeManager::class.java
        )
        assertTrue(allRegistrar.isAnnotationPresent(OpModeRegistrar::class.java))
        assertTrue(Modifier.isPublic(allRegistrar.modifiers))
        assertTrue(Modifier.isStatic(allRegistrar.modifiers))

        val explicitlyRegistered = mutableSetOf<Class<*>>()
        val collectorManager = object : AnnotatedOpModeManager {
            override fun register(clazz: Class<*>?) {
                if (clazz != null) explicitlyRegistered.add(clazz)
            }
            override fun register(name: String?, clazz: Class<out OpMode>?) {
                if (clazz != null) explicitlyRegistered.add(clazz)
            }
            override fun register(meta: OpModeMeta?, clazz: Class<out OpMode>?) {
                if (clazz != null) explicitlyRegistered.add(clazz)
            }
            override fun register(name: String?, opModeInstance: OpMode?) = Unit
            override fun register(meta: OpModeMeta?, opModeInstance: OpMode?) = Unit
        }
        AutoTeleOpPreselector.registerAllTeamTeleOpAndTuningOpModes(collectorManager)
        assertTrue(explicitlyRegistered.contains(BioBuzzRedTeleop::class.java))
        assertTrue(explicitlyRegistered.contains(BioBuzzBlueTeleop::class.java))
        assertTrue(explicitlyRegistered.contains(BioBuzzMecanumTeleop::class.java))
        assertTrue(explicitlyRegistered.contains(BioBuzzSoloTeleop::class.java))
        assertTrue(explicitlyRegistered.contains(BioBuzzTeleopTuning::class.java))
    }

    @Test
    fun dynamicOpModeMetaUpdateMutatesAutoTransitionAndSerializesForDriverStation() {
        val initialMeta = OpModeMeta.Builder()
            .setFlavor(OpModeMeta.Flavor.AUTONOMOUS)
            .setName(AutoTeleOpPreselector.UNIVERSAL_AUTO_NAME)
            .setGroup(AutoTeleOpPreselector.COMPETITION_GROUP)
            .setTransitionTarget(AutoTeleOpPreselector.RED_TELEOP_NAME)
            .build()

        @Suppress("UNCHECKED_CAST")
        val map = linkedMapOf(
            AutoTeleOpPreselector.UNIVERSAL_AUTO_NAME to OpModeMetaAndClass(
                initialMeta,
                UniversalAutoOpMode::class.java as Class<OpMode>
            )
        )

        // Switching RED -> BLUE updates metadata and returns true
        val changedToBlue = AutoTeleOpPreselector.updateOpModeClassesMap(
            map,
            AutoTeleOpPreselector.UNIVERSAL_AUTO_NAME,
            AutoTeleOpPreselector.BLUE_TELEOP_NAME
        )
        assertTrue(changedToBlue)
        assertEquals(
            AutoTeleOpPreselector.BLUE_TELEOP_NAME,
            map[AutoTeleOpPreselector.UNIVERSAL_AUTO_NAME]!!.meta.autoTransition
        )

        // Calling again with same target is idempotent (returns false so UDP isn't spammed)
        val duplicateBlue = AutoTeleOpPreselector.updateOpModeClassesMap(
            map,
            AutoTeleOpPreselector.UNIVERSAL_AUTO_NAME,
            AutoTeleOpPreselector.BLUE_TELEOP_NAME
        )
        assertFalse(duplicateBlue)

        // Verify SimpleGson serialization matches CMD_NOTIFY_OP_MODE_LIST format
        val serialized = SimpleGson.getInstance().toJson(map.values.map { it.meta })
        assertTrue(serialized.contains("\"autoTransition\":\"${AutoTeleOpPreselector.BLUE_TELEOP_NAME}\""))
    }

    @Test
    fun flowerSelectionsAreStrictlyLimitedToRespectiveAlliance() {
        val blueAllowed = PickupTarget.allowedFor(AllianceColor.BLUE)
        val redAllowed = PickupTarget.allowedFor(AllianceColor.RED)

        assertEquals(
            listOf(PickupTarget.NONE, PickupTarget.GARDEN, PickupTarget.BLUE_GARDEN_SIDE, PickupTarget.BLUE_PARK_SIDE),
            blueAllowed
        )
        assertEquals(
            listOf(PickupTarget.NONE, PickupTarget.GARDEN, PickupTarget.RED_PARK_SIDE, PickupTarget.RED_GARDEN_SIDE),
            redAllowed
        )

        // Next/Prev cycling for BLUE never yields RED flowers
        var curBlue = PickupTarget.NONE
        repeat(8) {
            curBlue = curBlue.nextForAlliance(AllianceColor.BLUE)
            assertTrue("BLUE menu must never select $curBlue", curBlue.isAllowedFor(AllianceColor.BLUE))
            assertFalse(curBlue == PickupTarget.RED_PARK_SIDE || curBlue == PickupTarget.RED_GARDEN_SIDE)
        }
        repeat(8) {
            curBlue = curBlue.prevForAlliance(AllianceColor.BLUE)
            assertTrue("BLUE menu must never select $curBlue", curBlue.isAllowedFor(AllianceColor.BLUE))
        }

        // Next/Prev cycling for RED never yields BLUE flowers
        var curRed = PickupTarget.NONE
        repeat(8) {
            curRed = curRed.nextForAlliance(AllianceColor.RED)
            assertTrue("RED menu must never select $curRed", curRed.isAllowedFor(AllianceColor.RED))
            assertFalse(curRed == PickupTarget.BLUE_PARK_SIDE || curRed == PickupTarget.BLUE_GARDEN_SIDE)
        }

        // Switching alliance symmetrically remaps opposite-alliance flowers across C2, C3, and C4
        val cfg = AutoConfig(
            alliance = AllianceColor.BLUE,
            cycle2 = CycleConfig(target = PickupTarget.RED_PARK_SIDE),
            cycle3 = CycleConfig(target = PickupTarget.RED_GARDEN_SIDE),
            cycle4 = CycleConfig(target = PickupTarget.RED_PARK_SIDE)
        )
        assertTrue(cfg.sanitizeForAlliance())
        assertEquals(PickupTarget.BLUE_PARK_SIDE, cfg.cycle2.target)
        assertEquals(PickupTarget.BLUE_GARDEN_SIDE, cfg.cycle3.target)
        assertEquals(PickupTarget.BLUE_PARK_SIDE, cfg.cycle4.target)

        // Even an unsanitized AutoConfig passed to UniversalAutoProgram coerces to alliance flowers
        val sim = AutoSimulationEngine.simulate(
            AutoConfig(
                alliance = AllianceColor.BLUE,
                cycle2 = CycleConfig(target = PickupTarget.RED_PARK_SIDE),
                cycle3 = CycleConfig(target = PickupTarget.NONE)
            )
        )
        assertTrue(sim.isHealthy)
        assertTrue(sim.activityTimeline.any { it.stepText.contains("Flower 3 Bottom") })
        assertFalse(sim.activityTimeline.any { it.stepText.contains("Flower 1 Top") })
    }
}
