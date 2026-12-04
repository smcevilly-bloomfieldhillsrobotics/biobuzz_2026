package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.eventloop.opmode.AnnotatedOpModeManager
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.Disabled
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.robotcore.internal.collections.SimpleGson
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMetaAndClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.lang.reflect.Modifier

class AutoTeleOpTransitionTest {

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
}
