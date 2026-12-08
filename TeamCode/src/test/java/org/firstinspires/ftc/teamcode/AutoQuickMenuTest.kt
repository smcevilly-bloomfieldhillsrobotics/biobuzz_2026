package org.firstinspires.ftc.teamcode

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Test
import java.util.Locale

class AutoQuickMenuTest {

    @Test
    fun gardenAndParkSideMappingMatchesAllianceGeometryAndMirrorsOnSwitch() {
        // RED: Garden is on Audience wall (Y=8.5), Park is on Far wall (Y=135.5)
        assertEquals(StartSide.AUDIENCE, StartSide.gardenSideFor(AllianceColor.RED))
        assertEquals(StartSide.FAR_SIDE, StartSide.parkSideFor(AllianceColor.RED))
        assertEquals("GARDEN SIDE", StartSide.AUDIENCE.toFieldSideName(AllianceColor.RED))
        assertEquals("PARK SIDE", StartSide.FAR_SIDE.toFieldSideName(AllianceColor.RED))

        // BLUE: Garden is on Far wall (Y=135.5), Park is on Audience wall (Y=8.5)
        assertEquals(StartSide.FAR_SIDE, StartSide.gardenSideFor(AllianceColor.BLUE))
        assertEquals(StartSide.AUDIENCE, StartSide.parkSideFor(AllianceColor.BLUE))
        assertEquals("GARDEN SIDE", StartSide.FAR_SIDE.toFieldSideName(AllianceColor.BLUE))
        assertEquals("PARK SIDE", StartSide.AUDIENCE.toFieldSideName(AllianceColor.BLUE))

        // Switching RED -> BLUE preserves GARDEN SIDE / PARK SIDE intent, PARK WALL / CENTER half, and remaps alliance flowers
        val cfg = AutoConfig(
            alliance = AllianceColor.RED,
            startSide = StartSide.gardenSideFor(AllianceColor.RED),
            parkTarget = ParkTarget.parkWallHalfFor(AllianceColor.RED) // TOP_HALF on RED
        )
        AutoQuickMenu.applyPreset(cfg, QuickStrategy.FOUR_CYCLE, QuickPriority.GARDEN_FIRST)
        assertEquals("GARDEN SIDE", cfg.startSide.toFieldSideName(AllianceColor.RED))
        assertEquals("PARK WALL HALF", cfg.parkTarget.toFieldParkName(AllianceColor.RED))
        assertEquals(ParkTarget.TOP_HALF, cfg.parkTarget)
        assertEquals(PickupTarget.RED_GARDEN_SIDE, cfg.cycle3.target)
        assertEquals(PickupTarget.RED_PARK_SIDE, cfg.cycle4.target)

        assertTrue(cfg.switchAlliance(AllianceColor.BLUE))
        assertEquals(AllianceColor.BLUE, cfg.alliance)
        assertEquals("GARDEN SIDE", cfg.startSide.toFieldSideName(AllianceColor.BLUE))
        assertEquals("PARK WALL HALF", cfg.parkTarget.toFieldParkName(AllianceColor.BLUE))
        assertEquals(ParkTarget.BOTTOM_HALF, cfg.parkTarget) // Outer corner on BLUE!
        assertEquals(StartSide.FAR_SIDE, cfg.startSide)
        assertEquals("GARDEN SIDE", cfg.cycle2.side.toFieldSideName(AllianceColor.BLUE))
        assertEquals("GARDEN SIDE", cfg.cycle3.side.toFieldSideName(AllianceColor.BLUE))
        assertEquals("PARK SIDE", cfg.cycle4.side.toFieldSideName(AllianceColor.BLUE))
        assertEquals(PickupTarget.BLUE_GARDEN_SIDE, cfg.cycle3.target)
        assertEquals(PickupTarget.BLUE_PARK_SIDE, cfg.cycle4.target)

        // Preset detection remains 4-CYCLE / GARDEN FIRST after alliance flip
        val detected = AutoQuickMenu.detectPreset(cfg)
        assertEquals(QuickStrategy.FOUR_CYCLE, detected.strategy)
        assertEquals(QuickPriority.GARDEN_FIRST, detected.priority)
    }

    @Test
    fun quickPresetsRespectPriorityStartSideAndPreserveMatchOverrides() {
        for (alliance in AllianceColor.entries) {
            val gdnFlower = AutoQuickMenu.gardenFlowerFor(alliance)
            val parkFlower = AutoQuickMenu.parkFlowerFor(alliance)

            // 3-CYCLE + FLOWERS_FIRST from GARDEN_SIDE -> Garden Flw -> Park Flw (leaves Garden untouched!)
            val cfgGdnStart = AutoConfig(
                alliance = alliance,
                startSide = StartSide.gardenSideFor(alliance),
                startDelay = 4,
                parkTarget = ParkTarget.TOP_HALF,
                aprilTagMode = AprilTagMode.WAIT_IN_PLACE
            )
            AutoQuickMenu.applyPreset(cfgGdnStart, QuickStrategy.THREE_CYCLE, QuickPriority.FLOWERS_FIRST)
            assertEquals(gdnFlower, cfgGdnStart.cycle2.target)
            assertEquals(parkFlower, cfgGdnStart.cycle3.target)
            assertEquals(PickupTarget.NONE, cfgGdnStart.cycle4.target)
            assertEquals(4, cfgGdnStart.startDelay)
            assertEquals(ParkTarget.TOP_HALF, cfgGdnStart.parkTarget)
            assertEquals(AprilTagMode.WAIT_IN_PLACE, cfgGdnStart.aprilTagMode)
            assertEquals(
                AutoQuickMenu.DetectedPreset(QuickStrategy.THREE_CYCLE, QuickPriority.FLOWERS_FIRST),
                AutoQuickMenu.detectPreset(cfgGdnStart)
            )

            // 3-CYCLE + FLOWERS_FIRST from PARK_SIDE -> Park Flw -> Garden Flw (starts with nearest flower!)
            val cfgParkStart = AutoConfig(
                alliance = alliance,
                startSide = StartSide.parkSideFor(alliance)
            )
            AutoQuickMenu.applyPreset(cfgParkStart, QuickStrategy.THREE_CYCLE, QuickPriority.FLOWERS_FIRST)
            assertEquals(parkFlower, cfgParkStart.cycle2.target)
            assertEquals(gdnFlower, cfgParkStart.cycle3.target)
            assertEquals(PickupTarget.NONE, cfgParkStart.cycle4.target)

            // 2-CYCLE + GARDEN_FIRST -> Garden only; 2-CYCLE + FLOWERS_FIRST -> nearest flower only
            AutoQuickMenu.applyPreset(cfgParkStart, QuickStrategy.TWO_CYCLE, QuickPriority.GARDEN_FIRST)
            assertEquals(PickupTarget.GARDEN, cfgParkStart.cycle2.target)
            assertEquals(PickupTarget.NONE, cfgParkStart.cycle3.target)

            AutoQuickMenu.applyPreset(cfgParkStart, QuickStrategy.TWO_CYCLE, QuickPriority.FLOWERS_FIRST)
            assertEquals(parkFlower, cfgParkStart.cycle2.target)
            assertEquals(PickupTarget.NONE, cfgParkStart.cycle3.target)

            // 4-CYCLE + FLOWERS_FIRST from PARK_SIDE -> Park Flw -> Garden Flw -> Garden
            AutoQuickMenu.applyPreset(cfgParkStart, QuickStrategy.FOUR_CYCLE, QuickPriority.FLOWERS_FIRST)
            assertEquals(parkFlower, cfgParkStart.cycle2.target)
            assertEquals(gdnFlower, cfgParkStart.cycle3.target)
            assertEquals(PickupTarget.GARDEN, cfgParkStart.cycle4.target)
            assertEquals(
                AutoQuickMenu.DetectedPreset(QuickStrategy.FOUR_CYCLE, QuickPriority.FLOWERS_FIRST),
                AutoQuickMenu.detectPreset(cfgParkStart)
            )
        }
    }

    @Test
    fun quickAndAdvancedMenusHideUnusedRowsAndNeverDisplayAudienceOrFarSide() {
        val cfg = AutoConfig(alliance = AllianceColor.RED, startSide = StartSide.gardenSideFor(AllianceColor.RED))
        AutoQuickMenu.applyPreset(cfg, QuickStrategy.FOUR_CYCLE, QuickPriority.GARDEN_FIRST)

        // Locked alliance QUICK mode has 7 rows (no Alliance row)
        val lockedQuick = AutoQuickMenu.buildEntries(
            config = cfg,
            lockedAlliance = AllianceColor.RED,
            menuMode = AutoMenuMode.QUICK,
            preferredPriority = QuickPriority.GARDEN_FIRST,
            onPriorityChanged = {}
        )
        assertEquals(
            listOf("Strategy", "Priority", "Start Side", "Shoot Pos", "Start Delay", "End Game Park", "AprilTag Mode"),
            lockedQuick.map { it.label }
        )
        assertEquals("4-CYCLE", lockedQuick[0].value())
        assertEquals("GARDEN FIRST", lockedQuick[1].value())
        assertEquals("GARDEN SIDE", lockedQuick[2].value())
        assertEquals("ANGLED", lockedQuick[3].value())

        // Toggling Shoot Pos in QUICK switches all cycles to STRAIGHT while preserving the Quick preset
        lockedQuick[3].onNext()
        assertEquals("STRAIGHT", lockedQuick[3].value())
        assertEquals(ShootPos.STRAIGHT, cfg.c1Shoot)
        assertEquals(ShootPos.STRAIGHT, cfg.cycle2.shootPos)
        assertEquals(ShootPos.STRAIGHT, cfg.cycle3.shootPos)
        assertEquals(ShootPos.STRAIGHT, cfg.cycle4.shootPos)
        assertEquals(QuickStrategy.FOUR_CYCLE, AutoQuickMenu.detectPreset(cfg, QuickPriority.GARDEN_FIRST).strategy)
        lockedQuick[3].onPrev()
        assertEquals(ShootPos.ANGLED, cfg.c1Shoot)

        // Unlocked QUICK mode adds Alliance at top
        val unlockedQuick = AutoQuickMenu.buildEntries(
            config = cfg,
            lockedAlliance = null,
            menuMode = AutoMenuMode.QUICK,
            preferredPriority = QuickPriority.GARDEN_FIRST,
            onPriorityChanged = {}
        )
        assertEquals("Alliance", unlockedQuick.first().label)

        // Switching to 1-CYCLE hides Priority row (6 rows when locked)
        AutoQuickMenu.applyPreset(cfg, QuickStrategy.ONE_CYCLE, QuickPriority.FLOWERS_FIRST)
        val oneCycleQuick = AutoQuickMenu.buildEntries(
            config = cfg,
            lockedAlliance = AllianceColor.RED,
            menuMode = AutoMenuMode.QUICK,
            preferredPriority = QuickPriority.FLOWERS_FIRST,
            onPriorityChanged = {}
        )
        assertEquals(
            listOf("Strategy", "Start Side", "Shoot Pos", "Start Delay", "End Game Park", "AprilTag Mode"),
            oneCycleQuick.map { it.label }
        )

        // In ADVANCED mode with C2 Target == NONE, C2 Shoot Side / C2 Shoot Pos / C3 / C4 are all hidden!
        val advNone = AutoQuickMenu.buildEntries(
            config = cfg,
            lockedAlliance = AllianceColor.RED,
            menuMode = AutoMenuMode.ADVANCED,
            preferredPriority = QuickPriority.FLOWERS_FIRST,
            onPriorityChanged = {}
        )
        assertFalse(advNone.any { it.label.startsWith("C2 Shoot") || it.label.startsWith("C3") || it.label.startsWith("C4") })

        // Verify no menu entry value exposes AUDIENCE, FAR_SIDE, TOP_HALF, or BOTTOM_HALF in either mode
        AutoQuickMenu.applyPreset(cfg, QuickStrategy.FOUR_CYCLE, QuickPriority.FLOWERS_FIRST)
        for (alliance in AllianceColor.entries) {
            cfg.switchAlliance(alliance)
            for (mode in AutoMenuMode.entries) {
                val entries = AutoQuickMenu.buildEntries(cfg, null, mode, QuickPriority.FLOWERS_FIRST) {}
                for (entry in entries) {
                    val v = entry.value()
                    assertFalse("Entry '${entry.label}' leaked AUDIENCE: $v", v.contains("AUDIENCE"))
                    assertFalse("Entry '${entry.label}' leaked FAR_SIDE: $v", v.contains("FAR_SIDE"))
                    assertFalse("Entry '${entry.label}' leaked TOP_HALF: $v", v.contains("TOP_HALF"))
                    assertFalse("Entry '${entry.label}' leaked BOTTOM_HALF: $v", v.contains("BOTTOM_HALF"))
                }
            }
        }

        // Verify wait badges ([+2.0s], [TagMove], [TagMove<=4.5s]) and alliance-relative Park labels in Plan:
        cfg.switchAlliance(AllianceColor.RED)
        cfg.parkTarget = ParkTarget.parkWallHalfFor(AllianceColor.RED)
        cfg.cycle2.waitCondition = CycleWaitCondition.TIME_DELAY
        cfg.cycle2.waitDelaySec = 2.0
        cfg.cycle3.waitCondition = CycleWaitCondition.APRIL_TAG_MOVED
        cfg.cycle3.maxMoveWaitSec = 0.0
        cfg.cycle4.waitCondition = CycleWaitCondition.APRIL_TAG_MOVED
        cfg.cycle4.maxMoveWaitSec = 4.5
        val summary = AutoQuickMenu.formatPlanSummary(cfg)
        assertTrue("Summary should show [+2.0s] wait badge: $summary", summary.contains("[+2.0s]"))
        assertTrue("Summary should show [TagMove] wait badge: $summary", summary.contains("[TagMove]"))
        assertTrue("Summary should show [TagMove<=4.5s] wait badge: $summary", summary.contains("[TagMove<=4.5s]"))
        assertTrue("Summary should show Park WALL: $summary", summary.endsWith("Park WALL"))

        val advWaitEntries = AutoQuickMenu.buildEntries(cfg, AllianceColor.RED, AutoMenuMode.ADVANCED, QuickPriority.FLOWERS_FIRST) {}
        assertTrue("ADVANCED menu should expose Max Tag Wait under APRIL_TAG_MOVED", advWaitEntries.any { it.label == "C3 Max Tag Wait" && it.value() == "NO TIMEOUT" })
        assertTrue("ADVANCED menu should format finite Max Tag Wait", advWaitEntries.any { it.label == "C4 Max Tag Wait" && it.value() == "4.5s" })

        // Editing C1 Shoot Pos to STRAIGHT in ADVANCED causes QUICK Strategy to detect as CUSTOM
        AutoQuickMenu.applyPreset(cfg, QuickStrategy.FOUR_CYCLE, QuickPriority.FLOWERS_FIRST)
        cfg.c1Shoot = ShootPos.STRAIGHT
        assertEquals(QuickStrategy.CUSTOM, AutoQuickMenu.detectPreset(cfg, QuickPriority.FLOWERS_FIRST).strategy)
    }

    @Test
    fun allQuickModePresetsSimulateCleanlyWithZeroCollisionsAndSafePark() {
        assumeTrue(
            "Skipped 28-preset closed-loop simulation sweep in fast unit-test mode (pass -PfullSim=true or run :TeamCode:testFullSimulation)",
            java.lang.Boolean.getBoolean("fullSim")
        )
        val summaryLines = mutableListOf<String>()
        var totalRuns = 0

        for (alliance in AllianceColor.entries) {
            val defaultPark = if (alliance == AllianceColor.RED) ParkTarget.TOP_HALF else ParkTarget.BOTTOM_HALF
            for (isGardenStart in listOf(true, false)) {
                val startSide = StartSide.fromFieldSide(alliance, isGardenStart)
                for (strategy in QuickStrategy.SELECTABLE_PRESETS) {
                    val priorities = if (strategy == QuickStrategy.ONE_CYCLE) {
                        listOf(QuickPriority.GARDEN_FIRST)
                    } else {
                        QuickPriority.entries
                    }
                    for (priority in priorities) {
                        val cfg = AutoConfig(
                            alliance = alliance,
                            startSide = startSide,
                            startDelay = 0,
                            parkTarget = defaultPark,
                            aprilTagMode = AprilTagMode.REROUTE
                        )
                        AutoQuickMenu.applyPreset(cfg, strategy, priority)

                        val res = AutoSimulationEngine.simulate(
                            config = cfg,
                            tagScenario = AutoSimulationEngine.TagScenario.ALWAYS_VISIBLE,
                            dtMs = 20L,
                            frameSampleEveryMs = 200L
                        )
                        totalRuns++

                        val label = "${alliance.name} ${startSide.toFieldSideName(alliance)} ${strategy.displayName} ${priority.displayName}"
                        summaryLines.add(
                            String.format(
                                Locale.US,
                                "%-46s | shots=%d | t=%5.2fs | parked=%-5s | preempt=%-5s | minClr=%.2f\"",
                                label,
                                res.shotsCompleted,
                                res.completionTimeSec,
                                res.parkedCleanly,
                                res.preemptedBy265Cutoff,
                                minOf(res.minWallClearanceIn, res.minHiveLegClearanceIn, res.minFlowerClearanceIn)
                            )
                        )

                        assertTrue("$label had collisions: ${res.collisions}", res.collisions.isEmpty())
                        assertTrue("$label had path timeouts: ${res.pathTimeouts}", res.pathTimeouts.isEmpty())
                        assertTrue("$label did not finish before 30s (t=${res.completionTimeSec}s)", res.finishedBefore30Sec)
                        assertTrue("$label did not park cleanly", res.parkedCleanly)

                        val expectedShots = when (strategy) {
                            QuickStrategy.ONE_CYCLE -> 1
                            QuickStrategy.TWO_CYCLE -> 2
                            QuickStrategy.THREE_CYCLE -> 3
                            QuickStrategy.FOUR_CYCLE -> 4
                            QuickStrategy.CUSTOM -> 1
                        }
                        assertEquals("$label should complete all $expectedShots shots", expectedShots, res.shotsCompleted)
                    }
                }
            }
        }

        println("=== QUICK MODE PRESET CLOSED-LOOP SIMULATION SUMMARY ($totalRuns runs) ===")
        summaryLines.forEach { println("  $it") }
    }
}
