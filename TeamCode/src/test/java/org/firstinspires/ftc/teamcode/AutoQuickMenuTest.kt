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
        assertEquals("PARK SIDE", cfg.cycle2.side.toFieldSideName(AllianceColor.BLUE))
        assertEquals("PARK SIDE", cfg.cycle3.side.toFieldSideName(AllianceColor.BLUE))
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

            // Garden Side start: C1 tips Hive immediately -> C2, C3, C4 all default to opposite (PARK SIDE)
            assertEquals("PARK SIDE", cfgGdnStart.cycle2.side.toFieldSideName(alliance))
            assertEquals("PARK SIDE", cfgGdnStart.cycle3.side.toFieldSideName(alliance))
            assertEquals("PARK SIDE", cfgGdnStart.cycle4.side.toFieldSideName(alliance))

            // 3-CYCLE + FLOWERS_FIRST from PARK_SIDE -> Park Flw -> Garden Flw (starts with nearest flower!)
            val cfgParkStart = AutoConfig(
                alliance = alliance,
                startSide = StartSide.parkSideFor(alliance)
            )
            AutoQuickMenu.applyPreset(cfgParkStart, QuickStrategy.THREE_CYCLE, QuickPriority.FLOWERS_FIRST)
            assertEquals(parkFlower, cfgParkStart.cycle2.target)
            assertEquals(gdnFlower, cfgParkStart.cycle3.target)
            assertEquals(PickupTarget.NONE, cfgParkStart.cycle4.target)
            // Park Side start: 2 cycles (C1 + C2) required before tip -> C2 stays on PARK SIDE, C3 & C4 go to GARDEN SIDE!
            assertEquals("PARK SIDE", cfgParkStart.cycle2.side.toFieldSideName(alliance))
            assertEquals("GARDEN SIDE", cfgParkStart.cycle3.side.toFieldSideName(alliance))
            assertEquals("GARDEN SIDE", cfgParkStart.cycle4.side.toFieldSideName(alliance))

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
            assertEquals("PARK SIDE", cfgParkStart.cycle2.side.toFieldSideName(alliance))
            assertEquals("GARDEN SIDE", cfgParkStart.cycle3.side.toFieldSideName(alliance))
            assertEquals("GARDEN SIDE", cfgParkStart.cycle4.side.toFieldSideName(alliance))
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

    @Test
    fun aprilTagStartPoseDetectorIdentifiesAllEightStartsWithinRealLimelightFovAndHandlesLatchAndOverrides() {
        val mount = AprilTagAimOptimizer.CameraMount(
            offsetRightInches = -3.25,
            offsetForwardInches = -4.0,
            heightInches = 15.5,
            pitchUpDegrees = 30.0
        )

        // Realistic pinhole camera simulator enforcing Limelight 3A's ±31.65° HFOV and ±24.85° VFOV
        fun simulateVisibleHiveTagsFromPose(
            robotX: Double,
            robotY: Double,
            robotHeadingDeg: Double,
            redAudUp: Boolean = true,
            blueFarUp: Boolean = true
        ): List<AprilTagAimOptimizer.RawFiducialSample> {
            val hRad = Math.toRadians(robotHeadingDeg)
            val fwdX = kotlin.math.cos(hRad)
            val fwdY = kotlin.math.sin(hRad)
            // Robot-right unit vector (90° CW from forward)
            val rightX = kotlin.math.sin(hRad)
            val rightY = -kotlin.math.cos(hRad)

            val samples = mutableListOf<AprilTagAimOptimizer.RawFiducialSample>()
            for (faceGroup in 0..3) {
                val isAudienceFace = (faceGroup == 1 || faceGroup == 2)
                // Only front-facing tags are visible from each side of the field
                if (isAudienceFace && robotY > 72.0) continue
                if (!isAudienceFace && robotY < 72.0) continue

                val state = when (faceGroup) {
                    1 -> if (redAudUp) HiveCellState.TIPPED_UP else HiveCellState.TIPPED_DOWN
                    0 -> if (redAudUp) HiveCellState.TIPPED_DOWN else HiveCellState.TIPPED_UP
                    3 -> if (blueFarUp) HiveCellState.TIPPED_UP else HiveCellState.TIPPED_DOWN
                    else -> if (blueFarUp) HiveCellState.TIPPED_DOWN else HiveCellState.TIPPED_UP
                }
                val tagHeight = if (state == HiveCellState.TIPPED_UP) 49.0 else 35.5
                val (cellX, cellY) = AprilTagAimOptimizer.getHiveFaceCenterPedroXY(faceGroup, state, 27.0)!!
                val firstId = 30 + faceGroup * 4

                for (id in firstId..(firstId + 3)) {
                    // When viewing an upright face from the wall, +right shift to cell center means tag sits -shift right
                    val shiftRightToCenter = AprilTagAimOptimizer.tagToCellCenterRightInches(id)
                    val tagX = cellX - shiftRightToCenter * rightX
                    val tagY = cellY - shiftRightToCenter * rightY

                    val dx = tagX - robotX
                    val dy = tagY - robotY
                    val robotFwd = dx * fwdX + dy * fwdY
                    val robotRight = dx * rightX + dy * rightY

                    val camRight = robotRight - mount.offsetRightInches
                    val camHorizFwd = robotFwd - mount.offsetForwardInches
                    if (camHorizFwd <= 5.0) continue
                    val camDeltaUp = tagHeight - mount.heightInches

                    val pRad = Math.toRadians(mount.pitchUpDegrees)
                    val camZ = camHorizFwd * kotlin.math.cos(pRad) + camDeltaUp * kotlin.math.sin(pRad)
                    val camY = camHorizFwd * kotlin.math.sin(pRad) - camDeltaUp * kotlin.math.cos(pRad)
                    val camX = camRight
                    if (camZ <= 5.0) continue

                    val tx2d = Math.toDegrees(kotlin.math.atan2(camX, camZ))
                    val ty2d = Math.toDegrees(kotlin.math.atan2(-camY, camZ))
                    // Strictly enforce physical Limelight 3A FOV (±31.65° horizontal, ±24.85° vertical)
                    if (kotlin.math.abs(tx2d) <= 31.65 && kotlin.math.abs(ty2d) <= 24.85) {
                        samples.add(
                            AprilTagAimOptimizer.RawFiducialSample(
                                id = id,
                                tx2dDegrees = tx2d,
                                ty2dDegrees = ty2d,
                                targetArea = 1.5,
                                camXInches = camX,
                                camYInches = camY,
                                camZInches = camZ
                            )
                        )
                    }
                }
            }
            return samples
        }

        data class ExpectedSlot(val code: String, val alliance: AllianceColor, val side: StartSide, val shoot: ShootPos)
        val allEight = listOf(
            ExpectedSlot("R1", AllianceColor.RED, StartSide.AUDIENCE, ShootPos.ANGLED),
            ExpectedSlot("R2", AllianceColor.RED, StartSide.AUDIENCE, ShootPos.STRAIGHT),
            ExpectedSlot("R3", AllianceColor.RED, StartSide.FAR_SIDE, ShootPos.ANGLED),
            ExpectedSlot("R4", AllianceColor.RED, StartSide.FAR_SIDE, ShootPos.STRAIGHT),
            ExpectedSlot("B1", AllianceColor.BLUE, StartSide.AUDIENCE, ShootPos.STRAIGHT),
            ExpectedSlot("B2", AllianceColor.BLUE, StartSide.AUDIENCE, ShootPos.ANGLED),
            ExpectedSlot("B3", AllianceColor.BLUE, StartSide.FAR_SIDE, ShootPos.STRAIGHT),
            ExpectedSlot("B4", AllianceColor.BLUE, StartSide.FAR_SIDE, ShootPos.ANGLED)
        )

        // 1. Verify all 8 starting positions (including +1.1" off-seam placement and TIPPED_DOWN cells)
        for (exp in allEight) {
            val canonical = AutoRoutePlanner.getStartPose(exp.alliance, exp.side, exp.shoot)
            val actualX = canonical.x() + 1.1 // Slight real-world placement offset from seam
            val samples = simulateVisibleHiveTagsFromPose(
                robotX = actualX,
                robotY = canonical.y(),
                robotHeadingDeg = Math.toDegrees(canonical.heading())
            )
            assertTrue("Slot ${exp.code} must see >= 3 tags in Limelight 3A FOV (saw ${samples.size})", samples.size >= 3)

            val det = AprilTagStartPoseDetector.detectFromSamples(samples, mount = mount, lockedAlliance = null)
            org.junit.Assert.assertNotNull("Slot ${exp.code} must auto-detect cleanly", det)
            assertEquals(exp.code, det!!.slotCode)
            assertEquals(exp.alliance, det.alliance)
            assertEquals(exp.side, det.startSide)
            assertEquals(exp.shoot, det.shootPos)
            assertEquals("Measured X at ${exp.code}", actualX, det.measuredXInches, 0.35)
            assertEquals("Refined pose X must track +1.1\" offset", actualX, det.refinedPose.x(), 0.35)
            assertFalse(det.wrongAllianceWarning)

            val label = det.toAllianceRelativeLabel()
            assertFalse("Label must never leak AUDIENCE: $label", label.contains("AUDIENCE"))
            assertFalse("Label must never leak FAR_SIDE: $label", label.contains("FAR_SIDE"))
            assertTrue(label.contains("GARDEN SIDE") || label.contains("PARK SIDE"))
        }

        // 2. Verify 3-frame latch confirmation, referee occlusion hold, and Quick preset re-sync
        val latch = AprilTagStartPoseDetector.StartPoseAutoLatch(confirmFrames = 3)
        val b4Pose = AutoRoutePlanner.getStartPose(AllianceColor.BLUE, StartSide.FAR_SIDE, ShootPos.ANGLED)
        val b4Samples = simulateVisibleHiveTagsFromPose(b4Pose.x(), b4Pose.y(), Math.toDegrees(b4Pose.heading()))
        val b4Det = AprilTagStartPoseDetector.detectFromSamples(b4Samples, mount = mount)!!

        assertFalse(latch.update(b4Det, 100.0))
        assertFalse("Duplicate timestamp must not advance confirmation count", latch.update(b4Det, 100.0))
        assertFalse(latch.update(b4Det, 133.0))
        assertTrue("3rd distinct frame must latch B4", latch.update(b4Det, 166.0))
        assertEquals("B4", latch.latchedDetection?.slotCode)
        assertTrue(latch.isLiveVisible)

        // Referee steps in front of camera (null detection) -> latch MUST hold B4!
        assertFalse(latch.update(null, 200.0))
        assertFalse(latch.isLiveVisible)
        assertEquals("B4", latch.latchedDetection?.slotCode)

        // Apply latched B4 to a RED 3-CYCLE FLOWERS_FIRST config -> switches to BLUE GARDEN SIDE & remaps flowers!
        val cfg = AutoConfig(
            alliance = AllianceColor.RED,
            startSide = StartSide.parkSideFor(AllianceColor.RED),
            c1Shoot = ShootPos.STRAIGHT,
            parkTarget = ParkTarget.parkWallHalfFor(AllianceColor.RED)
        )
        AutoQuickMenu.applyPreset(cfg, QuickStrategy.THREE_CYCLE, QuickPriority.FLOWERS_FIRST)
        assertTrue(AprilTagStartPoseDetector.applyDetectionToConfig(cfg, latch.latchedDetection!!, lockedAlliance = null))
        assertEquals(AllianceColor.BLUE, cfg.alliance)
        assertEquals("GARDEN SIDE", cfg.startSide.toFieldSideName(AllianceColor.BLUE))
        assertEquals(ShootPos.ANGLED, cfg.c1Shoot)
        assertEquals("PARK WALL HALF", cfg.parkTarget.toFieldParkName(AllianceColor.BLUE))
        assertEquals(PickupTarget.BLUE_GARDEN_SIDE, cfg.cycle2.target)
        assertEquals(PickupTarget.BLUE_PARK_SIDE, cfg.cycle3.target)

        // 3. Locked RED Auto placed on BLUE B4 spot raises wrongAllianceWarning without corrupting RED config
        val wrongSideDet = AprilTagStartPoseDetector.detectFromSamples(b4Samples, mount = mount, lockedAlliance = AllianceColor.RED)!!
        assertTrue("Placing robot on Blue wall in Red Auto must raise warning", wrongSideDet.wrongAllianceWarning)

        // 4. Manual D-Pad edit on Start Side or Shoot Pos triggers onManualStartOverride
        var manualTriggered = false
        val entries = AutoQuickMenu.buildEntries(
            config = cfg,
            lockedAlliance = AllianceColor.BLUE,
            menuMode = AutoMenuMode.QUICK,
            preferredPriority = QuickPriority.FLOWERS_FIRST,
            onManualStartOverride = { manualTriggered = true },
            onPriorityChanged = {}
        )
        entries.first { it.label == "Start Side" }.onNext()
        assertTrue("Manual D-Pad change on Start Side must disable auto-detect override", manualTriggered)
    }
}
