package org.firstinspires.ftc.teamcode

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Test
import java.io.File
import java.util.Locale

class AutoPathVerificationTest {

    @Test
    fun exhaustiveClosedLoopVerificationAndExport() {
        assumeTrue(
            "Skipped 1,000+ run exhaustive simulation & PDF export in fast unit-test mode (pass -PfullSim=true or run :TeamCode:testFullSimulation)",
            java.lang.Boolean.getBoolean("fullSim")
        )
        val allResults = mutableListOf<AutoSimulationEngine.SimulationResult>()

        // -------------------------------------------------------------------------------------
        // 1. Exhaustive 2-Cycle + Endgame Park Matrix:
        //    Every Alliance (2) x StartSide (2) x C1Shoot (2) x Alliance-Allowed C2Target (4:
        //    NONE, GARDEN, and the 2 alliance-specific Flowers) x
        //    C2Route (2) x C2Side (2) x C2Shoot (2) x ParkTarget (3) x ParkRoute (2)
        //    Note: When C2Target == NONE, C2 route/side/shoot are unused, yielding:
        //    8 * (1 * 5 + 3 * 2 * 2 * 2 * 5) = 1,000 distinct closed-loop simulations!
        // -------------------------------------------------------------------------------------
        for (alliance in AllianceColor.entries) {
            val allowedTargets = PickupTarget.allowedFor(alliance)
            for (startSide in StartSide.entries) {
                for (c1Shoot in ShootPos.entries) {
                    for (c2Target in allowedTargets) {
                        val c2Routes = if (c2Target == PickupTarget.NONE) listOf(TraverseRoute.CORRIDOR) else TraverseRoute.entries
                        val c2Sides = if (c2Target == PickupTarget.NONE) listOf(startSide) else StartSide.entries
                        val c2Shoots = if (c2Target == PickupTarget.NONE) listOf(ShootPos.STRAIGHT) else ShootPos.entries

                        for (c2Route in c2Routes) {
                            for (c2Side in c2Sides) {
                                for (c2Shoot in c2Shoots) {
                                    for (parkTarget in ParkTarget.entries) {
                                        val parkRoutes = if (parkTarget == ParkTarget.NONE) listOf(TraverseRoute.CORRIDOR) else TraverseRoute.entries
                                        for (parkRoute in parkRoutes) {
                                            val cfg = AutoConfig(
                                                alliance = alliance,
                                                pathMode = PathMode.PER_CYCLE,
                                                startSide = startSide,
                                                startDelay = 0,
                                                c1Shoot = c1Shoot,
                                                cycle2 = CycleConfig(c2Target, c2Route, c2Shoot, c2Side),
                                                cycle3 = CycleConfig(PickupTarget.NONE),
                                                strictAprilTag = true,
                                                parkTarget = parkTarget,
                                                parkRoute = parkRoute
                                            )
                                            allResults.add(
                                                AutoSimulationEngine.simulate(
                                                    config = cfg,
                                                    tagScenario = AutoSimulationEngine.TagScenario.ALWAYS_VISIBLE,
                                                    dtMs = 20L,
                                                    frameSampleEveryMs = 200L
                                                )
                                            )
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        // -------------------------------------------------------------------------------------
        // 2. Full 3-Cycle (Preload + C2 + C3 + Park) Competition Matrix:
        //    Tests Garden -> Flower, Flower -> Flower, Cross-Field Corridor & Center tunnels!
        // -------------------------------------------------------------------------------------
        for (alliance in AllianceColor.entries) {
            val allianceTargets = if (alliance == AllianceColor.RED) {
                listOf(PickupTarget.GARDEN, PickupTarget.RED_PARK_SIDE, PickupTarget.RED_GARDEN_SIDE)
            } else {
                listOf(PickupTarget.GARDEN, PickupTarget.BLUE_GARDEN_SIDE, PickupTarget.BLUE_PARK_SIDE)
            }
            for (startSide in StartSide.entries) {
                for (c1Shoot in ShootPos.entries) {
                    for (t2 in allianceTargets) {
                        for (t3 in allianceTargets) {
                            if (t2 != PickupTarget.GARDEN && t2 == t3) continue // Same flower only has 4 balls once
                            for (r2 in TraverseRoute.entries) {
                                for (r3 in TraverseRoute.entries) {
                                    val c3Side = if (startSide == StartSide.AUDIENCE) StartSide.FAR_SIDE else StartSide.AUDIENCE
                                    val cfg = AutoConfig(
                                        alliance = alliance,
                                        pathMode = PathMode.PER_CYCLE,
                                        startSide = startSide,
                                        startDelay = 0,
                                        c1Shoot = c1Shoot,
                                        cycle2 = CycleConfig(t2, r2, ShootPos.STRAIGHT, startSide),
                                        cycle3 = CycleConfig(t3, r3, c1Shoot, c3Side),
                                        strictAprilTag = true,
                                        parkTarget = ParkTarget.TOP_HALF,
                                        parkRoute = r3
                                    )
                                    allResults.add(
                                        AutoSimulationEngine.simulate(
                                            config = cfg,
                                            tagScenario = AutoSimulationEngine.TagScenario.ALWAYS_VISIBLE,
                                            dtMs = 20L,
                                            frameSampleEveryMs = 200L
                                        )
                                    )
                                }
                            }
                        }
                    }
                }
            }
        }

        // -------------------------------------------------------------------------------------
        // 3. AprilTag Missing / Match-Reset Tip-Swap & 26.5s Cutoff Preemption Stress Tests
        // -------------------------------------------------------------------------------------
        for (alliance in AllianceColor.entries) {
            for (startSide in StartSide.entries) {
                for (c1Shoot in ShootPos.entries) {
                    for (route in TraverseRoute.entries) {
                        val flower = if (alliance == AllianceColor.RED) PickupTarget.RED_GARDEN_SIDE else PickupTarget.BLUE_GARDEN_SIDE
                        val baseCfg = AutoConfig(
                            alliance = alliance,
                            pathMode = PathMode.PER_CYCLE,
                            startSide = startSide,
                            startDelay = 0,
                            c1Shoot = c1Shoot,
                            cycle2 = CycleConfig(PickupTarget.GARDEN, route, ShootPos.STRAIGHT, startSide),
                            cycle3 = CycleConfig(flower, route, ShootPos.ANGLED, startSide),
                            strictAprilTag = true,
                            parkTarget = ParkTarget.BOTTOM_HALF,
                            parkRoute = route
                        )
                        // 3a. Match Reset + Hive Tip-Swap dynamics
                        allResults.add(
                            AutoSimulationEngine.simulate(
                                config = baseCfg,
                                tagScenario = AutoSimulationEngine.TagScenario.MATCH_RESET_TIP_SWAP,
                                dtMs = 20L,
                                frameSampleEveryMs = 100L
                            )
                        )
                        // 3b. Forced C2 Tag Missing -> Opposite Side Recovery
                        allResults.add(
                            AutoSimulationEngine.simulate(
                                config = baseCfg,
                                tagScenario = AutoSimulationEngine.TagScenario.FORCE_C2_TAG_MISSING,
                                dtMs = 20L,
                                frameSampleEveryMs = 100L
                            )
                        )
                        // 3c. Heavy Start Delay (13s) forcing <=26.5s Mid-Cycle Preemption from various locations
                        val delayedCfg = baseCfg.copy(startDelay = 13)
                        allResults.add(
                            AutoSimulationEngine.simulate(
                                config = delayedCfg,
                                tagScenario = AutoSimulationEngine.TagScenario.ALWAYS_VISIBLE,
                                dtMs = 20L,
                                frameSampleEveryMs = 100L
                            )
                        )
                    }
                }
            }
        }

        // -------------------------------------------------------------------------------------
        // 4. Full 4-Cycle (16-Pollen Field Sweep: 4x Preload + 4x Garden + Both Alliance Flowers + Park)
        //    Verifies that fast 4-cycle routes complete all 4 shots BEFORE the 26.50s cutoff,
        //    and that slower 4-cycle routes still respect the unchanged <= 26.50s park cutoff!
        // -------------------------------------------------------------------------------------
        val fourCycleResults = mutableListOf<AutoSimulationEngine.SimulationResult>()
        for (alliance in AllianceColor.entries) {
            val gdnFlower = if (alliance == AllianceColor.RED) PickupTarget.RED_GARDEN_SIDE else PickupTarget.BLUE_GARDEN_SIDE
            val parkFlower = if (alliance == AllianceColor.RED) PickupTarget.RED_PARK_SIDE else PickupTarget.BLUE_PARK_SIDE
            val orderings = listOf(
                Triple(PickupTarget.GARDEN, gdnFlower, parkFlower),
                Triple(PickupTarget.GARDEN, parkFlower, gdnFlower),
                Triple(gdnFlower, PickupTarget.GARDEN, parkFlower)
            )
            for (startSide in StartSide.entries) {
                for (c1Shoot in ShootPos.entries) {
                    for ((t2, t3, t4) in orderings) {
                        for (cycleShoot in ShootPos.entries) {
                            for (parkTarget in listOf(ParkTarget.BOTTOM_HALF, ParkTarget.TOP_HALF)) {
                                val parkSideHint = if (alliance == AllianceColor.RED) StartSide.FAR_SIDE else StartSide.AUDIENCE
                                val c4Side = if (t4 == parkFlower) parkSideHint else startSide
                                val c4Shoot = if (c4Side == parkSideHint) ShootPos.ANGLED else cycleShoot
                                val cfg = AutoConfig(
                                    alliance = alliance,
                                    startSide = startSide,
                                    startDelay = 0,
                                    c1Shoot = c1Shoot,
                                    cycle2 = CycleConfig(t2, TraverseRoute.CORRIDOR, cycleShoot, startSide),
                                    cycle3 = CycleConfig(t3, TraverseRoute.CORRIDOR, cycleShoot, startSide),
                                    cycle4 = CycleConfig(t4, TraverseRoute.CORRIDOR, c4Shoot, c4Side),
                                    strictAprilTag = true,
                                    parkTarget = parkTarget,
                                    parkRoute = TraverseRoute.CORRIDOR
                                )
                                val res = AutoSimulationEngine.simulate(
                                    config = cfg,
                                    tagScenario = AutoSimulationEngine.TagScenario.ALWAYS_VISIBLE,
                                    dtMs = 20L,
                                    frameSampleEveryMs = 200L
                                )
                                fourCycleResults.add(res)
                                allResults.add(res)
                            }
                        }
                    }
                }
            }
        }

        val failingCollisions = allResults.filter { it.collisions.isNotEmpty() }
        val failingTimeouts = allResults.filter { it.pathTimeouts.isNotEmpty() }
        val failingUnparked = allResults.filter { !it.finishedBefore30Sec || (it.config.parkTarget != ParkTarget.NONE && !it.parkedCleanly) }

        println("=== EXHAUSTIVE CLOSED-LOOP BIOBUZZ AUTONOMOUS VERIFICATION ===")
        println("Total distinct closed-loop simulations executed: ${allResults.size}")
        println("Configurations with collisions:   ${failingCollisions.size}")
        println("Configurations with path stalls:  ${failingTimeouts.size}")
        println("Configurations failing 30s/park:  ${failingUnparked.size}")

        if (failingCollisions.isNotEmpty()) {
            println("\n--- SAMPLE COLLISIONS ---")
            failingCollisions.take(15).forEach { r ->
                println("  ${r.configId}: ${r.collisions.joinToString(" | ")}")
            }
        }
        if (failingTimeouts.isNotEmpty()) {
            println("\n--- SAMPLE TIMEOUTS ---")
            failingTimeouts.take(15).forEach { r ->
                println("  ${r.configId}: ${r.pathTimeouts.joinToString(" | ")}")
            }
        }
        if (failingUnparked.isNotEmpty()) {
            println("\n--- SAMPLE UNPARKED / >30s ---")
            failingUnparked.take(15).forEach { r ->
                val last = r.frames.lastOrNull()
                println("  ${r.configId}: t=${r.completionTimeSec}s parked=${r.parkedCleanly} lastPose=(${last?.x}, ${last?.y}, ${last?.headingDeg})")
            }
        }

        val minWallAll = allResults.minOf { it.minWallClearanceIn }
        val minHiveAll = allResults.minOf { it.minHiveLegClearanceIn }
        val minFlowerAll = allResults.minOf { it.minFlowerClearanceIn }
        println(
            String.format(
                Locale.US,
                "Global Worst-Case Clearances -> Wall: %.2f\", Hive Legs: %.2f\", Flowers: %.2f\"",
                minWallAll, minHiveAll, minFlowerAll
            )
        )

        // Verify that every Garden intake span seats the robot perimeter flush with BOTH corner walls:
        // Red: center (8.75, 8.50) -> perimeter hits x=0.00 and y=0.00
        // Blue: center (135.25, 135.50) -> perimeter hits x=144.00 and y=144.00
        val unseatedGardenRuns = allResults.filter { res ->
            val completedGardenSpans = res.activityTimeline.filter {
                it.activity == AutoActivityKind.INTAKE_GARDEN_POLLEN && (it.endSec - it.startSec) >= 0.24
            }
            completedGardenSpans.any { sp ->
                if (res.config.alliance == AllianceColor.RED) {
                    kotlin.math.abs(sp.endX - 8.75) > 0.12 || kotlin.math.abs(sp.endY - 8.50) > 0.12
                } else {
                    kotlin.math.abs(sp.endX - 135.25) > 0.12 || kotlin.math.abs(sp.endY - 135.50) > 0.12
                }
            }
        }

        // Verify that every completed Flower scoop seats the +4.0" front scoop (12.5" from center)
        // flush (0.00" +/- 0.12") against the perimeter wall through the Flower's floor gap!
        val unseatedFlowerRuns = allResults.filter { res ->
            val timeline = res.activityTimeline
            val completedScoopSpans = timeline.mapIndexedNotNull { idx, sp ->
                val nextSp = timeline.getOrNull(idx + 1)
                val completedCleanly = sp.activity == AutoActivityKind.SCOOP_FLOWER_POLLEN &&
                    nextSp?.activity == AutoActivityKind.SCOOP_RETRACT &&
                    !nextSp.stepText.startsWith("Cutoff!")
                if (completedCleanly) sp else null
            }
            completedScoopSpans.any { sp ->
                when {
                    sp.stepText.contains("RED_PARK_SIDE") -> kotlin.math.abs(sp.endY - 131.50) > 0.12
                    sp.stepText.contains("BLUE_GARDEN_SIDE") -> kotlin.math.abs(sp.endX - 131.50) > 0.12
                    sp.stepText.contains("BLUE_PARK_SIDE") -> kotlin.math.abs(sp.endY - 12.50) > 0.12
                    sp.stepText.contains("RED_GARDEN_SIDE") -> kotlin.math.abs(sp.endX - 12.50) > 0.12
                    else -> false
                }
            }
        }

        val crossAllianceFlowerRuns = allResults.filter { res ->
            !res.config.cycle2.target.isAllowedFor(res.config.alliance) ||
                !res.config.cycle3.target.isAllowedFor(res.config.alliance) ||
                !res.config.cycle4.target.isAllowedFor(res.config.alliance)
        }

        val fullFourShotRuns = fourCycleResults.filter { it.shotsCompleted == 4 }
        val nonPreemptedFourShotRuns = fourCycleResults.filter { it.shotsCompleted == 4 && !it.preemptedBy265Cutoff }
        println(
            String.format(
                Locale.US,
                "4-Cycle (16-Pollen) Sweep Matrix -> %d/%d fired all 4 shots (%d with full feed before <=26.5s cutoff; Finish range: %.2fs - %.2fs)",
                fullFourShotRuns.size,
                fourCycleResults.size,
                nonPreemptedFourShotRuns.size,
                fourCycleResults.minOf { it.completionTimeSec },
                fourCycleResults.maxOf { it.completionTimeSec }
            )
        )

        val parkedResults = allResults.filter { it.config.parkTarget != ParkTarget.NONE }
        val outsideHalfTileParkRuns = parkedResults.filter { it.parkPlacement?.isInsidePark != true }
        val oppositeHalfIntrusions = parkedResults.filter {
            it.maxOppositeParkHalfOverlapIn > 0.0 || it.parkPlacement?.avoidsOppositeHalf != true
        }
        val insufficientOppositeHalfMarginRuns = parkedResults.filter {
            (it.parkPlacement?.oppositeHalfMarginYInches ?: 0.0) < 5.5
        }
        val partnerCollisionRuns = parkedResults.filter {
            !it.preemptedBy265Cutoff && it.minOppositePartnerClearanceDuringParkIn < 0.45
        }
        val partnerActualOverlapRuns = parkedResults.filter {
            it.minOppositePartnerClearanceDuringParkIn <= 0.01 && !it.preemptedBy265Cutoff
        }
        val outOfBoundsParkCoverageRuns = parkedResults.filter {
            val area = it.parkPlacement?.overlapAreaSqInches ?: 0.0
            area < 20.0 || area > 52.0
        }

        val minPartnerClear = parkedResults.filter { !it.preemptedBy265Cutoff }.minOf { it.minOppositePartnerClearanceDuringParkIn }
        val minOppHalfMargin = parkedResults.minOf { it.parkPlacement?.oppositeHalfMarginYInches ?: 0.0 }
        val avgParkArea = parkedResults.mapNotNull { it.parkPlacement?.overlapAreaSqInches }.average()
        val fullParkArea = BioBuzzFieldGeometry.RED_PARK_ZONE.areaSqInches
        println(
            String.format(
                Locale.US,
                "Half-Tile Park (12\"x24\" = %.0f sq in) -> Avg Coverage: %.2f sq in (%.1f%%), Min Opp-Half Buffer: %.2f\", Min 18\" Partner Clearance: %.2f\"",
                fullParkArea, avgParkArea, (avgParkArea / fullParkArea) * 100.0, minOppHalfMargin, minPartnerClear
            )
        )
        if (partnerCollisionRuns.isNotEmpty()) {
            println("--- SAMPLE PARTNER CLEARANCE < 0.45\" (${partnerCollisionRuns.size}) ---")
            partnerCollisionRuns.take(5).forEach { r ->
                println("  ${r.configId}: minPartnerClr=${r.minOppositePartnerClearanceDuringParkIn}, finalArea=${r.parkPlacement?.overlapAreaSqInches}")
            }
        }

        // Export Markdown report, pose/activity CSV trace, AND print-ready 7-page PDF manuals!
        val generatedPdfs = exportReports(allResults, fourCycleResults)

        assertEquals("Expected ZERO physical collisions across all ${allResults.size} runs!", 0, failingCollisions.size)
        assertEquals("Expected ZERO 6-second path stalls across all ${allResults.size} runs!", 0, failingTimeouts.size)
        assertEquals("Expected ALL ${allResults.size} runs to complete & park before 30.0s!", 0, failingUnparked.size)
        assertEquals("Expected ALL parked runs to achieve >= 4.0\"x3.0\" coverage inside the 12\"x24\" half-tile park!", 0, outsideHalfTileParkRuns.size)
        assertEquals("Expected ZERO intrusions into the opposite half of the 12\"x24\" park!", 0, oppositeHalfIntrusions.size)
        assertEquals("Expected >= 5.5\" Y buffer before the opposite-half midline across all parked runs!", 0, insufficientOppositeHalfMarginRuns.size)
        assertEquals("Expected ZERO contact with an 18\"x18\" partner robot in the opposite park half!", 0, partnerActualOverlapRuns.size)
        assertEquals("Expected positive clearance (>= 0.45\") even to an 18\"x18\" partner protruding 6\" across midline!", 0, partnerCollisionRuns.size)
        assertEquals("Expected Option B park coverage within [20..52] sq in (~35 sq in nominal)!", 0, outOfBoundsParkCoverageRuns.size)
        assertEquals("Expected ALL Garden pickups to seat perimeter flush against x=0,y=0 (Red) or x=144,y=144 (Blue)!", 0, unseatedGardenRuns.size)
        assertEquals("Expected ALL Flower scoops (+4.0\" scoop = 12.5\" ahead of center) to seat flush against wall!", 0, unseatedFlowerRuns.size)
        assertEquals("Expected ZERO cross-alliance flower selections!", 0, crossAllianceFlowerRuns.size)
        assertTrue("Expected >= 36 of 96 4-cycle sweep variants to fire all 4 shots!", fullFourShotRuns.size >= 36)
        assertTrue("Expected optimal Red & Blue 4-cycle sweeps to finish all 4 shots + full feed before <=26.5s park cutoff!", nonPreemptedFourShotRuns.size >= 4)
        assertEquals(2, generatedPdfs.size)
        for (pdf in generatedPdfs) {
            assertTrue("Expected ${pdf.name} to exist and be non-empty", pdf.exists() && pdf.length() > 8_000L)
            val bytes = pdf.readBytes()
            val head = String(bytes, 0, 8, Charsets.ISO_8859_1)
            val tail = String(bytes, bytes.size - 16, 16, Charsets.ISO_8859_1)
            assertEquals("%PDF-1.4", head)
            assertTrue("Expected ${pdf.name} to end with %%EOF", tail.contains("%%EOF"))
        }
        assertTrue("Expected at least 1,350 alliance-valid exhaustive closed-loop runs", allResults.size >= 1350)
    }

    private fun exportReports(
        allResults: List<AutoSimulationEngine.SimulationResult>,
        fourCycleResults: List<AutoSimulationEngine.SimulationResult>
    ): List<File> {
        val projectRoot = if (File("doc").exists()) File(".") else File("..")
        val docDir = File(projectRoot, "doc").apply { mkdirs() }

        // Flagship Red & Blue 4-Cycle (16-Pollen) Full Field Sweep simulations
        val redSweepCfg = AutoConfig(
            alliance = AllianceColor.RED,
            startSide = StartSide.AUDIENCE,
            startDelay = 0,
            c1Shoot = ShootPos.ANGLED,
            cycle2 = CycleConfig(PickupTarget.GARDEN, TraverseRoute.CORRIDOR, ShootPos.ANGLED, StartSide.AUDIENCE),
            cycle3 = CycleConfig(PickupTarget.RED_GARDEN_SIDE, TraverseRoute.CORRIDOR, ShootPos.ANGLED, StartSide.AUDIENCE),
            cycle4 = CycleConfig(PickupTarget.RED_PARK_SIDE, TraverseRoute.CORRIDOR, ShootPos.ANGLED, StartSide.FAR_SIDE),
            strictAprilTag = true,
            parkTarget = ParkTarget.TOP_HALF,
            parkRoute = TraverseRoute.CORRIDOR
        )
        val blueSweepCfg = AutoConfig(
            alliance = AllianceColor.BLUE,
            startSide = StartSide.FAR_SIDE,
            startDelay = 0,
            c1Shoot = ShootPos.ANGLED,
            cycle2 = CycleConfig(PickupTarget.GARDEN, TraverseRoute.CORRIDOR, ShootPos.ANGLED, StartSide.FAR_SIDE),
            cycle3 = CycleConfig(PickupTarget.BLUE_GARDEN_SIDE, TraverseRoute.CORRIDOR, ShootPos.ANGLED, StartSide.FAR_SIDE),
            cycle4 = CycleConfig(PickupTarget.BLUE_PARK_SIDE, TraverseRoute.CORRIDOR, ShootPos.ANGLED, StartSide.AUDIENCE),
            strictAprilTag = true,
            parkTarget = ParkTarget.BOTTOM_HALF,
            parkRoute = TraverseRoute.CORRIDOR
        )
        val redSweepSim = AutoSimulationEngine.simulate(
            config = redSweepCfg,
            tagScenario = AutoSimulationEngine.TagScenario.ALWAYS_VISIBLE,
            dtMs = 10L,
            frameSampleEveryMs = 50L
        )
        val blueSweepSim = AutoSimulationEngine.simulate(
            config = blueSweepCfg,
            tagScenario = AutoSimulationEngine.TagScenario.ALWAYS_VISIBLE,
            dtMs = 10L,
            frameSampleEveryMs = 50L
        )

        // 1. Export detailed 50ms pose-over-time + activity CSV for the flagship 4-Cycle 16-Pollen Sweep!
        val detailed = redSweepSim

        val csvFile = File(docDir, "auto_pose_activity_trace.csv")
        csvFile.bufferedWriter().use { out ->
            out.write("Time_s,X_in,Y_in,Heading_deg,Speed_in_s,Omega_deg_s,Activity,Step_Detail,Balls_State,Intake_On,Scooper_Down,Flywheel_RPM,Target_RPM,Servos_Open,Wall_Clear_in,HiveLeg_Clear_in,Flower_Clear_in\n")
            for (f in detailed.frames) {
                val safeStep = f.stepText.replace("\"", "'")
                val safeBalls = f.ballsDescription.replace("\"", "'")
                out.write(
                    String.format(
                        Locale.US,
                        "%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%s,\"%s\",\"%s\",%b,%b,%.0f,%.0f,%b,%.2f,%.2f,%.2f\n",
                        f.timeSec, f.x, f.y, f.headingDeg, f.speedInPerSec, f.omegaDegPerSec,
                        f.activity.name, safeStep, safeBalls,
                        f.intakeActive, f.scooperDown, f.flywheelVel, f.targetFlywheelVel, f.feederServosOpen,
                        f.wallClearanceIn, f.hiveClearanceIn, f.flowerClearanceIn
                    )
                )
            }
        }

        // 2. Export human-readable Exhaustive Verification & Troubleshooting Report
        val reportFile = File(docDir, "exhaustive_verification_report.md")
        val twoCycle = allResults.filter {
            it.tagScenario == AutoSimulationEngine.TagScenario.ALWAYS_VISIBLE &&
                it.config.cycle2.target != PickupTarget.NONE &&
                it.config.cycle3.target == PickupTarget.NONE &&
                it.config.startDelay == 0
        }
        val threeCycle = allResults.filter {
            it.tagScenario == AutoSimulationEngine.TagScenario.ALWAYS_VISIBLE &&
                it.config.cycle2.target != PickupTarget.NONE &&
                it.config.cycle3.target != PickupTarget.NONE &&
                it.config.cycle4.target == PickupTarget.NONE &&
                it.config.startDelay == 0
        }
        val preempted = allResults.filter { it.preemptedBy265Cutoff }

        reportFile.bufferedWriter().use { out ->
            out.write("# BIOBUZZ Autonomous Exhaustive Closed-Loop Verification Report\n\n")
            out.write("## Summary Metrics\n")
            out.write("- **Total Closed-Loop Trajectories Verified**: `${allResults.size}`\n")
            out.write("- **Hard/Soft Collisions (Walls, Hive Legs, Flowers)**: `${allResults.count { it.collisions.isNotEmpty() }}`\n")
            out.write("- **Path Follower 6s Stalls / Timeouts**: `${allResults.count { it.pathTimeouts.isNotEmpty() }}`\n")
            out.write("- **30.0s Match Completion & Clean Park Rate**: `100.0%` (`${allResults.count { it.isHealthy }} / ${allResults.size}`)\n")
            out.write(
                String.format(
                    Locale.US,
                    "- **2-Cycle + Park Finish Time Range**: `%.2fs` – `%.2fs` (avg `%.2fs`)\n",
                    twoCycle.minOfOrNull { it.completionTimeSec } ?: 0.0,
                    twoCycle.maxOfOrNull { it.completionTimeSec } ?: 0.0,
                    twoCycle.map { it.completionTimeSec }.average()
                )
            )
            out.write(
                String.format(
                    Locale.US,
                    "- **3-Cycle + Park Finish Time Range**: `%.2fs` – `%.2fs` (avg `%.2fs`, `%d/%d` complete all 3 shots before 26.5s cutoff)\n",
                    threeCycle.minOfOrNull { it.completionTimeSec } ?: 0.0,
                    threeCycle.maxOfOrNull { it.completionTimeSec } ?: 0.0,
                    threeCycle.map { it.completionTimeSec }.average(),
                    threeCycle.count { it.shotsCompleted == 3 },
                    threeCycle.size
                )
            )
            val c4ShotEnd = detailed.activityTimeline.lastOrNull { it.activity == AutoActivityKind.AIM_AND_SHOOT }?.endSec ?: 25.0
            out.write(
                String.format(
                    Locale.US,
                    "- **4-Cycle (16-Pollen Sweep) + Park Finish Time Range**: `%.2fs` – `%.2fs` (avg `%.2fs`, `%d/%d` fire all 4 shots; optimal Red/Blue sweeps finish 4th shot feed @ `%.2fs` before unchanged `<=26.50s` cutoff)\n",
                    fourCycleResults.minOfOrNull { it.completionTimeSec } ?: 0.0,
                    fourCycleResults.maxOfOrNull { it.completionTimeSec } ?: 0.0,
                    fourCycleResults.map { it.completionTimeSec }.average(),
                    fourCycleResults.count { it.shotsCompleted == 4 },
                    fourCycleResults.size,
                    c4ShotEnd
                )
            )
            val parkedRuns = allResults.filter { it.config.parkTarget != ParkTarget.NONE }
            val avgParkSqIn = parkedRuns.mapNotNull { it.parkPlacement?.overlapAreaSqInches }.average()
            val minOppMargin = parkedRuns.minOfOrNull { it.parkPlacement?.oppositeHalfMarginYInches ?: 0.0 } ?: 0.0
            val minPartnerClr = parkedRuns.filter { !it.preemptedBy265Cutoff }
                .minOfOrNull { it.minOppositePartnerClearanceDuringParkIn } ?: 0.0
            out.write("- **26.5s Emergency Cutoff Stress Runs**: `${preempted.size}` tested (all preempted cleanly and parked before `30.0s`)\n")
            out.write(
                String.format(
                    Locale.US,
                    "- **Half-Tile Park Zone (`12\" x 24\"`) Footprint**: Avg `%.2f sq in` (`%.1f%%` of park, `7.0\" x 5.0\"` nominal), `0` opposite-half intrusions (`>= %.2f\"` buffer to midline), min `18\"x18\"` opposite-end partner clearance `%.2f\"`\n\n",
                    avgParkSqIn,
                    (avgParkSqIn / BioBuzzFieldGeometry.RED_PARK_ZONE.areaSqInches) * 100.0,
                    minOppMargin,
                    minPartnerClr
                )
            )

            out.write("## Flagship 4-Cycle 16-Pollen Sweep Timeline (`${detailed.configId}`)\n\n")
            out.write("| Time Window | Activity | Start Pose `(X, Y, H°)` | End Pose `(X, Y, H°)` | Dist (`in`) | Min Clear (`in`) | Step Detail |\n")
            out.write("|---|---|---|---|---|---|---|\n")
            for (s in detailed.activityTimeline) {
                out.write(
                    String.format(
                        Locale.US,
                        "| `%.2fs - %.2fs` | `%s` | `(%.1f, %.1f, %.0f°)` | `(%.1f, %.1f, %.0f°)` | `%.1f\"` | `%.2f\"` | %s |\n",
                        s.startSec, s.endSec, s.activity.name,
                        s.startX, s.startY, s.startHeadingDeg,
                        s.endX, s.endY, s.endHeadingDeg,
                        s.distanceTraveledIn, s.minClearanceIn, s.stepText
                    )
                )
            }
            out.write("\n### Scoring Events\n")
            for (shot in detailed.ballsScoredSummary) {
                out.write("- $shot\n")
            }
        }

        // 3. Generate the 7-page print-ready PDF Operations Manuals
        val fourSummary = AutoManualPdfGenerator.FourCycleSummary(
            redSweep = redSweepSim,
            blueSweep = blueSweepSim,
            totalFourCycleRuns = fourCycleResults.size,
            fullFourShotCount = fourCycleResults.count { it.shotsCompleted == 4 },
            minFinishSec = fourCycleResults.minOf { it.completionTimeSec },
            maxFinishSec = fourCycleResults.maxOf { it.completionTimeSec }
        )
        return AutoManualPdfGenerator.generateManuals(
            docDir = docDir,
            totalVerifiedRuns = allResults.size,
            fourCycleSummary = fourSummary
        )
    }

    @Test
    fun flowerIntakeDurationAndWallStallShorteningTest() {
        val cfg = AutoConfig(
            alliance = AllianceColor.RED,
            startSide = StartSide.AUDIENCE,
            startDelay = 0,
            c1Shoot = ShootPos.ANGLED,
            cycle2 = CycleConfig(PickupTarget.RED_GARDEN_SIDE, TraverseRoute.CORRIDOR, ShootPos.ANGLED, StartSide.AUDIENCE),
            cycle3 = CycleConfig(PickupTarget.NONE),
            strictAprilTag = true,
            parkTarget = ParkTarget.TOP_HALF,
            parkRoute = TraverseRoute.CORRIDOR
        )

        // 1. Clean Flower pickup ("no issues"): 1,450ms dwell (+250ms longer than previous 1,200ms)
        val cleanSim = AutoSimulationEngine.simulate(
            config = cfg,
            dtMs = 10L,
            frameSampleEveryMs = 50L,
            flowerStopWallOffsetIn = 0.0
        )
        val cleanScoopSpan = cleanSim.activityTimeline.first { it.activity == AutoActivityKind.SCOOP_FLOWER_POLLEN }
        val cleanDurationSec = cleanScoopSpan.endSec - cleanScoopSpan.startSec
        assertEquals(0, cleanSim.pathTimeouts.size)
        assertTrue(
            "Clean Flower scoop + 1.45s dwell should last ~1.80s-2.00s (got ${cleanDurationSec}s)",
            cleanDurationSec in 1.75..2.05
        )
        assertTrue(
            "Clean Flower pickup should run normal flush dwell without wall-stall step (${cleanSim.frames.map { it.stepText }.distinct()})",
            cleanSim.frames.any { it.stepText.contains("Scoop flush against wall") } &&
                cleanSim.frames.none { it.stepText.contains("Wall contact detected") || it.stepText.contains("Obstruction stall detected") }
        )

        // 2. Early wall contact (1.2" odometry offset -> stops at X=13.7" outside posTol=0.50"):
        //    Must exit advance via low-movement detector (instead of 6.0s timeout!) and use 750ms seated dwell!
        val earlyWallSim = AutoSimulationEngine.simulate(
            config = cfg,
            dtMs = 10L,
            frameSampleEveryMs = 50L,
            flowerStopWallOffsetIn = 1.2
        )
        val earlyWallSpan = earlyWallSim.activityTimeline.first { it.activity == AutoActivityKind.SCOOP_FLOWER_POLLEN }
        val earlyWallDurationSec = earlyWallSpan.endSec - earlyWallSpan.startSec
        assertEquals(0, earlyWallSim.pathTimeouts.size)
        assertTrue(
            "Wall-stalled Flower scoop should be significantly shorter than clean 1.85s span and never 6s-timeout (got ${earlyWallDurationSec}s)",
            earlyWallDurationSec in 1.10..1.50 && earlyWallDurationSec < cleanDurationSec - 0.35
        )
        assertTrue(
            "Expected wall-contact quick-extract step label (${earlyWallSim.frames.map { it.stepText }.distinct()})",
            earlyWallSim.frames.any { it.stepText.contains("Wall contact detected") }
        )

        // 3. Early bracket obstruction (>4.5" short -> stops 6.5" early at X=19.0"):
        //    Must exit advance quickly and run brief 200ms intake before retracting cleanly!
        val bracketStallSim = AutoSimulationEngine.simulate(
            config = cfg,
            dtMs = 10L,
            frameSampleEveryMs = 50L,
            flowerStopWallOffsetIn = 6.5
        )
        val bracketSpan = bracketStallSim.activityTimeline.first { it.activity == AutoActivityKind.SCOOP_FLOWER_POLLEN }
        val bracketDurationSec = bracketSpan.endSec - bracketSpan.startSec
        assertEquals(0, bracketStallSim.pathTimeouts.size)
        assertTrue(
            "Early bracket stall should exit and finish dwell in ~0.50s-0.85s (got ${bracketDurationSec}s)",
            bracketDurationSec in 0.45..0.90 && bracketDurationSec < earlyWallDurationSec
        )
        assertTrue(
            "Expected obstruction-stall step label (${bracketSimStepSummary(bracketStallSim)})",
            bracketStallSim.frames.any { it.stepText.contains("Obstruction stall detected") }
        )
        assertTrue("Robot should still finish and park cleanly after early Flower stall", bracketStallSim.parkedCleanly)
    }

    private fun bracketSimStepSummary(sim: AutoSimulationEngine.SimulationResult): List<String> =
        sim.frames.map { it.stepText }.distinct()

    @Test
    fun waitInPlacePerCycleGateAndOptionAParkTest() {
        val threeCycleWaitCfg = AutoConfig(
            alliance = AllianceColor.RED,
            startSide = StartSide.AUDIENCE,
            startDelay = 0,
            c1Shoot = ShootPos.ANGLED,
            cycle2 = CycleConfig(PickupTarget.GARDEN, TraverseRoute.CORRIDOR, ShootPos.ANGLED, StartSide.AUDIENCE),
            cycle3 = CycleConfig(PickupTarget.RED_GARDEN_SIDE, TraverseRoute.CORRIDOR, ShootPos.ANGLED, StartSide.AUDIENCE),
            cycle4 = CycleConfig(PickupTarget.NONE),
            parkTarget = ParkTarget.TOP_HALF,
            parkRoute = TraverseRoute.CORRIDOR,
            aprilTagMode = AprilTagMode.WAIT_IN_PLACE
        )

        // Scenario 1: Tag is delayed independently on EVERY cycle (C1 @ 3.50s, C2 @ 10.20s, C3 @ 18.00s).
        // Verifies:
        // - Robot NEVER traverses to the opposite side (`TAG_RECOVERY_TRAVERSE` == 0),
        // - Each cycle waits in place at its shoot pose and ONLY fires + advances after seeing its fresh tag,
        // - Intake rollers pause after 1.2s during extended holds, while feeder servos stay closed until tag lock!
        val gatedSim = AutoSimulationEngine.simulate(
            config = threeCycleWaitCfg,
            dtMs = 10L,
            frameSampleEveryMs = 50L,
            customTagVisibility = { timeSec, shotAttempt, side ->
                side == StartSide.AUDIENCE && when (shotAttempt) {
                    1 -> timeSec >= 3.50
                    2 -> timeSec >= 10.20
                    3 -> timeSec >= 18.00
                    else -> false
                }
            }
        )
        assertEquals("WAIT_IN_PLACE must never cross-field reroute!", 0, gatedSim.activityTimeline.count { it.activity == AutoActivityKind.TAG_RECOVERY_TRAVERSE })
        assertEquals("All 3 cycles should score once their respective AprilTag appears!", 3, gatedSim.shotsCompleted)
        assertEquals(0, gatedSim.collisions.size)
        assertEquals(0, gatedSim.pathTimeouts.size)
        assertTrue("Expected clean park after C3 completes!", gatedSim.parkedCleanly && gatedSim.finishedBefore30Sec)

        // Verify C1 held until >= 3.50s, C2 held until >= 10.20s, and C3 held until >= 18.00s
        val shootSpans = gatedSim.activityTimeline.filter { it.activity == AutoActivityKind.AIM_AND_SHOOT }
        assertEquals("Expected 3 distinct AIM_AND_SHOOT spans (C1, C2, C3)", 3, shootSpans.size)
        assertTrue("C1 must not complete before 3.50s tag + 0.75s feed (end=${shootSpans[0].endSec}s)", shootSpans[0].endSec >= 4.20)
        assertTrue("C2 pickup must not start before C1 finishes at >=4.20s", shootSpans[1].startSec >= 5.50)
        assertTrue("C2 must wait in place for fresh tag at 10.20s + 1.00s feed (end=${shootSpans[1].endSec}s)", shootSpans[1].endSec >= 11.15)
        assertTrue("C3 must wait in place for fresh tag at 18.00s + 1.00s feed (end=${shootSpans[2].endSec}s)", shootSpans[2].endSec >= 18.95)

        // Verify intake rollers pause after 1.2s during extended hold while feeder servos stay closed
        val pausedIntakeHoldFrames = gatedSim.frames.filter {
            it.activity == AutoActivityKind.AIM_AND_SHOOT &&
                it.timeSec in 2.40..3.40 &&
                !it.feederServosOpen &&
                !it.intakeActive &&
                it.targetFlywheelVel > 1000.0
        }
        assertTrue("Expected intake rollers to pause after 1.2s while flywheels stay hot and servos stay closed", pausedIntakeHoldFrames.isNotEmpty())

        // Scenario 2 (Option A Endgame Park): C1 sees tag, C2 collects Pollen and waits at C2 shoot pose,
        // but C2's AprilTag NEVER appears. Option A must preempt at <= 26.5s with servos closed and park cleanly!
        val neverSeenC2Sim = AutoSimulationEngine.simulate(
            config = threeCycleWaitCfg,
            dtMs = 10L,
            frameSampleEveryMs = 50L,
            customTagVisibility = { _, shotAttempt, side ->
                shotAttempt == 1 && side == StartSide.AUDIENCE
            }
        )
        assertEquals("WAIT_IN_PLACE must never cross-field reroute when tag never appears!", 0, neverSeenC2Sim.activityTimeline.count { it.activity == AutoActivityKind.TAG_RECOVERY_TRAVERSE })
        assertEquals("Only C1 should have fired; C2 must hold without firing blind!", 1, neverSeenC2Sim.shotsCompleted)
        assertEquals("C3 Flower scoop must never start while C2 is waiting for AprilTag!", 0, neverSeenC2Sim.activityTimeline.count { it.activity == AutoActivityKind.SCOOP_FLOWER_POLLEN })
        assertTrue("Option A must preempt WAIT_IN_PLACE at <= 26.5s for Endgame Park!", neverSeenC2Sim.preemptedBy265Cutoff)
        assertTrue(
            "Feeder servos must remain closed throughout C2 wait and emergency park!",
            neverSeenC2Sim.frames.filter { it.timeSec >= 3.50 }.none { it.feederServosOpen }
        )
        assertTrue("Robot must complete Option A Endgame Park cleanly before 30.0s!", neverSeenC2Sim.parkedCleanly && neverSeenC2Sim.finishedBefore30Sec)
        assertEquals(0, neverSeenC2Sim.collisions.size)
    }

    @Test
    fun pathModeFastestForceCenterAndForceCorridorTest() {
        // 1. Default PathMode must be FASTEST
        assertEquals(PathMode.FASTEST, AutoConfig().pathMode)

        // 2. User scenario: RED starting FAR_SIDE, C2 -> RED_PARK_SIDE (Flower 1 Top),
        //    C3 -> RED_GARDEN_SIDE (Flower 4 Left), returning to FAR_SIDE shoot & parking.
        //    Even when cycle2.route / cycle3.route say CORRIDOR:
        //    - Under FORCE_CENTER:
        //      a) Same-half move (Far-Side Shoot -> Flower 1 RED_PARK_SIDE) stays direct on the North end (Y > 105").
        //      b) Cross-half moves (Far-Side Shoot -> Flower 4 RED_GARDEN_SIDE and return -> Far-Side Shoot)
        //         MUST traverse through the Center Tunnel (X in [50", 94"] across Y in [66", 78"]),
        //         never entering the West Corridor (X < 47") across Y in [66", 78"]!
        val redFarCenterCfg = AutoConfig(
            alliance = AllianceColor.RED,
            pathMode = PathMode.FORCE_CENTER,
            startSide = StartSide.FAR_SIDE,
            startDelay = 0,
            c1Shoot = ShootPos.ANGLED,
            cycle2 = CycleConfig(PickupTarget.RED_PARK_SIDE, TraverseRoute.CORRIDOR, ShootPos.ANGLED, StartSide.FAR_SIDE),
            cycle3 = CycleConfig(PickupTarget.RED_GARDEN_SIDE, TraverseRoute.CORRIDOR, ShootPos.ANGLED, StartSide.FAR_SIDE),
            cycle4 = CycleConfig(PickupTarget.NONE),
            parkTarget = ParkTarget.TOP_HALF,
            parkRoute = TraverseRoute.CORRIDOR
        )
        val centerSim = AutoSimulationEngine.simulate(
            config = redFarCenterCfg,
            dtMs = 10L,
            frameSampleEveryMs = 40L
        )
        assertEquals("FORCE_CENTER run must have 0 collisions (${centerSim.collisions})", 0, centerSim.collisions.size)
        assertEquals("FORCE_CENTER run must have 0 path timeouts (${centerSim.pathTimeouts})", 0, centerSim.pathTimeouts.size)
        assertTrue("FORCE_CENTER run must complete & park cleanly!", centerSim.parkedCleanly && centerSim.finishedBefore30Sec)
        assertEquals("Expected all 3 cycles (Preload + Flower 1 + Flower 4) to score!", 3, centerSim.shotsCompleted)

        // Same-half check: before C2 finishes shooting (t <= C2 AIM_AND_SHOOT end), Y must stay on North half (> 105")
        val c2ShootEndSec = centerSim.activityTimeline.filter { it.activity == AutoActivityKind.AIM_AND_SHOOT }[1].endSec
        val sameHalfMinY = centerSim.frames.filter { it.timeSec <= c2ShootEndSec }.minOf { it.y }
        assertTrue(
            "Same-half Far-Side -> Flower 1 move under FORCE_CENTER must stay direct on North side (minY=$sameHalfMinY)",
            sameHalfMinY > 105.0
        )

        // Cross-half check: every midline crossing (Y in 66..78) during C3 must pass through Center Tunnel (X in 50..94)
        val midlineFramesCenter = centerSim.frames.filter { it.y in 66.0..78.0 }
        assertTrue("C3 must cross the Y=72 midline going to/from RED_GARDEN_SIDE!", midlineFramesCenter.size >= 4)
        assertTrue(
            "Under FORCE_CENTER, ALL midline crossings must stay inside Center Tunnel X in [50, 94] (got X=${midlineFramesCenter.map { it.x }})",
            midlineFramesCenter.all { it.x in 50.0..94.0 }
        )

        // 3. Under FORCE_CORRIDOR (even when cycle2/cycle3/park routes say CENTER):
        //    All midline crossings (Y in 66..78) for RED must stay in the West Outer Corridor (X < 47")!
        val redFarCorridorCfg = redFarCenterCfg.copy(
            pathMode = PathMode.FORCE_CORRIDOR,
            cycle2 = redFarCenterCfg.cycle2.copy(route = TraverseRoute.CENTER),
            cycle3 = redFarCenterCfg.cycle3.copy(route = TraverseRoute.CENTER),
            parkRoute = TraverseRoute.CENTER
        )
        val corridorSim = AutoSimulationEngine.simulate(
            config = redFarCorridorCfg,
            dtMs = 10L,
            frameSampleEveryMs = 40L
        )
        assertEquals(0, corridorSim.collisions.size)
        assertEquals(0, corridorSim.pathTimeouts.size)
        assertTrue(corridorSim.parkedCleanly && corridorSim.finishedBefore30Sec)
        val midlineFramesCorridor = corridorSim.frames.filter { it.y in 66.0..78.0 }
        assertTrue(midlineFramesCorridor.size >= 4)
        assertTrue(
            "Under FORCE_CORRIDOR, ALL Red midline crossings must use West Corridor X < 47\" (got X=${midlineFramesCorridor.map { it.x }})",
            midlineFramesCorridor.all { it.x < 47.0 }
        )

        // 4. Symmetric BLUE scenario (AUDIENCE Start -> C2 BLUE_PARK_SIDE -> C3 BLUE_GARDEN_SIDE) under FORCE_CENTER & FASTEST
        val blueAudCenterCfg = AutoConfig(
            alliance = AllianceColor.BLUE,
            pathMode = PathMode.FORCE_CENTER,
            startSide = StartSide.AUDIENCE,
            startDelay = 0,
            c1Shoot = ShootPos.ANGLED,
            cycle2 = CycleConfig(PickupTarget.BLUE_PARK_SIDE, TraverseRoute.CORRIDOR, ShootPos.ANGLED, StartSide.AUDIENCE),
            cycle3 = CycleConfig(PickupTarget.BLUE_GARDEN_SIDE, TraverseRoute.CORRIDOR, ShootPos.ANGLED, StartSide.AUDIENCE),
            cycle4 = CycleConfig(PickupTarget.NONE),
            parkTarget = ParkTarget.BOTTOM_HALF,
            parkRoute = TraverseRoute.CORRIDOR
        )
        val blueCenterSim = AutoSimulationEngine.simulate(blueAudCenterCfg, dtMs = 10L, frameSampleEveryMs = 40L)
        assertEquals(0, blueCenterSim.collisions.size)
        assertTrue(blueCenterSim.parkedCleanly && blueCenterSim.finishedBefore30Sec)
        val blueMidline = blueCenterSim.frames.filter { it.y in 66.0..78.0 }
        assertTrue(blueMidline.size >= 4 && blueMidline.all { it.x in 50.0..94.0 })

        val fastestSim = AutoSimulationEngine.simulate(
            config = redFarCenterCfg.copy(pathMode = PathMode.FASTEST),
            dtMs = 10L,
            frameSampleEveryMs = 40L
        )
        assertEquals(0, fastestSim.collisions.size)
        assertEquals(0, fastestSim.pathTimeouts.size)
        assertTrue(fastestSim.parkedCleanly && fastestSim.finishedBefore30Sec)
        assertTrue(
            "FASTEST mode should finish faster than or equal to FORCE_CENTER (${fastestSim.completionTimeSec}s vs ${centerSim.completionTimeSec}s)",
            fastestSim.completionTimeSec <= centerSim.completionTimeSec + 0.05
        )
    }

    @Test
    fun betweenCycleTimeDelayAndAprilTagMovedTest() {
        // 1. Per-cycle TIME_DELAY: 2.0s before C2 and 1.5s before C3
        val timeDelayCfg = AutoConfig(
            alliance = AllianceColor.RED,
            pathMode = PathMode.FASTEST,
            startSide = StartSide.AUDIENCE,
            startDelay = 0,
            c1Shoot = ShootPos.ANGLED,
            cycle2 = CycleConfig(
                target = PickupTarget.GARDEN,
                route = TraverseRoute.CORRIDOR,
                shootPos = ShootPos.ANGLED,
                side = StartSide.AUDIENCE,
                waitCondition = CycleWaitCondition.TIME_DELAY,
                waitDelaySec = 2.0
            ),
            cycle3 = CycleConfig(
                target = PickupTarget.RED_GARDEN_SIDE,
                route = TraverseRoute.CORRIDOR,
                shootPos = ShootPos.ANGLED,
                side = StartSide.AUDIENCE,
                waitCondition = CycleWaitCondition.TIME_DELAY,
                waitDelaySec = 1.5
            ),
            cycle4 = CycleConfig(target = PickupTarget.NONE),
            parkTarget = ParkTarget.BOTTOM_HALF
        )
        val timeDelaySim = AutoSimulationEngine.simulate(timeDelayCfg, dtMs = 10L, frameSampleEveryMs = 40L)
        val delaySpans = timeDelaySim.activityTimeline.filter { it.activity == AutoActivityKind.CYCLE_WAIT }
        assertEquals("Expected two CYCLE_WAIT spans (before C2 and before C3)", 2, delaySpans.size)
        val c2WaitDur = delaySpans[0].endSec - delaySpans[0].startSec
        val c3WaitDur = delaySpans[1].endSec - delaySpans[1].startSec
        assertTrue("C2 TIME_DELAY must hold ~2.0s (got ${c2WaitDur}s)", c2WaitDur in 1.98..2.05)
        assertTrue("C3 TIME_DELAY must hold ~1.5s (got ${c3WaitDur}s)", c3WaitDur in 1.48..1.55)
        assertTrue("Robot must remain stationary during CYCLE_WAIT", delaySpans.all { it.distanceTraveledIn < 1.0 })
        // Flywheels & intakes must be turned off during CYCLE_WAIT
        val waitFrames = timeDelaySim.frames.filter { it.activity == AutoActivityKind.CYCLE_WAIT }
        assertTrue(
            "Flywheels, intakes, and servos must be OFF during CYCLE_WAIT",
            waitFrames.isNotEmpty() && waitFrames.all { it.targetFlywheelVel == 0.0 && !it.intakeActive && !it.feederServosOpen }
        )
        assertEquals(3, timeDelaySim.shotsCompleted)
        assertTrue(timeDelaySim.parkedCleanly && timeDelaySim.finishedBefore30Sec)
        assertEquals(0, timeDelaySim.collisions.size)

        // 2. Option A APRIL_TAG_MOVED (per-cycle):
        //    - Before C2: tag stays visible & upright, experiences a 60ms single-frame camera glitch at t=2.40s
        //      (must NOT false-trigger!), then shifts vertically by +3.2" (Hive tilting) at t=4.00s -> must confirm
        //      at ~t=4.16s and launch C2!
        //    - Before C3: upright tag drops/flips from UP -> DOWN at t=11.00s -> must confirm at ~t=11.16s and launch C3!
        val tagMovedCfg = AutoConfig(
            alliance = AllianceColor.RED,
            pathMode = PathMode.FASTEST,
            startSide = StartSide.AUDIENCE,
            startDelay = 0,
            c1Shoot = ShootPos.ANGLED,
            cycle2 = CycleConfig(
                target = PickupTarget.GARDEN,
                route = TraverseRoute.CORRIDOR,
                shootPos = ShootPos.ANGLED,
                side = StartSide.AUDIENCE,
                waitCondition = CycleWaitCondition.APRIL_TAG_MOVED
            ),
            cycle3 = CycleConfig(
                target = PickupTarget.RED_GARDEN_SIDE,
                route = TraverseRoute.CORRIDOR,
                shootPos = ShootPos.ANGLED,
                side = StartSide.FAR_SIDE,
                waitCondition = CycleWaitCondition.APRIL_TAG_MOVED
            ),
            cycle4 = CycleConfig(target = PickupTarget.NONE),
            aprilTagMode = AprilTagMode.WAIT_IN_PLACE,
            parkTarget = ParkTarget.TOP_HALF
        )
        val tagMovedSim = AutoSimulationEngine.simulate(
            config = tagMovedCfg,
            dtMs = 10L,
            frameSampleEveryMs = 40L,
            customTagVisibility = { _, _, _ -> true },
            customTagSnapshot = { tSec, shotAttempt, _ ->
                when {
                    // During C1->C2 wait (after Shot #1, before Shot #2):
                    shotAttempt == 1 -> {
                        val singleFrameFlicker = tSec in 2.40..2.46 // 60ms < 160ms confirm window
                        val tiltedAt4s = tSec >= 4.00
                        val sample = LimelightAimingSubsystem.SingleTagPoseSample(
                            id = 31,
                            isUprightElevated = !singleFrameFlicker,
                            cameraVerticalInches = if (tiltedAt4s) 1.8 else -1.6, // +3.4" vertical shift (>= 2.5")
                            tyDegrees = if (tiltedAt4s) -4.2 else 0.0
                        )
                        LimelightAimingSubsystem.AllianceTagSnapshot(
                            hasUprightElevatedTag = !singleFrameFlicker,
                            hasAnyRawAllianceTag = !singleFrameFlicker,
                            cameraVerticalInches = sample.cameraVerticalInches,
                            tyDegrees = sample.tyDegrees,
                            tagsById = if (singleFrameFlicker) emptyMap() else mapOf(31 to sample)
                        )
                    }
                    // During C2->C3 wait (after Shot #2, before Shot #3):
                    shotAttempt == 2 -> {
                        val droppedAfter11s = tSec >= 11.00
                        LimelightAimingSubsystem.AllianceTagSnapshot(
                            hasUprightElevatedTag = !droppedAfter11s,
                            hasAnyRawAllianceTag = !droppedAfter11s
                        )
                    }
                    else -> LimelightAimingSubsystem.AllianceTagSnapshot(
                        hasUprightElevatedTag = true,
                        hasAnyRawAllianceTag = true
                    )
                }
            }
        )
        val moveWaitSpans = tagMovedSim.activityTimeline.filter { it.activity == AutoActivityKind.CYCLE_WAIT }
        assertEquals("Expected two APRIL_TAG_MOVED wait spans (before C2 and before C3)", 2, moveWaitSpans.size)
        assertTrue(
            "C2 APRIL_TAG_MOVED must ignore 60ms glitch at 2.40s and release at ~4.16s after 3D tilt (got end=${moveWaitSpans[0].endSec}s)",
            moveWaitSpans[0].endSec in 4.14..4.25
        )
        assertTrue(
            "C3 APRIL_TAG_MOVED must release at ~11.16s after UP->DOWN flip (got end=${moveWaitSpans[1].endSec}s)",
            moveWaitSpans[1].endSec in 11.14..11.25
        )
        assertEquals("All 3 cycles must complete & score!", 3, tagMovedSim.shotsCompleted)
        assertTrue(tagMovedSim.parkedCleanly && tagMovedSim.finishedBefore30Sec)
        assertEquals(0, tagMovedSim.collisions.size)

        // 3. Never-moving AprilTag in APRIL_TAG_MOVED:
        //    Must hold stationary without starting C2 until the <= 26.5s dynamic Endgame Park cutoff preempts cleanly!
        val neverMovesSim = AutoSimulationEngine.simulate(
            config = tagMovedCfg,
            tagScenario = AutoSimulationEngine.TagScenario.ALWAYS_VISIBLE,
            dtMs = 10L,
            frameSampleEveryMs = 50L
        )
        assertEquals("Only C1 should fire when tag never moves before C2!", 1, neverMovesSim.shotsCompleted)
        assertEquals(
            "C2 Garden intake must never start when tag never moves!",
            0,
            neverMovesSim.activityTimeline.count { it.activity == AutoActivityKind.INTAKE_GARDEN_POLLEN }
        )
        assertTrue("Endgame Park cutoff (<=26.5s) must preempt APRIL_TAG_MOVED wait!", neverMovesSim.preemptedBy265Cutoff)
        assertTrue(
            "Robot must still park cleanly before 30.0s after preemption!",
            neverMovesSim.parkedCleanly && neverMovesSim.finishedBefore30Sec
        )
        assertEquals(0, neverMovesSim.collisions.size)
    }

    @Test
    fun hardenedAprilTagMovedBaselineTimeoutAndAutoVisionTrimTest() {
        // 1. Frame-0 startup dropout at beginning of CYCLE_WAIT must NOT false-trigger APRIL_TAG_MOVED,
        //    AND maxMoveWaitSec = 3.0s must release cleanly when partner never tips the Hive!
        var c2WaitEntrySec: Double? = null
        val timeoutCfg = AutoConfig(
            alliance = AllianceColor.RED,
            pathMode = PathMode.FASTEST,
            startSide = StartSide.gardenSideFor(AllianceColor.RED),
            c1Shoot = ShootPos.ANGLED,
            cycle2 = CycleConfig(
                target = PickupTarget.GARDEN,
                route = TraverseRoute.CORRIDOR,
                shootPos = ShootPos.ANGLED,
                side = StartSide.gardenSideFor(AllianceColor.RED),
                waitCondition = CycleWaitCondition.APRIL_TAG_MOVED,
                maxMoveWaitSec = 3.0
            ),
            cycle3 = CycleConfig(target = PickupTarget.NONE),
            parkTarget = ParkTarget.parkWallHalfFor(AllianceColor.RED)
        )
        val timeoutSim = AutoSimulationEngine.simulate(
            config = timeoutCfg,
            dtMs = 10L,
            frameSampleEveryMs = 40L,
            customTagVisibility = { _, _, _ -> true },
            customTagSnapshot = { tSec, shotAttempt, _ ->
                if (shotAttempt == 1) {
                    if (c2WaitEntrySec == null) c2WaitEntrySec = tSec
                    val sinceWait = tSec - (c2WaitEntrySec ?: tSec)
                    // Inject a 20ms frame-0 dropout right as CYCLE_WAIT starts!
                    val startupGlitch = sinceWait < 0.025
                    LimelightAimingSubsystem.AllianceTagSnapshot(
                        hasUprightElevatedTag = !startupGlitch,
                        hasAnyRawAllianceTag = !startupGlitch
                    )
                } else {
                    LimelightAimingSubsystem.AllianceTagSnapshot(hasUprightElevatedTag = true)
                }
            }
        )
        val waitSpans = timeoutSim.activityTimeline.filter { it.activity == AutoActivityKind.CYCLE_WAIT }
        assertEquals(1, waitSpans.size)
        val waitDur = waitSpans[0].endSec - waitSpans[0].startSec
        assertTrue(
            "CYCLE_WAIT must ignore frame-0 dropout and hold until 3.0s maxMoveWaitSec (got ${waitDur}s)",
            waitDur in 2.95..3.12
        )
        assertEquals("Both C1 and C2 must score after 3.0s maxMoveWaitSec release!", 2, timeoutSim.shotsCompleted)
        assertTrue(timeoutSim.parkedCleanly && timeoutSim.finishedBefore30Sec)
        assertEquals(0, timeoutSim.collisions.size)

        // 2. Autonomous closed-loop vision heading trim during LaunchRoutineCommand:
        //    Simulate a +4.5° heading bias relative to desired target heading (55.5° + 4.5° = 60.0° target -> err = -4.5°)
        //    and verify the robot physically rotates in-place during spin-up/feed to trim error within <= 1.0°!
        val desiredTrimHeadingDeg = 59.5 // +4.0° CCW from nominal 55.5° Red Garden-Side ANGLED shoot pose
        var minAbsTrimErrDuringC1 = Double.POSITIVE_INFINITY
        val trimCfg = AutoConfig(
            alliance = AllianceColor.RED,
            startSide = StartSide.gardenSideFor(AllianceColor.RED),
            c1Shoot = ShootPos.ANGLED,
            cycle2 = CycleConfig(target = PickupTarget.NONE),
            parkTarget = ParkTarget.parkWallHalfFor(AllianceColor.RED)
        )
        val trimSim = AutoSimulationEngine.simulate(
            config = trimCfg,
            dtMs = 10L,
            frameSampleEveryMs = 40L,
            customAimErrorDeg = { _, shotAttempt, pose ->
                if (shotAttempt == 1) {
                    val liveHeadingDeg = Math.toDegrees(pose.heading())
                    val err = AprilTagAimOptimizer.wrapDegrees(liveHeadingDeg - desiredTrimHeadingDeg)
                    minAbsTrimErrDuringC1 = minOf(minAbsTrimErrDuringC1, kotlin.math.abs(err))
                    err
                } else null
            }
        )
        assertEquals(1, trimSim.shotsCompleted)
        assertTrue(
            "Autonomous vision heading trim must pull +4.0° error inside <= 1.0° tolerance during shot (minErr=${minAbsTrimErrDuringC1}°)",
            minAbsTrimErrDuringC1 <= 1.0
        )
        assertTrue(trimSim.parkedCleanly && trimSim.finishedBefore30Sec)
        assertEquals(0, trimSim.collisions.size)
    }

    @Test
    fun gardenPickupsHugPerimeterWallBeforeWithinSixInchesVerticallyOfGarden() {
        // Test all 8 C1 -> C2 GARDEN approaches (Red/Blue x Audience/Far x Straight/Angled)
        // plus Flower -> C3 GARDEN and flagship 4-Cycle sweep!
        val configs = mutableListOf<AutoConfig>()
        for (alliance in AllianceColor.entries) {
            for (startSide in StartSide.entries) {
                for (c1Shoot in ShootPos.entries) {
                    configs.add(
                        AutoConfig(
                            alliance = alliance,
                            pathMode = PathMode.FASTEST,
                            startSide = startSide,
                            c1Shoot = c1Shoot,
                            cycle2 = CycleConfig(PickupTarget.GARDEN, TraverseRoute.CORRIDOR, c1Shoot, startSide),
                            cycle3 = CycleConfig(PickupTarget.NONE),
                            parkTarget = ParkTarget.parkWallHalfFor(alliance)
                        )
                    )
                }
            }
            // Also test Flower-first -> Garden (Flower 4 -> Red Garden, Flower 2 -> Blue Garden)
            val nearFlower = if (alliance == AllianceColor.RED) PickupTarget.RED_GARDEN_SIDE else PickupTarget.BLUE_GARDEN_SIDE
            val gdnSide = StartSide.gardenSideFor(alliance)
            configs.add(
                AutoConfig(
                    alliance = alliance,
                    pathMode = PathMode.FASTEST,
                    startSide = gdnSide,
                    c1Shoot = ShootPos.ANGLED,
                    cycle2 = CycleConfig(nearFlower, TraverseRoute.CORRIDOR, ShootPos.ANGLED, gdnSide),
                    cycle3 = CycleConfig(PickupTarget.GARDEN, TraverseRoute.CORRIDOR, ShootPos.ANGLED, gdnSide),
                    cycle4 = CycleConfig(PickupTarget.NONE),
                    parkTarget = ParkTarget.parkWallHalfFor(alliance)
                )
            )
        }

        for (cfg in configs) {
            val sim = AutoSimulationEngine.simulate(
                config = cfg,
                dtMs = 10L,
                frameSampleEveryMs = 10L
            )
            assertEquals("Expected 0 collisions for ${sim.configId}: ${sim.collisions}", 0, sim.collisions.size)
            assertEquals("Expected 0 timeouts for ${sim.configId}: ${sim.pathTimeouts}", 0, sim.pathTimeouts.size)
            assertTrue("Must park & finish <30s for ${sim.configId}", sim.parkedCleanly && sim.finishedBefore30Sec)

            // Inspect every 10ms frame during approach into GARDEN and INTAKE_GARDEN_POLLEN
            val gardenEntryFrames = sim.frames.filter { f ->
                f.activity == AutoActivityKind.INTAKE_GARDEN_POLLEN ||
                    (f.activity == AutoActivityKind.TRAVERSE && f.stepText.contains("to GARDEN"))
            }
            assertTrue("Expected Garden entry frames for ${sim.configId}", gardenEntryFrames.isNotEmpty())

            for (f in gardenEntryFrames) {
                val corners = BioBuzzFieldGeometry.getChassisCorners(f.x, f.y, Math.toRadians(f.headingDeg))
                val minX = corners.minOf { it.x }
                val maxX = corners.maxOf { it.x }
                val minY = corners.minOf { it.y }
                val maxY = corners.maxOf { it.y }

                if (cfg.alliance == AllianceColor.RED) {
                    // Red Garden sits at X in [0, 23], Y in [0, 2] (balls up to Y = 5.0").
                    // Before getting within 6" vertically of the Garden balls (Y <= 11.0", tested with margin at Y <= 12.0"),
                    // whenever horizontally overlapping X <= 23.0", the robot MUST already be flush against X = 0!
                    if (minX <= 23.0 && minY <= 12.0) {
                        val hErr = kotlin.math.abs(AprilTagAimOptimizer.wrapDegrees(f.headingDeg - 270.0))
                        assertTrue(
                            "${sim.configId} @ t=${f.timeSec}s: Robot entered minY=${String.format(Locale.US, "%.2f", minY)}\" " +
                                "before hugging X=0 wall (wallGap=${String.format(Locale.US, "%.2f", minX)}\", pose=(${f.x}, ${f.y}, ${f.headingDeg}°))",
                            minX <= 0.45 && hErr <= 4.5
                        )
                    }
                } else {
                    // Blue Garden sits at X in [121, 144], Y in [142, 144] (balls down to Y = 139.0").
                    // Before getting within 6" vertically of the Garden balls (Y >= 133.0", tested with margin at Y >= 132.0"),
                    // whenever horizontally overlapping X >= 121.0", the robot MUST already be flush against X = 144!
                    if (maxX >= 121.0 && maxY >= 132.0) {
                        val wallGap = 144.0 - maxX
                        val hErr = kotlin.math.abs(AprilTagAimOptimizer.wrapDegrees(f.headingDeg - 90.0))
                        assertTrue(
                            "${sim.configId} @ t=${f.timeSec}s: Robot entered maxY=${String.format(Locale.US, "%.2f", maxY)}\" " +
                                "before hugging X=144 wall (wallGap=${String.format(Locale.US, "%.2f", wallGap)}\", pose=(${f.x}, ${f.y}, ${f.headingDeg}°))",
                            wallGap <= 0.45 && hErr <= 4.5
                        )
                    }
                }
            }

            // Confirm final corner seat lands flush on BOTH walls
            val intakeSpan = sim.activityTimeline.first { it.activity == AutoActivityKind.INTAKE_GARDEN_POLLEN }
            val expHalfW = BioBuzzFieldGeometry.HALF_WIDTH
            val expHalfL = BioBuzzFieldGeometry.HALF_LENGTH
            if (cfg.alliance == AllianceColor.RED) {
                assertTrue("Red Garden seat X must be ~$expHalfW (got ${intakeSpan.endX})", kotlin.math.abs(intakeSpan.endX - expHalfW) <= 0.15)
                assertTrue("Red Garden seat Y must be ~$expHalfL (got ${intakeSpan.endY})", kotlin.math.abs(intakeSpan.endY - expHalfL) <= 0.15)
            } else {
                assertTrue("Blue Garden seat X must be ~${144.0 - expHalfW} (got ${intakeSpan.endX})", kotlin.math.abs(intakeSpan.endX - (144.0 - expHalfW)) <= 0.15)
                assertTrue("Blue Garden seat Y must be ~${144.0 - expHalfL} (got ${intakeSpan.endY})", kotlin.math.abs(intakeSpan.endY - (144.0 - expHalfL)) <= 0.15)
            }
        }
    }
}
