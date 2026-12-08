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
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin

class AprilTagAimOptimizerTest {

    private val mount = AprilTagAimOptimizer.CameraMount(
        offsetRightInches = -3.25,   // 3.25" LEFT of robot center
        offsetForwardInches = -4.0,  // 4.0" BACK from robot center
        heightInches = 15.5,
        pitchUpDegrees = 30.0
    )

    /**
     * Synthetic pinhole camera model for a camera mounted at [mount] (3.25" left, 4.0" back,
     * 15.5" high, pitched 30° upward) viewing a tag at `(robotRightIn, robotFwdIn, tagHeightIn)`.
     */
    private fun makeSampleFromRobotWorld(
        id: Int,
        robotRightIn: Double,
        robotFwdIn: Double,
        tagHeightIn: Double,
        rollDeg: Double = 0.0,
        pitchDeg: Double = 0.0,
        yawDeg: Double = 0.0,
        area: Double = 1.0
    ): AprilTagAimOptimizer.RawFiducialSample {
        // Vector from camera lens in horizontal robot-aligned frame
        val camRightIn = robotRightIn - mount.offsetRightInches
        val camHorizFwdIn = robotFwdIn - mount.offsetForwardInches
        val camDeltaUpIn = tagHeightIn - mount.heightInches

        // Rotate into Limelight tilted camera space (+Z along +30° optical axis, +Y down perpendicular)
        val p = Math.toRadians(mount.pitchUpDegrees)
        val camZIn = camHorizFwdIn * cos(p) + camDeltaUpIn * sin(p)
        val camYIn = camHorizFwdIn * sin(p) - camDeltaUpIn * cos(p)
        val camXIn = camRightIn
        val tx2dDeg = Math.toDegrees(atan2(camXIn, camZIn))

        return AprilTagAimOptimizer.RawFiducialSample(
            id = id,
            tx2dDegrees = tx2dDeg,
            targetArea = area,
            camXInches = camXIn,
            camYInches = camYIn,
            camZInches = camZIn,
            rollDegrees = rollDeg,
            pitchDegrees = pitchDeg,
            yawDegrees = yawDeg
        )
    }

    @Test
    fun pitchCorrectedHeightFilterWorksAtAllDistancesForElevatedFlatAndDroppedCells() {
        // Test close (25"), mid (60"), and far (110") distances
        for (distIn in listOf(25.0, 60.0, 110.0)) {
            val elevated = makeSampleFromRobotWorld(id = 31, robotRightIn = 0.0, robotFwdIn = distIn, tagHeightIn = 49.0)
            val flat = makeSampleFromRobotWorld(id = 31, robotRightIn = 0.0, robotFwdIn = distIn, tagHeightIn = 42.3)
            val dropped = makeSampleFromRobotWorld(id = 31, robotRightIn = 0.0, robotFwdIn = distIn, tagHeightIn = 36.0)

            val projElev = AprilTagAimOptimizer.projectTag(elevated, mount)
            val projFlat = AprilTagAimOptimizer.projectTag(flat, mount)
            val projDrop = AprilTagAimOptimizer.projectTag(dropped, mount)

            assertEquals("Elevated height @ $distIn\"", 49.0, projElev.tagHeightInches, 0.05)
            assertEquals("Flat height @ $distIn\"", 42.3, projFlat.tagHeightInches, 0.05)
            assertEquals("Dropped height @ $distIn\"", 36.0, projDrop.tagHeightInches, 0.05)

            assertTrue("Elevated tag must pass @ $distIn\"", projElev.isElevated)
            assertTrue("Flat tag must pass @ $distIn\"", projFlat.isElevated)
            assertFalse("Dropped tag must be rejected @ $distIn\"", projDrop.isElevated)
        }
    }

    @Test
    fun perIdCellCenterProjectionEliminatesStepJumpsAcrossAllFourHiveFaces() {
        val faces = listOf(30..33, 34..37, 38..41, 42..45)
        val cellCenterRightIn = 6.0 // Cell center is 6" to the right of robot center
        val cellCenterFwdIn = 60.0
        val expectedTxDeg = Math.toDegrees(atan2(cellCenterRightIn, cellCenterFwdIn))

        // Test both flat (42.3") and tipped-up (49.5", 30° pitch) Hive states
        for ((tagHeight, tagPitch) in listOf(42.3 to 0.0, 49.5 to 30.0)) {
            for (face in faces) {
                val ids = face.toList()
                // Place all 4 tags at their exact physical offsets around cellCenterRightIn
                val allFour = ids.map { id ->
                    val tagRightIn = cellCenterRightIn - AprilTagAimOptimizer.tagToCellCenterRightInches(id)
                    makeSampleFromRobotWorld(
                        id = id,
                        robotRightIn = tagRightIn,
                        robotFwdIn = cellCenterFwdIn,
                        tagHeightIn = tagHeight,
                        pitchDeg = tagPitch
                    )
                }

                val subsets = listOf(
                    allFour,
                    listOf(allFour[0]),                      // Only leftmost outer tag visible
                    listOf(allFour[3]),                      // Only rightmost outer tag visible
                    listOf(allFour[1], allFour[2]),          // Only inner 2 tags visible
                    listOf(allFour[0], allFour[1], allFour[2]) // Rightmost outer tag dropped
                )

                for (subset in subsets) {
                    val fused = AprilTagAimOptimizer.fuseCluster(
                        samples = subset,
                        filterRange = face,
                        ignoreUpsideDown = true,
                        mount = mount
                    )
                    assertNotNull("Subset ${subset.map { it.id }} should fuse cleanly", fused)
                    assertEquals(
                        "Face $face subset ${subset.map { it.id }} @ height=$tagHeight must aim at true cell center",
                        expectedTxDeg,
                        fused!!.txDegrees,
                        0.15
                    )
                    assertEquals(subset.size, fused.tagCount)
                }
            }
        }
    }

    @Test
    fun singleTagPnpPitchGlitchIsRescuedByUprightSiblingsWhileTrueUpsideDownIsRejected() {
        // 3 upright tags + 1 sibling with a 1-frame PnP pitch flip (roll still ~0°)
        val samplesWithPitchGlitch = listOf(
            makeSampleFromRobotWorld(30, -6.496, 60.0, 48.0, rollDeg = 1.0, pitchDeg = 25.0),
            makeSampleFromRobotWorld(31, -2.756, 60.0, 48.0, rollDeg = -2.0, pitchDeg = 155.0), // 1-frame PnP pitch flip
            makeSampleFromRobotWorld(32, +2.756, 60.0, 48.0, rollDeg = 0.5, pitchDeg = 26.0),
            makeSampleFromRobotWorld(33, +6.496, 60.0, 48.0, rollDeg = -1.0, pitchDeg = 24.0)
        )
        val rescued = AprilTagAimOptimizer.fuseCluster(samplesWithPitchGlitch, 30..33, ignoreUpsideDown = true, mount = mount)
        assertNotNull(rescued)
        assertEquals(4, rescued!!.tagCount)
        assertEquals(0.0, rescued.txDegrees, 0.15)

        // Truly upside-down cluster (roll ~ 180°) is strictly rejected
        val upsideDownCluster = listOf(
            makeSampleFromRobotWorld(30, -6.496, 60.0, 48.0, rollDeg = 178.0, pitchDeg = 5.0),
            makeSampleFromRobotWorld(31, -2.756, 60.0, 48.0, rollDeg = -176.0, pitchDeg = 5.0)
        )
        val rejected = AprilTagAimOptimizer.fuseCluster(upsideDownCluster, 30..33, ignoreUpsideDown = true, mount = mount)
        assertNull("Upside-down tags must be rejected", rejected)
    }

    @Test
    fun gyroFusedAimTrackerCompensatesLatencyBridgesDropoutsAndWrapsAcross180() {
        val tracker = AprilTagAimOptimizer.GyroFusedAimTracker(holdWindowMs = 220L, maxLatencyCompSec = 0.080)

        // 1. Latency compensation while turning CW (-100 deg/s) toward target:
        //    Robot is at 90° now, latency = 40ms -> at capture time heading was 94°.
        //    Vision saw tx = +10° (offset 0°), so true target heading = 94° - 10° = 84°.
        //    Remaining error right now = 90° - 84° = +6.0° (NOT +10° -> prevents overshoot!).
        val err0 = tracker.update(
            nowMs = 1000L,
            odomHeadingDeg = 90.0,
            odomHeadingVelDegPerSec = -100.0,
            visionTxDeg = 10.0,
            visionValid = true,
            aimOffsetDeg = 0.0,
            visionTimestampMs = 500.0,
            visionLatencySec = 0.040
        )
        assertNotNull(err0)
        assertEquals(6.0, err0!!, 0.01)

        // 2. Repeated Limelight frame (same timestamp 500.0) 20ms later as robot turns to 88°:
        //    Error tracks smoothly down to +4.0° using Pinpoint IMU instead of staying frozen at +10°!
        val err1 = tracker.update(
            nowMs = 1020L,
            odomHeadingDeg = 88.0,
            odomHeadingVelDegPerSec = -100.0,
            visionTxDeg = 10.0,
            visionValid = true,
            aimOffsetDeg = 0.0,
            visionTimestampMs = 500.0,
            visionLatencySec = 0.040
        )
        assertEquals(4.0, err1!!, 0.01)

        // 3. Motion-blur dropout (visionValid = false) at +120ms while robot reaches 84.5°:
        //    Tracker bridges cleanly using gyro -> live error = +0.5°!
        val errDropout = tracker.update(
            nowMs = 1120L,
            odomHeadingDeg = 84.5,
            odomHeadingVelDegPerSec = -20.0,
            visionTxDeg = null,
            visionValid = false,
            aimOffsetDeg = 0.0
        )
        assertEquals(0.5, errDropout!!, 0.01)

        // 4. Expires cleanly after holdWindowMs (220ms) without fresh vision frames
        val expired = tracker.update(
            nowMs = 1260L,
            odomHeadingDeg = 84.0,
            odomHeadingVelDegPerSec = 0.0,
            visionTxDeg = null,
            visionValid = false,
            aimOffsetDeg = 0.0
        )
        assertNull("Tracker must expire cleanly after hold window", expired)

        // 5. Wrap-around across ±180° boundary
        tracker.reset()
        val wrapErr = tracker.update(
            nowMs = 2000L,
            odomHeadingDeg = -178.0,
            odomHeadingVelDegPerSec = 0.0,
            visionTxDeg = 5.0, // Target is 5° CW of -178° -> +177°
            visionValid = true,
            aimOffsetDeg = 0.0,
            visionTimestampMs = 600.0,
            visionLatencySec = 0.0
        )
        assertEquals(5.0, wrapErr!!, 0.01)

        val wrapAfterTurn = tracker.update(
            nowMs = 2030L,
            odomHeadingDeg = 179.0, // Turned 3° CW across ±180° boundary
            odomHeadingVelDegPerSec = -50.0,
            visionTxDeg = null,
            visionValid = false,
            aimOffsetDeg = 0.0
        )
        assertTrue("Error across ±180° wrap should shrink to +2.0°", abs(wrapAfterTurn!! - 2.0) < 0.01)
    }

    @Test
    fun strafeLeadCompensationAdvancesTargetBearingWhileMovingBetweenFrames() {
        val tracker = AprilTagAimOptimizer.GyroFusedAimTracker(holdWindowMs = 220L, maxLatencyCompSec = 0.080)

        // Facing North (90°), target straight ahead at 60" (tx = 0°), strafing RIGHT (+X = +40 in/s):
        // Expected CCW bearing rate = deg(+40 * sin(90°) / 60) = +38.197 deg/s.
        val expectedBearingRate = Math.toDegrees(40.0 / 60.0)
        assertEquals(
            expectedBearingRate,
            AprilTagAimOptimizer.computeTargetBearingRateDegPerSec(
                targetHeadingDeg = 90.0,
                odomVelXInPerSec = 40.0,
                odomVelYInPerSec = 0.0,
                targetDistanceInches = 60.0
            ),
            0.01
        )

        // Frame 0 with 40ms latency while strafing right at +40 in/s with heading held at 90°:
        // Target bearing moved CCW by +38.197 * 0.04 = +1.53° during camera latency -> target = 91.53°
        // -> liveError = 90.0 - 91.53 = -1.53° (target is now to the LEFT, commanding CCW turn!)
        val err0 = tracker.update(
            nowMs = 1000L,
            odomHeadingDeg = 90.0,
            odomHeadingVelDegPerSec = 0.0,
            visionTxDeg = 0.0,
            visionValid = true,
            aimOffsetDeg = 0.0,
            visionTimestampMs = 100.0,
            visionLatencySec = 0.040,
            odomVelXInPerSec = 40.0,
            odomVelYInPerSec = 0.0,
            targetDistanceInches = 60.0,
            enableStrafeLead = true
        )
        assertEquals(-expectedBearingRate * 0.040, err0!!, 0.05)
        assertEquals(expectedBearingRate, tracker.latestTargetBearingVelDegPerSec, 0.1)

        // 50ms later during vision gap (robot still at 90°, strafing right at +40 in/s):
        // Target bearing advances another +38.2 * 0.05 = +1.91° -> total error ≈ -3.44°!
        val err50 = tracker.update(
            nowMs = 1050L,
            odomHeadingDeg = 90.0,
            odomHeadingVelDegPerSec = 0.0,
            visionTxDeg = null,
            visionValid = false,
            aimOffsetDeg = 0.0,
            odomVelXInPerSec = 40.0,
            odomVelYInPerSec = 0.0,
            targetDistanceInches = 60.0,
            enableStrafeLead = true
        )
        assertEquals(-expectedBearingRate * 0.090, err50!!, 0.10)
    }

    @Test
    fun baselineMergerAndFloorHeightThresholdRejectSingleFrameDropoutAndSingleTagPitchNoise() {
        val dropFrame0 = LimelightAimingSubsystem.AllianceTagSnapshot(
            hasUprightElevatedTag = false,
            hasAnyRawAllianceTag = false
        )
        val goodTag = LimelightAimingSubsystem.SingleTagPoseSample(
            id = 31,
            isUprightElevated = true,
            floorHeightInches = 48.5,
            tyDegrees = 4.0,
            pitchDegrees = 25.0,
            rollDegrees = 0.0
        )
        val goodSnap = LimelightAimingSubsystem.AllianceTagSnapshot(
            hasUprightElevatedTag = true,
            hasAnyRawAllianceTag = true,
            floorHeightInches = 48.5,
            tyDegrees = 4.0,
            pitchDegrees = 25.0,
            rollDegrees = 0.0,
            tagsById = mapOf(31 to goodTag)
        )

        // Frame 0 dropped out, frames 1..3 saw the upright tag -> merged baseline must be upright!
        val merged = LimelightAimingSubsystem.AllianceTagSnapshot.mergeBaseline(
            listOf(dropFrame0, goodSnap, goodSnap, goodSnap)
        )
        assertTrue(merged.hasUprightElevatedTag)
        assertFalse("Normal frame must not appear 'moved' from merged baseline", goodSnap.hasMovedFrom(merged))

        // Single-tag 7.0° pitch wobble (below 9.0° single-tag threshold) must NOT false-trigger
        val slightSingleTagPitchNoise = goodSnap.copy(
            pitchDegrees = 32.0,
            tagsById = mapOf(31 to goodTag.copy(pitchDegrees = 32.0))
        )
        assertFalse("7° single-tag PnP pitch wobble must not false-trigger", slightSingleTagPitchNoise.hasMovedFrom(merged))

        // True 3.0" floor height drop (>= 2.5") MUST trigger movement
        val realFloorDrop = goodSnap.copy(
            floorHeightInches = 45.2,
            tagsById = mapOf(31 to goodTag.copy(floorHeightInches = 45.2))
        )
        assertTrue("3.3\" floor-height shift must trigger movement", realFloorDrop.hasMovedFrom(merged))
    }

    @Test
    fun bistableHivePitchInvariantDistanceAndVelocityScalingEliminatePitchAndBoostErrors() {
        // 1. Verify bistable TIPPED_UP (49.0") horizontal distance is 100% immune to a 12° camera pitch error!
        val actualPhysicalMount = mount.copy(pitchUpDegrees = 18.0) // True camera at 18°, config assumes 30°!
        for (trueHorizIn in listOf(28.0, 56.0, 86.0)) {
            val samples = (30..33).map { id ->
                val tagRightIn = -AprilTagAimOptimizer.tagToCellCenterRightInches(id)
                val camRightIn = tagRightIn - actualPhysicalMount.offsetRightInches
                val camHorizFwdIn = trueHorizIn - actualPhysicalMount.offsetForwardInches
                val camDeltaUpIn = 49.0 - actualPhysicalMount.heightInches
                val p = Math.toRadians(actualPhysicalMount.pitchUpDegrees)
                val camZIn = camHorizFwdIn * cos(p) + camDeltaUpIn * sin(p)
                val camYIn = camHorizFwdIn * sin(p) - camDeltaUpIn * cos(p)
                AprilTagAimOptimizer.RawFiducialSample(
                    id = id,
                    tx2dDegrees = Math.toDegrees(atan2(camRightIn, camZIn)),
                    ty2dDegrees = Math.toDegrees(atan2(-camYIn, camZIn)),
                    camXInches = camRightIn,
                    camYInches = camYIn,
                    camZInches = camZIn
                )
            }
            val fused = AprilTagAimOptimizer.fuseCluster(
                samples = samples,
                filterRange = 30..33,
                ignoreUpsideDown = true,
                mount = mount, // Assumes 30°, yet physical camera is 18°!
                usePitchInvariantDistance = true,
                tippedUpHeightInches = 49.0,
                tippedDownHeightInches = 35.5
            )
            assertNotNull(fused)
            assertEquals("Pitch-invariant horizontal distance @ $trueHorizIn\"", trueHorizIn, fused!!.horizontalDistanceInches, 0.25)
            assertEquals(HiveCellState.TIPPED_UP, fused.hiveState)
        }

        // 2. Verify TIPPED_UP baseline (56.0" horizontal -> exact 1450.0 ticks/sec with ZERO bogus flat-Hive boost)
        assertEquals(1450.0, IntakeLauncherSubsystem.TARGET_VELOCITY, 1e-6)
        assertEquals(0.0, IntakeLauncherSubsystem.computeTipHeightVelocityBoost(49.0), 1e-6)
        assertEquals(0.0, IntakeLauncherSubsystem.computeHiveStateVelocityOffset(HiveCellState.TIPPED_UP), 1e-6)
        assertEquals(
            1450.0,
            IntakeLauncherSubsystem.getDistanceScaledVelocity(
                distanceInches = 56.0,
                tagHeightInches = 49.0
            ),
            0.01
        )
        assertEquals(
            1550.0,
            IntakeLauncherSubsystem.getDistanceScaledVelocity(
                distanceInches = 96.0,
                tagHeightInches = 49.0
            ),
            0.01
        )

        // 3. Verify camera pitch & Limelight tag-size scale auto-solvers recover exact physical parameters
        val sampleAt56 = makeSampleFromRobotWorld(id = 31, robotRightIn = 0.0, robotFwdIn = 56.0, tagHeightIn = 49.0)
        val tyAt56 = Math.toDegrees(atan2(-sampleAt56.camYInches!!, sampleAt56.camZInches!!))
        val solvedPitch = AprilTagAimOptimizer.solvePhysicalCameraPitchDeg(56.0, 49.0, tyAt56, mount)
        assertEquals(30.0, solvedPitch, 0.05)

        val slantAt56 = kotlin.math.sqrt(
            sampleAt56.camXInches!! * sampleAt56.camXInches!! +
                sampleAt56.camYInches!! * sampleAt56.camYInches!! +
                sampleAt56.camZInches!! * sampleAt56.camZInches!!
        )
        assertEquals(1.0, AprilTagAimOptimizer.solveLimelightTagSizeScale(56.0, 49.0, slantAt56, mount), 0.02)

        // 4. Verify 1D RadialDistanceFilter propagates Pinpoint velocity and rejects 1-frame PnP depth spikes
        val filter = AprilTagAimOptimizer.RadialDistanceFilter(maxSingleFrameJumpInches = 8.0)
        assertEquals(60.0, filter.update(1000L, 60.0, true, 10.0)!!, 1e-6)
        // Single-frame +20" PnP glitch is rejected!
        assertEquals(60.0, filter.update(1030L, 80.0, true, 40.0)!!, 1e-6)
        // Approaching target at +20 in/s along 90° bearing over 50ms reduces distance by 1.0"
        assertEquals(59.0, filter.update(1080L, null, false, null, targetBearingFieldDeg = 90.0, odomVelXInPerSec = 0.0, odomVelYInPerSec = 20.0)!!, 0.05)
    }

    @Test
    fun intakeRunsAtFull100PercentPowerWhileShootingAndHonorsShootingPowerConfig() {
        val savedShootingPower = IntakeLauncherSubsystem.SHOOTING_INTAKE_POWER
        try {
            assertEquals(1.0, IntakeLauncherSubsystem.SHOOTING_INTAKE_POWER, 1e-6)
            assertEquals(1.0, LauncherConfig.SHOOTING_INTAKE_POWER, 1e-6)

            val hw = RobotHardware()
            val subsystem = IntakeLauncherSubsystem(hw)

            // 1. Normal floor intaking (Right Bumper held, Right Trigger released) -> full 1.0 magnitude (-1.0)
            subsystem.update(
                spinUpLaunchers = true,
                nectarTrigger = 0.0f,
                pollenTrigger = 0.0f,
                rightBumper = true,
                leftBumper = false
            )
            assertEquals(-IntakeLauncherSubsystem.INTAKE_FORWARD_POWER, subsystem.intakePower, 1e-6)
            assertEquals(-1.0, subsystem.intakePower, 1e-6)

            // 2. Shooting (Right Trigger pulled, even without Right Bumper) -> runs intake at 100% (-1.0)!
            subsystem.update(
                spinUpLaunchers = true,
                nectarTrigger = 0.8f,
                pollenTrigger = 0.0f,
                rightBumper = false,
                leftBumper = false
            )
            assertEquals(-IntakeLauncherSubsystem.SHOOTING_INTAKE_POWER, subsystem.intakePower, 1e-6)
            assertEquals(-1.0, subsystem.intakePower, 1e-6)

            // 3. If SHOOTING_INTAKE_POWER is adjusted on FTC Dashboard, shooting feed uses that configured level
            //    and releasing Right Trigger while holding Right Bumper restores INTAKE_FORWARD_POWER (-1.0)
            IntakeLauncherSubsystem.SHOOTING_INTAKE_POWER = 0.75
            subsystem.update(
                spinUpLaunchers = true,
                nectarTrigger = 0.8f,
                pollenTrigger = 0.0f,
                rightBumper = true,
                leftBumper = false
            )
            assertEquals(-0.75, subsystem.intakePower, 1e-6)

            subsystem.update(
                spinUpLaunchers = true,
                nectarTrigger = 0.0f,
                pollenTrigger = 0.0f,
                rightBumper = true,
                leftBumper = false
            )
            assertEquals(-1.0, subsystem.intakePower, 1e-6)

            // 4. Releasing both stops intake cleanly
            subsystem.update(
                spinUpLaunchers = false,
                nectarTrigger = 0.0f,
                pollenTrigger = 0.0f,
                rightBumper = false,
                leftBumper = false
            )
            assertEquals(0.0, subsystem.intakePower, 1e-6)
        } finally {
            IntakeLauncherSubsystem.SHOOTING_INTAKE_POWER = savedShootingPower
        }
    }

    @Test
    fun leftTriggerActivatesAutoAimIdenticallyOnBothControllers() {
        val gp1 = com.qualcomm.robotcore.hardware.Gamepad()
        val gp2 = com.qualcomm.robotcore.hardware.Gamepad()
        val controls = DriverControls(
            org.firstinspires.ftc.teamcode.nextftc.NextGamepad(gp1),
            org.firstinspires.ftc.teamcode.nextftc.NextGamepad(gp2)
        )

        // Released on both -> false (even if X or Y is pressed!)
        gp1.x = true
        gp2.x = true
        assertFalse("X button must not activate auto-aim", controls.isAutoAimRequested)
        gp1.x = false
        gp2.x = false

        // Hold Left Trigger on Gamepad 1 -> true, release -> false
        gp1.left_trigger = 0.5f
        assertTrue("Gamepad 1 Left Trigger must activate auto-aim", controls.isAutoAimRequested)
        gp1.left_trigger = 0.0f
        assertFalse("Releasing Gamepad 1 Left Trigger must restore manual turn", controls.isAutoAimRequested)

        // Hold Left Trigger on Gamepad 2 -> true (even if Y is held), release -> false
        gp2.left_trigger = 0.5f
        gp1.y = true
        gp2.y = true
        assertTrue("Gamepad 2 Left Trigger must activate auto-aim identically", controls.isAutoAimRequested)
        gp2.left_trigger = 0.0f
        assertFalse("Releasing Gamepad 2 Left Trigger must restore manual turn", controls.isAutoAimRequested)
    }

    @Test
    fun calibrationLinearCurveFitRecoversExactBaseVelocityAndSlope() {
        val samples = listOf(
            BioBuzzCalibrationTeleop.CalibrationSample(36.0, 1400.0, HiveCellState.TIPPED_UP),
            BioBuzzCalibrationTeleop.CalibrationSample(56.0, 1450.0, HiveCellState.TIPPED_UP),
            BioBuzzCalibrationTeleop.CalibrationSample(86.0, 1525.0, HiveCellState.TIPPED_UP)
        )
        val fit = BioBuzzCalibrationTeleop.fitLinearVelocityCurve(samples, baseDistanceInches = 56.0)
        assertNotNull(fit)
        assertEquals(1450.0, fit!!.targetVelocityAtBase, 0.01)
        assertEquals(25.0, fit.velocityStepPer10In, 0.01)
        assertEquals(2.5, fit.slopeTicksPerIn, 0.01)
        assertEquals(0.0, fit.maxResidualTicks, 0.01)
        assertEquals(1.0, fit.rSquared, 1e-6)
    }

    @Test
    fun distanceParallaxAimOffsetMaintainsConstantLateralBarrelAlignment() {
        val expectedLateralIn = 56.0 * kotlin.math.tan(Math.toRadians(DriverControls.STATIC_AIM_OFFSET_DEGREES))
        assertEquals(-5.0, DriverControls.computeAimOffsetDegrees(56.0), 1e-4)
        assertEquals(-5.0, DriverControls.computeAimOffsetDegrees(null), 1e-4)

        for (distIn in listOf(28.0, 42.0, 56.0, 76.0, 96.0)) {
            val offsetDeg = DriverControls.computeAimOffsetDegrees(distIn)
            val recoveredLateralIn = distIn * kotlin.math.tan(Math.toRadians(offsetDeg))
            assertEquals("Constant barrel lateral offset @ $distIn\"", expectedLateralIn, recoveredLateralIn, 0.02)
        }
    }

    @Test
    fun launchRoutineWaitsForAimSettleWithinCapAndAppliesGyroDamping() {
        var nowMs = 1_000L
        var aimErrDeg = 6.0
        var lastTurnCmd = 0.0
        var servosOpened = false

        val cmd = LaunchRoutineCommand(
            clockMs = { nowMs },
            targetVelocity = 1450.0,
            measuredVelocitySupplier = { 1450.0 },
            tagValidator = { true },
            minSpinupMs = 250L,
            feedDurationMs = 1000L,
            aimErrorSupplier = { aimErrDeg },
            angularVelocityDegPerSecSupplier = { -20.0 }, // Rotating toward target -> KD opposes overshoot
            onAimTurnPower = { lastTurnCmd = it },
            onActuatorState = { _, _, open -> servosOpened = open },
            onStart = {}
        )

        cmd.start()
        nowMs = 1_260L // Spin-up satisfied, but aimErr = 6.0° > 1.75° -> must hold servos closed while trimming!
        cmd.execute()
        assertFalse("Servos must wait while aimErr=6.0° exceeds launch gate", servosOpened)
        assertTrue("Trim turn command must actively steer toward target", lastTurnCmd < 0.0)

        // Error locks inside <= 0.85° hysteresis threshold -> opens immediately AND zeros turn power (no mid-shot chatter!)
        nowMs = 1_380L
        aimErrDeg = 0.65
        cmd.execute()
        assertTrue("Servos must open immediately once aimErr locks <= 0.85°", servosOpened)
        assertEquals("Locked hysteresis must command 0.0 turn power during ball feed", 0.0, lastTurnCmd, 1e-6)

        // Minor 1.2° recoil inside 1.60° unlock band keeps turn power at 0.0 (zero oscillation)
        nowMs = 1_420L
        aimErrDeg = 1.20
        cmd.execute()
        assertEquals(0.0, lastTurnCmd, 1e-6)
    }

    @Test
    fun launchRoutineCompletesEarlyAfterFourConfirmedBallExitDipsAndRunsFullTimerOtherwise() {
        var nowMs = 1_000L
        var measuredVel = 1450.0
        val cmd = LaunchRoutineCommand(
            clockMs = { nowMs },
            targetVelocity = 1450.0,
            measuredVelocitySupplier = { measuredVel },
            tagValidator = { true },
            minSpinupMs = 250L,
            feedDurationMs = 2000L,
            enableEarlyBallCountExit = true,
            expectedBallCount = 4,
            onStart = {}
        )

        cmd.start()
        nowMs = 1_260L
        cmd.execute() // Enters Phase 1 at t = 1260ms

        // Simulate 4 balls exiting at 150ms intervals (each dipping 60 ticks/s and recovering)
        var t = 1_320L
        repeat(4) {
            nowMs = t; measuredVel = 1380.0; cmd.execute()
            nowMs = t + 80L; measuredVel = 1450.0; cmd.execute()
            t += 180L
        }
        assertEquals(4, cmd.detectedBallExitsCount)
        assertFalse("Must wait postAllBallsSteadyMs (220ms) after 4th ball recovery", cmd.isFinished())

        nowMs = t - 100L + 230L // >220ms steady after 4th ball recovery & >650ms total Phase-1 elapsed (~1.11s < 2.0s!)
        cmd.execute()
        assertTrue("Must exit early once all 4 balls exited and flywheel settled", cmd.isFinished())
    }

    @Test
    fun mt1CellKinematicsMapsFmapAxesToPedroCoordinatesAccurately() {
        // Red Audience Straight Shoot pose in Pedro coordinates: (X = 59.26", Y = 14.0") facing North
        // Face 1 (Red Audience, IDs 34..37) tilted UP at +30° -> face Pedro X = 72 - 12.736 = 59.264",
        // fmapFaceX = 12.598*cos(30) - 1.627*sin(30) = 10.910 - 0.814 = 10.096" -> Pedro Y = 72 - 10.096 = 61.904"
        val kin = AprilTagAimOptimizer.computeMt1CellKinematics(
            faceGroup = 1,
            mt1PoseXInches = 59.264,
            mt1PoseYInches = 14.0,
            mt1HiveAngleDeg = 30.0
        )
        assertNotNull(kin)
        assertEquals(HiveCellState.TIPPED_UP, kin!!.hiveState)
        assertEquals(61.904 - 14.0, kin.horizontalDistanceInches, 0.05)
        assertTrue("TIPPED_UP solved height must be ~48.8\"..49.5\"", kin.solvedTagHeightInches in 48.5..49.8)
    }

    @Test
    fun flightLoggerWritesThrottledRowsDiscreteEventsAndLatestRunCsv() {
        val tempDir = java.nio.file.Files.createTempDirectory("biobuzz_logs_test").toFile()
        try {
            var nowMs = 10_000L
            val logger = RobotFlightLogger(
                opModeTag = "Calibrator Test",
                logDir = tempDir,
                sampleIntervalMs = 40L,
                clockMs = { nowMs }
            )
            val tag = LimelightAimingSubsystem.AprilTagTarget(
                id = 31,
                txDegrees = -2.4,
                distanceInches = 64.0,
                isValid = true,
                tagCount = 3,
                horizontalDistanceInches = 56.0,
                avgTagHeightInches = 49.0,
                hiveState = HiveCellState.TIPPED_UP
            )
            logger.log(RobotFlightLogger.LogRow(phaseOrStep = "START", event = "OPMODE_START"))
            logger.log(RobotFlightLogger.LogRow(phaseOrStep = "MANUAL_TEST", tag = tag, effectiveHorizDistIn = 56.0, targetVelTicksPerSec = 1450.0, nectarVelTicksPerSec = 1448.0))
            nowMs = 10_010L // Within 40ms throttle -> skipped for periodic
            logger.log(RobotFlightLogger.LogRow(phaseOrStep = "MANUAL_TEST", tag = tag, effectiveHorizDistIn = 56.0))
            nowMs = 10_015L // Discrete event -> NEVER skipped even inside throttle window!
            logger.log(RobotFlightLogger.LogRow(phaseOrStep = "MANUAL_TEST", event = "SAMPLE_RECORDED_#1", tag = tag, effectiveHorizDistIn = 56.0, targetVelTicksPerSec = 1450.0))
            nowMs = 10_060L // Past 40ms throttle -> written!
            logger.log(RobotFlightLogger.LogRow(phaseOrStep = "LIVE_FORMULA", tag = tag, effectiveHorizDistIn = 62.0, targetVelTicksPerSec = 1465.0))
            logger.close()

            assertTrue("Timestamped run CSV must exist", logger.logFile.exists())
            val latestCopy = java.io.File(tempDir, RobotFlightLogger.LATEST_LOG_FILENAME)
            assertTrue("latest_run.csv mirror must exist after close()", latestCopy.exists())

            val lines = latestCopy.readLines()
            assertEquals("Header + 4 logged rows (1 throttled row skipped)", 5, lines.size)
            assertTrue(lines[0].startsWith("elapsed_ms,loop_dt_ms,phase_or_step,event,"))
            assertTrue(lines.any { it.contains("SAMPLE_RECORDED_#1") && it.contains("TIPPED_UP") })
        } finally {
            tempDir.deleteRecursively()
        }
    }

    @Test
    fun autonomousDistanceBasedShootingScalesBelowAndAboveBaseWithoutMinVelocityDeadlock() {
        // 1. Close-range STRAIGHT/ANGLED autonomous shot (~46.0" -> 1425.0 ticks/s < 1435 base min!):
        //    With minVelocity = null, LaunchRoutineCommand must dynamically gate against (1425 - 15 = 1410)
        //    and launch cleanly right at 250ms instead of hanging forever waiting for 1435!
        var nowMs = 1_000L
        val closeDistIn = 46.0
        val closeTargetVel = IntakeLauncherSubsystem.getDistanceScaledVelocity(1450.0, closeDistIn) // 1425.0
        var closeOpened = false
        val closeCmd = LaunchRoutineCommand(
            clockMs = { nowMs },
            targetVelocity = closeTargetVel,
            minVelocity = null,
            velocitySupplier = { closeTargetVel },
            measuredVelocitySupplier = { 1424.0 }, // Within 15 ticks/s of 1425, even though < 1435!
            tagValidator = { true },
            maxTagWaitMs = Long.MAX_VALUE, // WAIT_IN_PLACE mode!
            minSpinupMs = 250L,
            onActuatorState = { _, _, open -> closeOpened = open },
            onStart = {}
        )
        closeCmd.start()
        nowMs = 1_260L
        closeCmd.execute()
        assertTrue("Close-range 46\" shot (1425 ticks/s) must open servos at 250ms without deadlocking below 1435", closeOpened)

        // 2. Far-range autonomous shot (~84.0" -> 1520.0 ticks/s):
        //    Must NOT open prematurely when flywheel is only at 1450; must wait until >= 1505 ticks/s!
        val farDistIn = 84.0
        val farTargetVel = IntakeLauncherSubsystem.getDistanceScaledVelocity(1450.0, farDistIn) // 1520.0
        var farMeasuredVel = 1450.0
        var farOpened = false
        val farCmd = LaunchRoutineCommand(
            clockMs = { nowMs },
            targetVelocity = farTargetVel,
            minVelocity = null,
            velocitySupplier = { farTargetVel },
            measuredVelocitySupplier = { farMeasuredVel },
            tagValidator = { true },
            maxTagWaitMs = Long.MAX_VALUE,
            minSpinupMs = 250L,
            onActuatorState = { _, _, open -> farOpened = open },
            onStart = {}
        )
        nowMs = 2_000L
        farCmd.start()
        nowMs = 2_300L
        farCmd.execute()
        assertFalse("Far-range 84\" shot (1520 target) must NOT fire early while flywheel is only at 1450", farOpened)

        farMeasuredVel = 1510.0 // >= 1520 - 15 = 1505
        nowMs = 2_380L
        farCmd.execute()
        assertTrue("Far-range 84\" shot must open servos as soon as flywheel reaches >= 1505 ticks/s", farOpened)

        // 3. Verify geometric shoot-pose distance estimator produces physical ~45"–52" horizontal distances across alliances
        for (alliance in AllianceColor.entries) {
            for (side in StartSide.entries) {
                for (shootPos in ShootPos.entries) {
                    val pose = AutoRoutePlanner.getShootPose(alliance, shootPos, side)
                    val estDist = AutoRoutePlanner.estimateShootHorizontalDistanceInches(pose, alliance, side)
                    assertTrue("Expected physical shoot distance in 40\"..56\" (got $estDist)", estDist in 40.0..56.0)
                }
            }
        }
    }

    @Test
    fun poseHistoryBufferInterpolatesExactLatencyPoseAcrossWrapBoundary() {
        val buf = AprilTagAimOptimizer.PoseHistoryBuffer(maxAgeMs = 250L, capacity = 16)
        buf.record(1000L, 10.0, 20.0, 176.0)
        buf.record(1020L, 12.0, 24.0, -176.0) // +8° CCW across ±180° boundary
        buf.record(1040L, 14.0, 28.0, -168.0)

        val mid = buf.sampleAt(1010L)
        assertNotNull(mid)
        assertEquals(11.0, mid!!.xInches, 1e-6)
        assertEquals(22.0, mid.yInches, 1e-6)
        assertEquals(180.0, abs(mid.headingDeg), 1e-6)

        val mid2 = buf.sampleAt(1030L)
        assertNotNull(mid2)
        assertEquals(-172.0, mid2!!.headingDeg, 1e-6)

        // Outside recorded range returns null for graceful fallback
        assertNull(buf.sampleAt(990L))
        assertNull(buf.sampleAt(1050L))
    }

    @Test
    fun blindFieldPoseAndLocalAnchorTrackContinuouslyAndNeverFalselyConfirmVision() {
        val tracker = AprilTagAimOptimizer.GyroFusedAimTracker(holdWindowMs = 200L, localAnchorHoldMs = 5_000L)

        // 1. Tier 1 (FIELD_POSE_BLIND): Robot at Red (32.75, 24.0) facing 180° AWAY (-90° South)
        //    with NO AprilTag visible -> immediately computes shortest-arc error to Red Audience Hive cell!
        val (cellX, cellY) = AutoRoutePlanner.getAllianceCellCenterPedroXY(AllianceColor.RED, StartSide.AUDIENCE)
        val blindErr = tracker.update(
            nowMs = 1000L,
            odomHeadingDeg = -90.0,
            odomHeadingVelDegPerSec = 0.0,
            visionTxDeg = null,
            visionValid = false,
            aimOffsetDeg = -5.0,
            odomVelXInPerSec = 40.0,
            odomVelYInPerSec = 0.0,
            odomXIn = 32.75,
            odomYIn = 24.0,
            fieldTargetXIn = cellX,
            fieldTargetYIn = cellY,
            aimOffsetForDistance = { dist -> DriverControls.computeAimOffsetDegrees(dist) }
        )
        assertNotNull("Blind field pose must immediately provide heading error", blindErr)
        assertEquals(AprilTagAimOptimizer.AimSource.FIELD_POSE_BLIND, tracker.latestAimSource)
        assertFalse("Blind pre-turn must NEVER report vision-confirmed green lock", tracker.isVisionConfirmed)
        assertNotNull("Blind field pose must provide distance for flywheel pre-spin", tracker.latestEstimatedDistanceInches)
        assertTrue("Strafing right must compute positive CCW bearing rate", tracker.latestTargetBearingVelDegPerSec > 10.0)
        // Expected bearing from (32.75, 24.0) to ~(59.3, 61.9) is ~55°, minus ~5° barrel parallax = ~50°
        // Error = wrap(-90° - 50°) = -140° (commands CCW turn along shortest arc!)
        assertTrue("Error should steer CCW from -90° toward ~50° (got $blindErr)", blindErr!! < -120.0 && blindErr > -160.0)

        // 2. Tier 2 (LOCAL_ODOM_ANCHOR): Standalone TeleOp without global field pose sees 1 tag at (0,0), heading=90°, dist=60"
        //    Then loses vision for 1.5 seconds while strafing right to (20, 0) -> still tracks exact 2D anchor!
        tracker.reset()
        val liveErr = tracker.update(
            nowMs = 2000L,
            odomHeadingDeg = 90.0,
            odomHeadingVelDegPerSec = 0.0,
            visionTxDeg = 0.0,
            visionValid = true,
            aimOffsetDeg = 0.0,
            visionTimestampMs = 100.0,
            targetDistanceInches = 60.0,
            odomXIn = 0.0,
            odomYIn = 0.0
        )
        assertEquals(0.0, liveErr!!, 0.05)
        assertTrue(tracker.isVisionConfirmed)

        // 1.5s later (> 200ms vision hold, < 5000ms local anchor), robot moved to (20, 0) still facing 90°:
        // Target anchored at (0, 60) -> new bearing = atan2(60, -20) = 108.43° -> err = 90 - 108.43 = -18.43°!
        val localErr = tracker.update(
            nowMs = 3500L,
            odomHeadingDeg = 90.0,
            odomHeadingVelDegPerSec = 0.0,
            visionTxDeg = null,
            visionValid = false,
            aimOffsetDeg = 0.0,
            odomXIn = 20.0,
            odomYIn = 0.0
        )
        assertNotNull("Local 2D anchor must survive 1.5s vision dropout", localErr)
        assertEquals(AprilTagAimOptimizer.AimSource.LOCAL_ODOM_ANCHOR, tracker.latestAimSource)
        assertFalse("Expired vision anchor must not report vision-confirmed lock", tracker.isVisionConfirmed)
        assertEquals(90.0 - Math.toDegrees(atan2(60.0, -20.0)), localErr!!, 0.25)
    }

    @Test
    fun rateFeedforwardControllerEliminatesStrafeLagAndTurnPriorityPreservesTurnAuthority() {
        // 1. Zero steady-state lag while strafing: at 0.0° error with +50 deg/s target bearing rate,
        //    controller MUST output positive CCW feedforward turn power (instead of 0.0)!
        val movingHoldTurn = DriverControls.computeRateFeedforwardTurnPower(
            liveErrorDeg = 0.0,
            targetBearingVelDegPerSec = 50.0,
            measuredHeadingVelDegPerSec = 50.0,
            translationalSpeedInPerSec = 40.0,
            batteryVoltage = 12.5
        )
        assertTrue("Strafe velocity FF must maintain turn power at 0.0° error (got $movingHoldTurn)", movingHoldTurn > 0.25)

        // 2. No 1.5° deadband shutoff: at 0.6° error (inside green lock window), controller still smoothly trims to 0°!
        val fineTrimTurn = DriverControls.computeRateFeedforwardTurnPower(
            liveErrorDeg = 0.6,
            targetBearingVelDegPerSec = 0.0,
            measuredHeadingVelDegPerSec = 0.0,
            translationalSpeedInPerSec = 0.0,
            batteryVoltage = 12.5
        )
        assertTrue("Continuous controller must smoothly correct 0.6° error instead of shutting off (got $fineTrimTurn)", fineTrimTurn < -0.02)

        // 3. Smooth static friction ramp hits exact 0.0 at 0.0° stationary (zero chatter) & attenuates while rolling
        val stationaryZero = DriverControls.computeRateFeedforwardTurnPower(0.0, 0.0, 0.0, 0.0, 12.5)
        assertEquals(0.0, stationaryZero, 1e-9)

        val stationarySmall = abs(DriverControls.computeRateFeedforwardTurnPower(1.0, 0.0, 0.0, 0.0, 12.5))
        val rollingSmall = abs(DriverControls.computeRateFeedforwardTurnPower(1.0, 0.0, 0.0, 20.0, 12.5))
        assertTrue("Rolling chassis should apply less static friction kS than stationary ($rollingSmall < $stationarySmall)", rollingSmall < stationarySmall)

        // 4. Battery voltage compensation boosts command inversely when battery sags
        val highBatt = abs(DriverControls.computeRateFeedforwardTurnPower(5.0, 0.0, 0.0, 0.0, 13.5))
        val lowBatt = abs(DriverControls.computeRateFeedforwardTurnPower(5.0, 0.0, 0.0, 0.0, 11.5))
        assertTrue("Low battery must receive higher duty cycle than fresh battery ($lowBatt > $highBatt)", lowBatt > highBatt)

        // 5. Turn-priority mecanum mixing preserves 100% of turn authority on full-stick diagonal drives
        val mixed = DriverControls.applyTurnPriorityMixing(fwd = 0.90, str = 0.90, turn = 0.40)
        assertEquals(0.40, mixed.turn(), 1e-6)
        assertEquals(1.0, abs(mixed.forward()) + abs(mixed.strafe()) + abs(mixed.turn()), 1e-6)
        assertEquals("Translation direction ratio must remain unchanged", 1.0, mixed.forward() / mixed.strafe(), 1e-6)
    }

    @Test
    fun fieldPoseHandoffAndTeleopFieldLocalizerHandleHandoffColdStartAndSoftFusion() {
        FieldPoseHandoff.clear()
        FieldPoseHandoff.record(xInches = 33.0, yInches = 24.0, headingDeg = 55.0, alliance = AllianceColor.RED, nowMs = 10_000L)
        assertNull("Wrong alliance must not consume handoff", FieldPoseHandoff.peekForAlliance(AllianceColor.BLUE, nowMs = 15_000L))
        val saved = FieldPoseHandoff.peekForAlliance(AllianceColor.RED, nowMs = 15_000L)
        assertNotNull(saved)
        assertEquals(33.0, saved!!.xInches, 1e-6)

        val localizer = TeleopFieldLocalizer(AllianceColor.RED)
        assertFalse(localizer.isFieldLocalized)
        assertNull(localizer.getActiveFieldTargetXY())

        // Cold-start standalone TeleOp: requires 2 consistent multi-tag frames before snapping full pose
        val est1 = MT1VisionLocalizer.VisionEstimate(
            pose = com.pedropathing.math.Pose(57.0, 20.0, Math.toRadians(90.0)),
            rawPose = com.pedropathing.math.Pose(57.0, 20.0, Math.toRadians(90.0)),
            hiveAngleDeg = 28.0,
            hiveState = MT1VisionLocalizer.HiveState.AUDIENCE_UP,
            tagCount = 3,
            avgDistInches = 44.0,
            ambiguity = 0.04,
            isValid = true
        )
        val firstRes = localizer.update(1000L, 0.0, 0.0, 0.0, 0.0, est1)
        assertEquals("Single frame must wait for confirmation", TeleopFieldLocalizer.PoseAction.NONE, firstRes.action)
        assertFalse(localizer.isFieldLocalized)

        val est2 = est1.copy(pose = com.pedropathing.math.Pose(57.6, 20.4, Math.toRadians(91.0)))
        val secondRes = localizer.update(1050L, 0.0, 0.0, 0.0, 0.0, est2)
        assertEquals("Second consistent frame must snap full field pose", TeleopFieldLocalizer.PoseAction.SNAP_FULL_POSE, secondRes.action)
        assertTrue(localizer.isFieldLocalized)
        assertEquals(StartSide.AUDIENCE, localizer.activeSide)
        assertNotNull(localizer.getActiveFieldTargetXY())

        // Once localized, soft fusion blends ONLY (X, Y) and preserves Pinpoint IMU heading 100%
        val driftedEst = est1.copy(pose = com.pedropathing.math.Pose(60.0, 22.0, Math.toRadians(95.0)))
        val blendRes = localizer.update(1200L, 57.0, 20.0, 90.0, 5.0, driftedEst)
        assertEquals(TeleopFieldLocalizer.PoseAction.BLEND_XY_ONLY, blendRes.action)
        assertTrue("Fused X must blend softly toward 60.0", blendRes.newXInches in 57.01..58.0)
        assertEquals("Pinpoint IMU heading must remain 100% untouched during soft fusion", 90.0, blendRes.newHeadingDeg, 1e-6)

        // Crossing to Far side (Y > 76) switches active target face cleanly
        localizer.updateActiveSide(82.0)
        assertEquals(StartSide.FAR_SIDE, localizer.activeSide)
        FieldPoseHandoff.clear()
    }

    @Test
    fun frameDeduplicationLatencyAlignmentSingleTagImuAndCollisionRecoveryWorkSafely() {
        val localizer = TeleopFieldLocalizer(AllianceColor.RED)

        // 1. Frame deduplication: repeating the EXACT same frameTimestampMs (100.0) on consecutive 100Hz ticks
        //    must NOT satisfy the 2-frame cold-start lock!
        val frameA = MT1VisionLocalizer.VisionEstimate(
            pose = com.pedropathing.math.Pose(57.0, 20.0, Math.toRadians(90.0)),
            rawPose = com.pedropathing.math.Pose(57.0, 20.0, Math.toRadians(90.0)),
            hiveAngleDeg = 27.0,
            hiveState = MT1VisionLocalizer.HiveState.AUDIENCE_UP,
            tagCount = 3,
            avgDistInches = 42.0,
            ambiguity = 0.04,
            isValid = true,
            frameTimestampMs = 100.0,
            totalLatencySec = 0.040
        )
        assertEquals(TeleopFieldLocalizer.PoseAction.NONE, localizer.update(1000L, 0.0, 0.0, 0.0, 0.0, frameA).action)
        assertEquals(
            "Duplicate frame timestamp must NOT bypass 2-frame cold-start confirmation",
            TeleopFieldLocalizer.PoseAction.NONE,
            localizer.update(1008L, 0.0, 0.0, 0.0, 0.0, frameA).action
        )
        assertFalse(localizer.isFieldLocalized)

        // Distinct second frame (timestamp 133.0) completes cold-start lock
        val frameB = frameA.copy(frameTimestampMs = 133.0)
        assertEquals(TeleopFieldLocalizer.PoseAction.SNAP_FULL_POSE, localizer.update(1033L, 0.0, 0.0, 0.0, 0.0, frameB).action)
        assertTrue(localizer.isFieldLocalized)

        // 2. Capture-timestamp latency alignment prevents backward velocity drag while driving at +50 in/s:
        //    Record history as robot drives North (+Y) at 50 in/s from Y=20.0 (t=1100) to Y=22.5 (t=1150).
        //    Camera captured at t=1110 (40ms latency before t=1150), when true Y was 20.5" (zero actual drift!).
        //    Without latency alignment, visY=20.5 vs odomY=22.5 looks like -2.0" drift and drags odometry backward!
        //    With latency alignment, errY = 20.5 - 20.5 = 0.0" (< 0.25" deadband) -> ZERO backward drag!
        localizer.update(1100L, 57.0, 20.0, 90.0, 0.0, null, 0.0, 50.0)
        localizer.update(1125L, 57.0, 21.25, 90.0, 0.0, null, 0.0, 50.0)
        val movingFrameZeroDrift = frameA.copy(
            pose = com.pedropathing.math.Pose(57.0, 20.5, Math.toRadians(90.0)),
            frameTimestampMs = 200.0,
            totalLatencySec = 0.040
        )
        val movingRes = localizer.update(1150L, 57.0, 22.5, 90.0, 0.0, movingFrameZeroDrift, 0.0, 50.0)
        assertEquals("Time-aligned moving vision with 0 true drift must not drag odometry backward", TeleopFieldLocalizer.PoseAction.NONE, movingRes.action)

        // 3. Single-tag Pinpoint-IMU + 16-tag cell-center solver recovers exact (X, Y) even from an
        //    OPPONENT TIPPED_DOWN tag (Tag 38, Blue Audience, Z=35.5") while rejecting mid-swing heights!
        val (blueAudDownX, blueAudDownY) = AprilTagAimOptimizer.getHiveFaceCenterPedroXY(2, HiveCellState.TIPPED_DOWN, 27.0)!!
        val trueRobotX = 84.74
        val trueRobotY = 20.50 // Facing 90° North directly at Blue Audience cell center X=84.74!
        val trueHorizDist = blueAudDownY - trueRobotY
        // Tag 38 is leftmost outer tag (+6.496" shift to cell center -> sits at robotRight = -6.496")
        val singleOpponentDownTag = makeSampleFromRobotWorld(
            id = 38,
            robotRightIn = -AprilTagAimOptimizer.tagToCellCenterRightInches(38),
            robotFwdIn = trueHorizDist,
            tagHeightIn = 35.5
        )
        val solvedSingle = AprilTagAimOptimizer.solveImuAssistedPositionXY(
            samples = listOf(singleOpponentDownTag),
            headingAtCaptureDeg = 90.0,
            mount = mount
        )
        assertNotNull("Settled single TIPPED_DOWN opponent tag must solve (X, Y)", solvedSingle)
        assertEquals(trueRobotX, solvedSingle!!.xInches, 0.35)
        assertEquals(trueRobotY, solvedSingle.yInches, 0.35)
        assertEquals(HiveCellState.TIPPED_DOWN, solvedSingle.hiveState)

        // Mid-swing seesaw height (42.0" inside 38.5"..45.5" transition zone) MUST be rejected for safety!
        val midSwingTag = makeSampleFromRobotWorld(
            id = 38,
            robotRightIn = -AprilTagAimOptimizer.tagToCellCenterRightInches(38),
            robotFwdIn = trueHorizDist,
            tagHeightIn = 42.0
        )
        assertNull(
            "Mid-swing transition height must be rejected to prevent seesaw-motion distance corruption",
            AprilTagAimOptimizer.solveImuAssistedPositionXY(listOf(midSwingTag), headingAtCaptureDeg = 90.0, mount = mount)
        )

        // 4. TeleOp 3-distinct-frame collision recovery recovers from an 18" defense bump while preserving heading
        val bumpedVis1 = frameA.copy(pose = com.pedropathing.math.Pose(57.0, 40.5, Math.toRadians(94.0)), frameTimestampMs = 301.0, totalLatencySec = 0.0)
        val bumpedVis2 = bumpedVis1.copy(frameTimestampMs = 334.0)
        val bumpedVis3 = bumpedVis1.copy(frameTimestampMs = 367.0)
        // Odometry thinks Y=22.5, vision sees Y=40.5 (18" bump > 12" normal gate) while robot is stopped
        assertEquals(TeleopFieldLocalizer.PoseAction.NONE, localizer.update(1300L, 57.0, 22.5, 90.0, 0.0, bumpedVis1).action)
        assertEquals(TeleopFieldLocalizer.PoseAction.NONE, localizer.update(1333L, 57.0, 22.5, 90.0, 0.0, bumpedVis2).action)
        val recRes = localizer.update(1366L, 57.0, 22.5, 90.0, 0.0, bumpedVis3)
        assertEquals("3 distinct agreeing multi-tag frames must recover >12\" defense bump", TeleopFieldLocalizer.PoseAction.BLEND_XY_ONLY, recRes.action)
        assertEquals(40.5, recRes.newYInches, 0.1)
        assertEquals("Pinpoint IMU heading must stay 100% preserved during XY collision recovery", 90.0, recRes.newHeadingDeg, 1e-6)
        assertEquals(1, localizer.collisionRecoveriesCount)
    }

    @Test
    fun independentDualLaunchersUseSingleShootTriggerAndLatchEachServoOnlyAfterItsSideHitsSpeed() {
        val savedMaster = IntakeLauncherSubsystem.TARGET_VELOCITY
        val savedNectar = IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY
        val savedPollen = IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY
        try {
            assertEquals(1450.0, LauncherConfig.NECTAR_TARGET_VELOCITY, 1e-6)
            assertEquals(1450.0, LauncherConfig.POLLEN_TARGET_VELOCITY, 1e-6)

            val hw = RobotHardware()
            val subsystem = IntakeLauncherSubsystem(hw)

            // Verify dynamic tuning step cycling (default 50 -> down to 25, 10, 5, 1 and up to 100, 200)
            assertEquals(50.0, subsystem.tuningVelocityStepTicks, 1e-6)
            assertEquals(25.0, subsystem.decreaseVelocityTuningStep(), 1e-6)
            assertEquals(10.0, subsystem.decreaseVelocityTuningStep(), 1e-6)
            assertEquals(5.0, subsystem.decreaseVelocityTuningStep(), 1e-6)
            assertEquals(1.0, subsystem.decreaseVelocityTuningStep(), 1e-6)
            assertEquals(1.0, subsystem.decreaseVelocityTuningStep(), 1e-6) // clamps at min 1.0
            subsystem.adjustNectarLauncherVelocity(subsystem.tuningVelocityStepTicks)
            assertEquals(1451.0, IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY, 1e-6)
            assertEquals(1450.0, IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY, 1e-6)
            repeat(6) { subsystem.increaseVelocityTuningStep() }
            assertEquals(200.0, subsystem.tuningVelocityStepTicks, 1e-6)
            assertEquals(200.0, subsystem.increaseVelocityTuningStep(), 1e-6) // clamps at max 200.0

            // Configure independent speeds: Right (Nectar) = 1550, Left (Pollen) = 1400 (@ 56" base distance)
            IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY = 1550.0
            IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY = 1400.0

            // 1. Single spin-up button (A) + Single shoot trigger (RT = 0.8f, LT = 0.0f) at 66.0" (+25 ticks/s distance scale):
            //    Expected targets: Nectar = 1575.0 (min 1560.0), Pollen = 1425.0 (min 1410.0).
            //    Pollen (Left) has already reached 1418.0 (>= 1410.0), while Nectar (Right) is still at 1490.0 (< 1560.0).
            subsystem.update(
                spinUpLaunchers = true,
                nectarTrigger = 0.8f,
                pollenTrigger = 0.0f,
                rightBumper = false,
                leftBumper = false,
                distanceToAprilTagInches = 66.0,
                tagHeightInches = 49.0,
                measuredNectarVelOverride = 1490.0,
                measuredPollenVelOverride = 1418.0
            )
            assertEquals(1575.0, subsystem.currentNectarTargetVelocity, 1e-6)
            assertEquals(1425.0, subsystem.currentPollenTargetVelocity, 1e-6)
            assertTrue("Left (Pollen) servo must open once Pollen reaches speed", subsystem.isPollenFiringLatched)
            assertFalse("Right (Nectar) servo must remain closed until Nectar reaches speed", subsystem.isNectarFiringLatched)

            // 2. Next tick (RT still held): a Pollen ball exits and dips Pollen RPM to 1320 (< 1410),
            //    while Nectar (Right) finishes spinning up to 1565 (>= 1560):
            //    - Left (Pollen) servo MUST STAY LATCHED OPEN until RT is released!
            //    - Right (Nectar) servo NOW OPENS & LATCHES!
            subsystem.update(
                spinUpLaunchers = true,
                nectarTrigger = 0.8f,
                pollenTrigger = 0.0f,
                rightBumper = false,
                leftBumper = false,
                distanceToAprilTagInches = 66.0,
                tagHeightInches = 49.0,
                measuredNectarVelOverride = 1565.0,
                measuredPollenVelOverride = 1320.0
            )
            assertTrue("Left (Pollen) servo must stay latched open through ball RPM dips while RT is held", subsystem.isPollenFiringLatched)
            assertTrue("Right (Nectar) servo must open once Nectar hits speed", subsystem.isNectarFiringLatched)

            // 3. Releasing RT closes BOTH servos immediately
            subsystem.update(
                spinUpLaunchers = true,
                nectarTrigger = 0.0f,
                pollenTrigger = 0.0f,
                rightBumper = false,
                leftBumper = false,
                distanceToAprilTagInches = 66.0,
                tagHeightInches = 49.0,
                measuredNectarVelOverride = 1575.0,
                measuredPollenVelOverride = 1425.0
            )
            assertFalse("Releasing RT must close Right (Nectar) servo immediately", subsystem.isNectarFiringLatched)
            assertFalse("Releasing RT must close Left (Pollen) servo immediately", subsystem.isPollenFiringLatched)

            // 4. Autonomous LaunchRoutineCommand: independent speeds, per-side servo latching, and dual-barrel 4-ball dip exit
            var nowMs = 1_000L
            var measNectar = 1480.0
            var measPollen = 1395.0
            val autoCmd = LaunchRoutineCommand(
                clockMs = { nowMs },
                targetVelocity = 1550.0,
                pollenTargetVelocity = 1400.0,
                measuredVelocitySupplier = { measNectar },
                measuredPollenVelocitySupplier = { measPollen },
                tagValidator = { true },
                minSpinupMs = 250L,
                feedDurationMs = 2500L,
                enableEarlyBallCountExit = true,
                expectedBallCount = 4,
                onStart = {}
            )
            autoCmd.start()
            nowMs = 1_260L
            autoCmd.execute()
            assertTrue("Pollen servo must latch open at 1395 (>= 1385)", autoCmd.isPollenServoOpen)
            assertFalse("Nectar servo must stay closed while at 1480 (< 1535)", autoCmd.isNectarServoOpen)
            assertFalse("Full 2-barrel launch timer waits for second barrel spin-up", autoCmd.isLaunching)

            // Nectar hits 1545 while Pollen dips slightly -> both latched open & Phase 1 launches!
            nowMs = 1_320L
            measNectar = 1545.0
            measPollen = 1340.0
            autoCmd.execute()
            assertTrue(autoCmd.isPollenServoOpen)
            assertTrue(autoCmd.isNectarServoOpen)
            assertTrue(autoCmd.isLaunching)

            // Recover both barrels, then fire 2 balls from Left (Pollen) + 2 balls from Right (Nectar) = 4 total exits!
            nowMs = 1_360L
            measNectar = 1550.0
            measPollen = 1400.0
            autoCmd.execute()

            // 2 Pollen ball dips
            for (step in 0 until 2) {
                nowMs += 80L; measPollen = 1330.0; autoCmd.execute()
                nowMs += 80L; measPollen = 1400.0; autoCmd.execute()
            }
            // 2 Nectar ball dips
            for (step in 0 until 2) {
                nowMs += 80L; measNectar = 1480.0; autoCmd.execute()
                nowMs += 80L; measNectar = 1550.0; autoCmd.execute()
            }
            assertEquals(4, autoCmd.detectedBallExitsCount)
            nowMs += 250L
            autoCmd.execute()
            assertTrue("LaunchRoutineCommand must finish early after 2 Pollen + 2 Nectar ball exits settle", autoCmd.isFinished())
        } finally {
            IntakeLauncherSubsystem.TARGET_VELOCITY = savedMaster
            IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY = savedNectar
            IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY = savedPollen
            LauncherConfig.TARGET_VELOCITY = savedMaster
            LauncherConfig.NECTAR_TARGET_VELOCITY = savedNectar
            LauncherConfig.POLLEN_TARGET_VELOCITY = savedPollen
        }
    }

    @Test
    fun independentLauncherPidfStepCyclingAndJsonRoundTripPersistCleanly() {
        val savedMasterVel = IntakeLauncherSubsystem.TARGET_VELOCITY
        val savedNectarVel = IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY
        val savedPollenVel = IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY
        val savedMasterP = IntakeLauncherSubsystem.LAUNCHER_P
        val savedMasterI = IntakeLauncherSubsystem.LAUNCHER_I
        val savedMasterD = IntakeLauncherSubsystem.LAUNCHER_D
        val savedMasterF = IntakeLauncherSubsystem.LAUNCHER_F
        val savedNP = IntakeLauncherSubsystem.NECTAR_P
        val savedNI = IntakeLauncherSubsystem.NECTAR_I
        val savedND = IntakeLauncherSubsystem.NECTAR_D
        val savedNF = IntakeLauncherSubsystem.NECTAR_F
        val savedPP = IntakeLauncherSubsystem.POLLEN_P
        val savedPI = IntakeLauncherSubsystem.POLLEN_I
        val savedPD = IntakeLauncherSubsystem.POLLEN_D
        val savedPF = IntakeLauncherSubsystem.POLLEN_F

        val tempFile = java.nio.file.Files.createTempFile("biobuzz_launcher_tuning_", ".json").toFile()
        try {
            val subsystem = IntakeLauncherSubsystem(RobotHardware())

            // 1. Verify PIDF tuning step cycling (default 5.0 -> down to 0.01 and up to 25.0)
            assertEquals(5.0, subsystem.tuningPidfStep, 1e-6)
            assertEquals(1.0, subsystem.decreasePidfTuningStep(), 1e-6)
            assertEquals(0.5, subsystem.decreasePidfTuningStep(), 1e-6)
            assertEquals(0.1, subsystem.decreasePidfTuningStep(), 1e-6)
            assertEquals(0.05, subsystem.decreasePidfTuningStep(), 1e-6)
            assertEquals(0.01, subsystem.decreasePidfTuningStep(), 1e-6)
            assertEquals(0.01, subsystem.decreasePidfTuningStep(), 1e-6) // clamp min
            repeat(8) { subsystem.increasePidfTuningStep() }
            assertEquals(25.0, subsystem.tuningPidfStep, 1e-6)
            assertEquals(25.0, subsystem.increasePidfTuningStep(), 1e-6) // clamp max

            // 2. Independent per-motor PIDF & speeds + JSON persistence round-trip
            IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY = 1525.0
            IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY = 1410.0
            subsystem.setNectarPIDF(275.5, 0.0, 1.25, 13.62)
            subsystem.setPollenPIDF(238.0, 0.0, 0.75, 14.85)

            assertEquals(275.5, LauncherConfig.NECTAR_P, 1e-6)
            assertEquals(13.62, LauncherConfig.NECTAR_F, 1e-6)
            assertEquals(238.0, LauncherConfig.POLLEN_P, 1e-6)
            assertEquals(14.85, LauncherConfig.POLLEN_F, 1e-6)

            assertTrue("saveTuningToJson must succeed", IntakeLauncherSubsystem.saveTuningToJson(tempFile))

            // Reset via setBothPIDF and reload from JSON
            subsystem.setBothPIDF(300.0, 0.0, 0.0, 13.54)
            IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY = 1450.0
            IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY = 1450.0

            assertTrue("loadTuningFromJsonIfPresent must restore saved values", IntakeLauncherSubsystem.loadTuningFromJsonIfPresent(tempFile))
            assertEquals(1525.0, IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY, 1e-6)
            assertEquals(1410.0, IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY, 1e-6)
            assertEquals(275.5, IntakeLauncherSubsystem.NECTAR_P, 1e-6)
            assertEquals(1.25, IntakeLauncherSubsystem.NECTAR_D, 1e-6)
            assertEquals(13.62, IntakeLauncherSubsystem.NECTAR_F, 1e-6)
            assertEquals(238.0, IntakeLauncherSubsystem.POLLEN_P, 1e-6)
            assertEquals(0.75, IntakeLauncherSubsystem.POLLEN_D, 1e-6)
            assertEquals(14.85, IntakeLauncherSubsystem.POLLEN_F, 1e-6)
        } finally {
            tempFile.delete()
            IntakeLauncherSubsystem.TARGET_VELOCITY = savedMasterVel
            IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY = savedNectarVel
            IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY = savedPollenVel
            IntakeLauncherSubsystem.LAUNCHER_P = savedMasterP
            IntakeLauncherSubsystem.LAUNCHER_I = savedMasterI
            IntakeLauncherSubsystem.LAUNCHER_D = savedMasterD
            IntakeLauncherSubsystem.LAUNCHER_F = savedMasterF
            IntakeLauncherSubsystem.NECTAR_P = savedNP
            IntakeLauncherSubsystem.NECTAR_I = savedNI
            IntakeLauncherSubsystem.NECTAR_D = savedND
            IntakeLauncherSubsystem.NECTAR_F = savedNF
            IntakeLauncherSubsystem.POLLEN_P = savedPP
            IntakeLauncherSubsystem.POLLEN_I = savedPI
            IntakeLauncherSubsystem.POLLEN_D = savedPD
            IntakeLauncherSubsystem.POLLEN_F = savedPF
            LauncherConfig.TARGET_VELOCITY = savedMasterVel
            LauncherConfig.NECTAR_TARGET_VELOCITY = savedNectarVel
            LauncherConfig.POLLEN_TARGET_VELOCITY = savedPollenVel
            LauncherConfig.P = savedMasterP
            LauncherConfig.I = savedMasterI
            LauncherConfig.D = savedMasterD
            LauncherConfig.F = savedMasterF
            IntakeLauncherSubsystem.syncLauncherConfigMirror()
        }
    }

    @Test
    fun flywheelPidfAutoTunerCharacterizesDistinctDualMotorsRefinesDroopLocksServosAndHandlesAbort() {
        class SyntheticFlywheelPlant(
            val loadedVMax: Double,
            val tauSec: Double,
            val coulombFrictionDuty: Double
        ) {
            var vel = 0.0
            var p = 300.0
            var i = 0.0
            var d = 0.0
            var f = 13.54

            fun applyGains(g: FlywheelPidfAutoTuner.SolvedGains?) {
                if (g != null) {
                    p = g.p; i = g.i; d = g.d; f = g.f
                }
            }

            fun stepOpenLoop(power: Double, dt: Double) {
                stepDuty(power.coerceIn(-1.0, 1.0), dt)
            }

            fun stepClosedLoop(targetVel: Double, dt: Double, prevVel: Double) {
                if (targetVel <= 0.0) {
                    stepDuty(0.0, dt)
                    return
                }
                val dvDt = (vel - prevVel) / dt
                val uPwm = f * targetVel + p * (targetVel - vel) - d * dvDt
                stepDuty((uPwm / FlywheelPidfAutoTuner.REV_HUB_FULL_SCALE_PWM).coerceIn(-1.0, 1.0), dt)
            }

            private fun stepDuty(duty: Double, dt: Double) {
                val slope = loadedVMax / (1.0 - coulombFrictionDuty)
                val steadyVel = when {
                    duty > coulombFrictionDuty -> slope * (duty - coulombFrictionDuty)
                    duty < -coulombFrictionDuty -> -slope * (-duty - coulombFrictionDuty)
                    else -> 0.0
                }
                vel += ((steadyVel - vel) / tauSec) * dt
            }
        }

        // 1. Dual-motor (BOTH) closed-loop auto-tune with distinct physical left/right flywheels + Coulomb drag
        val nectarPlant = SyntheticFlywheelPlant(loadedVMax = 2420.0, tauSec = 0.44, coulombFrictionDuty = 0.04)
        val pollenPlant = SyntheticFlywheelPlant(loadedVMax = 2220.0, tauSec = 0.34, coulombFrictionDuty = 0.055)
        nectarPlant.vel = 650.0 // Start already spinning to verify COAST_DOWN phase triggers first!

        val tuner = FlywheelPidfAutoTuner()
        var tSec = 0.0
        val dt = 0.010
        tuner.start(
            motorSelection = FlywheelPidfAutoTuner.MotorSelection.BOTH,
            nowSec = tSec,
            currentNectarVel = nectarPlant.vel,
            currentPollenVel = pollenPlant.vel,
            desiredNectarTargetVel = 1500.0,
            desiredPollenTargetVel = 1400.0
        )
        assertEquals("Spinning flywheel must begin in COAST_DOWN", FlywheelPidfAutoTuner.Phase.COAST_DOWN, tuner.phase)

        var ticks = 0
        while (tuner.isRunning && ticks < 1000) {
            val prevN = nectarPlant.vel
            val prevP = pollenPlant.vel
            val cmd = tuner.update(tSec, nectarPlant.vel, pollenPlant.vel)

            // Safety invariants MUST hold on every single loop!
            assertEquals(IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION, cmd.rightServoPos, 1e-6)
            assertEquals(IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION, cmd.leftServoPos, 1e-6)
            assertEquals(0.0, cmd.intakePower, 1e-6)

            nectarPlant.applyGains(cmd.nectarPidfToApply)
            pollenPlant.applyGains(cmd.pollenPidfToApply)
            if (cmd.controlMode == FlywheelPidfAutoTuner.DriveControlMode.OPEN_LOOP_POWER) {
                nectarPlant.stepOpenLoop(cmd.nectarOpenLoopPower, dt)
                pollenPlant.stepOpenLoop(cmd.pollenOpenLoopPower, dt)
            } else {
                nectarPlant.stepClosedLoop(cmd.nectarTargetVelocity, dt, prevN)
                pollenPlant.stepClosedLoop(cmd.pollenTargetVelocity, dt, prevP)
            }
            tSec += dt
            ticks++
        }

        assertEquals(FlywheelPidfAutoTuner.Phase.COMPLETED, tuner.phase)
        val nGains = tuner.solvedNectarGains
        val pGains = tuner.solvedPollenGains
        assertNotNull(nGains)
        assertNotNull(pGains)
        assertEquals(0.0, nGains!!.i, 1e-6)
        assertEquals(0.0, pGains!!.i, 1e-6)
        assertEquals(2420.0, nGains.vMaxTicksPerSec, 35.0)
        assertEquals(2220.0, pGains.vMaxTicksPerSec, 35.0)
        assertEquals(0.44, nGains.tauSec, 0.04)
        assertEquals(0.34, pGains.tauSec, 0.04)
        assertTrue("Lower-Vmax Pollen motor must receive higher F than Nectar (${pGains.f} > ${nGains.f})", pGains.f > nGains.f)
        assertTrue("Higher-inertia Nectar motor must receive higher P than Pollen (${nGains.p} > ${pGains.p})", nGains.p > pGains.p)
        assertTrue("Refined Nectar F must trim Coulomb steady-state error below 3 ticks/s (got ${nGains.finalSteadyErrorTicks})", abs(nGains.finalSteadyErrorTicks) < 3.0)
        assertTrue("Refined Pollen F must trim Coulomb steady-state error below 3 ticks/s (got ${pGains.finalSteadyErrorTicks})", abs(pGains.finalSteadyErrorTicks) < 3.0)

        // 2. Single-motor selection (POLLEN only) leaves Nectar uncommanded (0 power / 0 target / null solvedNectarGains)
        val singleTuner = FlywheelPidfAutoTuner()
        pollenPlant.vel = 0.0
        tSec = 0.0
        singleTuner.start(FlywheelPidfAutoTuner.MotorSelection.POLLEN, 0.0, 0.0, 0.0, 1500.0, 1400.0)
        while (singleTuner.isRunning) {
            val prevP = pollenPlant.vel
            val cmd = singleTuner.update(tSec, 0.0, pollenPlant.vel)
            assertEquals("Unselected Nectar open-loop power must remain 0.0", 0.0, cmd.nectarOpenLoopPower, 1e-6)
            assertEquals("Unselected Nectar target velocity must remain 0.0", 0.0, cmd.nectarTargetVelocity, 1e-6)
            pollenPlant.applyGains(cmd.pollenPidfToApply)
            if (cmd.controlMode == FlywheelPidfAutoTuner.DriveControlMode.OPEN_LOOP_POWER) {
                pollenPlant.stepOpenLoop(cmd.pollenOpenLoopPower, dt)
            } else {
                pollenPlant.stepClosedLoop(cmd.pollenTargetVelocity, dt, prevP)
            }
            tSec += dt
        }
        assertEquals(FlywheelPidfAutoTuner.Phase.COMPLETED, singleTuner.phase)
        assertNull("Unselected Nectar gains must remain null", singleTuner.solvedNectarGains)
        assertNotNull("Selected Pollen gains must be solved", singleTuner.solvedPollenGains)

        // 3. Disconnected encoder / stalled motor (<600 ticks/s) aborts safely and restores closed-loop 0.0 command
        val stallTuner = FlywheelPidfAutoTuner()
        stallTuner.start(FlywheelPidfAutoTuner.MotorSelection.NECTAR, 0.0, 0.0, 0.0)
        var lastCmd = stallTuner.update(0.0, 0.0, 0.0)
        var stallTime = 0.05
        while (stallTuner.isRunning && stallTime <= 3.0) {
            lastCmd = stallTuner.update(stallTime, 120.0, 0.0)
            stallTime += 0.05
        }
        assertEquals(FlywheelPidfAutoTuner.Phase.ABORTED, stallTuner.phase)
        assertFalse(lastCmd.isActive)
        assertEquals(FlywheelPidfAutoTuner.DriveControlMode.CLOSED_LOOP_VELOCITY, lastCmd.controlMode)
        assertEquals(0.0, lastCmd.nectarTargetVelocity, 1e-6)
    }
}
