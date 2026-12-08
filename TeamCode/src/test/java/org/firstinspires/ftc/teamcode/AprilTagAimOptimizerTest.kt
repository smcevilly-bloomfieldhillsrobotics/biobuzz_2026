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
    fun intakeRunsSlowerWhileShootingAndRestoresFullPowerForNormalIntaking() {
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

        // 2. Shooting while ALSO holding Right Bumper -> drops immediately to slower SHOOTING_INTAKE_POWER (0.55)
        subsystem.update(
            spinUpLaunchers = true,
            nectarTrigger = 0.8f,
            pollenTrigger = 0.0f,
            rightBumper = true,
            leftBumper = false
        )
        assertEquals(-IntakeLauncherSubsystem.SHOOTING_INTAKE_POWER, subsystem.intakePower, 1e-6)
        assertTrue("Shooting intake speed must be slower than full intake power", abs(subsystem.intakePower) < 0.9)

        // 3. Releasing Right Trigger while keeping Right Bumper held -> snaps back to full -1.0 on the same tick!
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
}
