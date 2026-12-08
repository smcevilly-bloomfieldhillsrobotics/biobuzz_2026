package org.firstinspires.ftc.teamcode.opmodes.tuning

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.config.Config
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry
import com.acmerobotics.dashboard.telemetry.TelemetryPacket
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.revhub.drivetrains.Mecanum
import com.pedropathing.revhub.localizers.PinpointConfig
import com.pedropathing.revhub.localizers.PinpointLocalizer
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.nextftc.NextCommand
import org.firstinspires.ftc.teamcode.nextftc.NextOpMode
import org.json.JSONArray
import org.json.JSONObject
import java.io.File
import java.util.Locale
import java.util.OptionalDouble
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sin

/**
 * Unified On-Field AprilTag Distance Verifier & Multi-Point Launcher Velocity Curve Calibrator.
 *
 * Combines in one single TeleOp:
 * 1. Full Mecanum driving + Pinpoint Gyro-Fused Auto-Aim (`Hold LT` on GP1 or GP2) + Intake & Dual Launchers.
 * 2. Pinpoint Dead-Wheel Tape-Measure Distance Vetting (`GP1 X` anchors ground truth; GP1 D-Pad L/R adjusts anchor distance).
 * 3. Automatic Limelight Camera Pitch (`deg`) & Web UI Tag-Size (`82.5 mm`) Scale Diagnostics for bistable `TIPPED_UP` / `TIPPED_DOWN` Hive faces.
 * 4. Multi-Point Velocity Sample Recorder (`Y` logs `(distance, RPM, HiveState)`) with live Least-Squares Linear Curve Fitting
 *    (`TARGET_VELOCITY @ 56"` + `VELOCITY_STEP_TICKS / 10"`), JSON persistence, and instant `MANUAL` <-> `LIVE FORMULA` testing (`B`).
 */
@Config
@TeleOp(name = "BioBuzz Shooter & Distance Calibrator", group = "Tuning")
class BioBuzzCalibrationTeleop : NextOpMode() {

    enum class AllianceFilter(val label: String, val tagRange: IntRange) {
        ALL("ALL (30..45)", 30..45),
        RED("RED (30..37)", 30..37),
        BLUE("BLUE (38..45)", 38..45);

        fun next(): AllianceFilter = entries[(ordinal + 1) % entries.size]
    }

    data class CalibrationSample(
        val distanceInches: Double,
        val velocityTicksPerSec: Double,
        val hiveState: HiveCellState
    )

    data class LinearVelocityFit(
        val targetVelocityAtBase: Double,
        val velocityStepPer10In: Double,
        val slopeTicksPerIn: Double,
        val sampleCount: Int,
        val maxResidualTicks: Double,
        val rSquared: Double
    )

    companion object {
        @JvmField var DEFAULT_TAPE_ANCHOR_INCHES = 56.0
        const val CALIBRATION_FILE_PATH = "/sdcard/FIRST/biobuzz_shooter_calibration.json"

        /**
         * Pure-Kotlin Ordinary Least-Squares linear regression solver anchored at [baseDistanceInches] (56.0").
         * Fits `V(d) = targetVelocityAtBase + (velocityStepPer10In / 10.0) * (d - baseDistanceInches)`.
         */
        @JvmStatic
        @JvmOverloads
        fun fitLinearVelocityCurve(
            samples: List<CalibrationSample>,
            baseDistanceInches: Double = IntakeLauncherSubsystem.BASE_DISTANCE_INCHES,
            targetState: HiveCellState = HiveCellState.TIPPED_UP
        ): LinearVelocityFit? {
            val stateSamples = samples.filter { it.hiveState == targetState }.ifEmpty { samples }
            if (stateSamples.size < 2) return null

            val minD = stateSamples.minOf { it.distanceInches }
            val maxD = stateSamples.maxOf { it.distanceInches }
            if (maxD - minD < 4.0) return null

            val meanD = stateSamples.map { it.distanceInches }.average()
            val meanV = stateSamples.map { it.velocityTicksPerSec }.average()

            var sxx = 0.0
            var sxy = 0.0
            var syy = 0.0
            for (s in stateSamples) {
                val dx = s.distanceInches - meanD
                val dy = s.velocityTicksPerSec - meanV
                sxx += dx * dx
                sxy += dx * dy
                syy += dy * dy
            }
            if (sxx < 1e-6) return null

            val slope = sxy / sxx
            val velAtBase = meanV + slope * (baseDistanceInches - meanD)
            val stepPer10In = slope * 10.0

            var ssRes = 0.0
            var maxRes = 0.0
            for (s in stateSamples) {
                val pred = velAtBase + slope * (s.distanceInches - baseDistanceInches)
                val err = abs(s.velocityTicksPerSec - pred)
                ssRes += err * err
                maxRes = max(maxRes, err)
            }
            val r2 = if (syy > 1e-6) (1.0 - ssRes / syy).coerceIn(0.0, 1.0) else 1.0

            return LinearVelocityFit(
                targetVelocityAtBase = velAtBase,
                velocityStepPer10In = stepPer10In,
                slopeTicksPerIn = slope,
                sampleCount = stateSamples.size,
                maxResidualTicks = maxRes,
                rSquared = r2
            )
        }
    }

    private val robot = RobotHardware()
    private lateinit var pedroMecanum: Mecanum
    private lateinit var follower: Follower
    private lateinit var intakeLauncher: IntakeLauncherSubsystem
    private lateinit var odometry: OdometrySubsystem
    private lateinit var aimingSubsystem: LimelightAimingSubsystem
    private lateinit var rgbIndicator: RgbIndicatorSubsystem
    private lateinit var controls: DriverControls

    private var allianceFilter = AllianceFilter.ALL
    private var useLiveFormulaMode = false
    private var flywheelsEnabled = false
    private var manualTestVelocity = IntakeLauncherSubsystem.TARGET_VELOCITY

    // Pinpoint Tape-Measure Anchor state
    private var tapeAnchorConfigInches = DEFAULT_TAPE_ANCHOR_INCHES
    private var isTapeAnchored = false
    private var anchorOdomX = 0.0
    private var anchorOdomY = 0.0
    private var anchorBearingRad = 0.0

    private val recordedSamples = mutableListOf<CalibrationSample>()
    private var latestFit: LinearVelocityFit? = null
    private var flightLogger: RobotFlightLogger? = null
    private var pendingLogEvent = ""
    private var statusBanner = "Ready: Drive to spot, press A to spin, D-Pad U/D for RPM, Y to record!"

    // Edge-detection latches
    private var lastA = false
    private var lastB = false
    private var lastX = false
    private var lastY = false
    private var lastRStickBtn = false
    private var lastGp1Up = false
    private var lastGp1Down = false
    private var lastGp1Left = false
    private var lastGp1Right = false
    private var lastGp2Up = false
    private var lastGp2Down = false
    private var lastGp2Left = false
    private var lastGp2Right = false

    override fun onInit() {
        telemetry = MultipleTelemetry(telemetry, FtcDashboard.getInstance().telemetry)

        robot.initMecanumDrivetrain(hardwareMap)
        robot.initIntakeAndLauncher(hardwareMap, energizeServos = false)
        robot.initLimelight(hardwareMap)
        robot.initPinpoint(hardwareMap)

        pedroMecanum = robot.createPedroMecanum(hardwareMap)
        val pinpointLocalizer = PinpointLocalizer(hardwareMap, PinpointConfig { c ->
            c.name.set(PedroConstants.PINPOINT_DEVICE_NAME)
            c.xPodDirection.set(PedroConstants.X_POD_DIRECTION)
            c.yPodDirection.set(PedroConstants.Y_POD_DIRECTION)
            c.xPodOffset.set(PedroConstants.X_POD_OFFSET_MM)
            c.yPodOffset.set(PedroConstants.Y_POD_OFFSET_MM)
            c.offsetUnits.set(DistanceUnit.MM)
            c.resetMode.set(PinpointLocalizer.ResetMode.NONE)
            if (PedroConstants.USE_CUSTOM_TICKS_PER_INCH) {
                c.ticksPerUnit.set(OptionalDouble.of(PedroConstants.CUSTOM_TICKS_PER_INCH))
                c.encoderResolutionUnit.set(DistanceUnit.INCH)
            }
        })
        follower = Follower(pinpointLocalizer, pedroMecanum, PedroAlgorithm())

        intakeLauncher = IntakeLauncherSubsystem(robot)
        odometry = OdometrySubsystem(robot)
        aimingSubsystem = LimelightAimingSubsystem(hardwareMap, robot.limelight)
        rgbIndicator = RgbIndicatorSubsystem(robot)
        controls = DriverControls(driver1, driver2)

        odometry.resetPosition(0.0, 0.0, 0.0)
        follower.setPose(Pose(0.0, 0.0, 0.0))
        manualTestVelocity = IntakeLauncherSubsystem.TARGET_VELOCITY

        telemetry.addLine("=== BIOBUZZ SHOOTER & DISTANCE CALIBRATOR ===")
        telemetry.addLine("GP1 Sticks: Drive | Hold LT (GP1/GP2): Auto-Aim")
        telemetry.addLine("GP1 X: Anchor Tape-Measure Dist | GP1 D-Pad L/R: Tape Dist +/-2\"")
        telemetry.addLine("A: Spin ON/OFF | RT: Shoot | B: Toggle MANUAL vs FORMULA RPM")
        telemetry.addLine("D-Pad U/D: RPM +/-25 | GP2 D-Pad L/R: RPM +/-5 | Y: Record Point")
        telemetry.update()
    }

    override fun onStartCommand(): NextCommand? {
        robot.energizeLauncherAndScooperServos()
        intakeLauncher.invalidateCommandCache()
        flightLogger?.close()
        flightLogger = RobotFlightLogger("Calibrator").also {
            it.log(RobotFlightLogger.LogRow(phaseOrStep = "START", event = "OPMODE_START"))
        }
        return null
    }

    override fun onStop() {
        flightLogger?.log(RobotFlightLogger.LogRow(phaseOrStep = "STOP", event = "OPMODE_STOP"))
        flightLogger?.close()
        flightLogger = null
    }

    override fun onLoop() {
        odometry.update(null)
        aimingSubsystem.refresh()

        // Inspect upright elevated tags first, falling back to any-elevation tags so TIPPED_DOWN is visible for diagnostics
        val elevatedTag = aimingSubsystem.getBestAprilTag(allianceFilter.tagRange, ignoreUpsideDown = true)
        val diagnosticTag = elevatedTag ?: aimingSubsystem.getAnyElevationAprilTag(allianceFilter.tagRange, ignoreUpsideDown = true)
        val isLiveValid = diagnosticTag != null && diagnosticTag.isValid

        val filteredDist = if (odometry.isInitialized && elevatedTag != null) {
            aimingSubsystem.getFilteredHorizontalDistanceInches(
                liveTag = elevatedTag,
                odomHeadingDeg = odometry.heading,
                odomVelXInPerSec = odometry.velXInchesPerSec,
                odomVelYInPerSec = odometry.velYInchesPerSec
            )
        } else null
        val activeHorizDist = filteredDist ?: diagnosticTag?.horizontalDistanceInches?.takeIf { it > 0.0 }
        val activeState = diagnosticTag?.hiveState ?: HiveCellState.TIPPED_UP

        handleCalibrationInputs(activeHorizDist, activeState, diagnosticTag)

        // Drive + Auto-Aim (Hold LT on either controller)
        val powers = controls.getDrivePowersWithAutoAim(
            targetTxDegrees = diagnosticTag?.txDegrees,
            isTagValid = isLiveValid,
            targetDistanceInches = activeHorizDist,
            speedScale = 1.0,
            odomHeadingDeg = if (odometry.isInitialized) odometry.heading else null,
            odomHeadingVelDegPerSec = if (odometry.isInitialized) odometry.headingVelocityDegPerSec else null,
            visionTimestampMs = diagnosticTag?.frameTimestampMs,
            visionLatencySec = diagnosticTag?.totalLatencySec ?: 0.0,
            odomVelXInPerSec = if (odometry.isInitialized) odometry.velXInchesPerSec else 0.0,
            odomVelYInPerSec = if (odometry.isInitialized) odometry.velYInchesPerSec else 0.0,
            odomXIn = if (odometry.isInitialized) odometry.posX else null,
            odomYIn = if (odometry.isInitialized) odometry.posY else null,
            visionTagCount = diagnosticTag?.tagCount ?: 1
        )
        pedroMecanum.drive(powers, true)

        // Compute target velocity based on selected mode (MANUAL TEST vs FITTED FORMULA)
        val formulaVel = IntakeLauncherSubsystem.getDistanceScaledVelocity(
            baseVelocity = IntakeLauncherSubsystem.TARGET_VELOCITY,
            distanceInches = activeHorizDist ?: 0.0,
            tagHeightInches = if (activeState == HiveCellState.TIPPED_UP) {
                IntakeLauncherSubsystem.TIPPED_UP_TAG_HEIGHT_INCHES
            } else {
                IntakeLauncherSubsystem.TIPPED_DOWN_TAG_HEIGHT_INCHES
            }
        )

        val savedNectarBaseVel = IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY
        val savedPollenBaseVel = IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY
        val shootTrigger = max(driver2.gamepad.right_trigger, driver1.gamepad.right_trigger)
        val intakeFwd = driver2.gamepad.right_bumper || driver1.gamepad.right_bumper
        val intakeRev = driver2.gamepad.left_bumper || driver1.gamepad.left_bumper

        if (!useLiveFormulaMode) {
            // Temporarily drive both independent launchers at exact manualTestVelocity (distance = 0 bypasses distance slope)
            IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY = manualTestVelocity
            IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY = manualTestVelocity
            intakeLauncher.update(
                spinUpLaunchers = flywheelsEnabled,
                nectarTrigger = shootTrigger,
                pollenTrigger = 0.0f,
                rightBumper = intakeFwd,
                leftBumper = intakeRev,
                distanceToAprilTagInches = null,
                isAimedAtTarget = controls.isAimedAtTarget,
                tagHeightInches = IntakeLauncherSubsystem.TIPPED_UP_TAG_HEIGHT_INCHES
            )
            IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY = savedNectarBaseVel
            IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY = savedPollenBaseVel
        } else {
            intakeLauncher.update(
                spinUpLaunchers = flywheelsEnabled,
                nectarTrigger = shootTrigger,
                pollenTrigger = 0.0f,
                rightBumper = intakeFwd,
                leftBumper = intakeRev,
                distanceToAprilTagInches = activeHorizDist,
                isAimedAtTarget = controls.isAimedAtTarget,
                tagHeightInches = if (activeState == HiveCellState.TIPPED_UP) {
                    IntakeLauncherSubsystem.TIPPED_UP_TAG_HEIGHT_INCHES
                } else {
                    IntakeLauncherSubsystem.TIPPED_DOWN_TAG_HEIGHT_INCHES
                }
            )
        }

        rgbIndicator.updateStatus(
            cameraInitialized = aimingSubsystem.isInitialized,
            aprilTagValid = isLiveValid,
            isAimed = controls.isAimedAtTarget,
            isBlueAlliance = (allianceFilter == AllianceFilter.BLUE),
            isInitPhase = false
        )

        publishCalibrationTelemetry(diagnosticTag, activeHorizDist, activeState, formulaVel)
    }

    private fun handleCalibrationInputs(
        activeHorizDist: Double?,
        activeState: HiveCellState,
        tag: LimelightAimingSubsystem.AprilTagTarget?
    ) {
        val gp1 = driver1.gamepad
        val gp2 = driver2.gamepad

        val aPressed = gp1.a || gp2.a
        if (aPressed && !lastA) {
            flywheelsEnabled = !flywheelsEnabled
        }
        lastA = aPressed

        val bPressed = gp1.b || gp2.b
        if (bPressed && !lastB) {
            useLiveFormulaMode = !useLiveFormulaMode
            statusBanner = if (useLiveFormulaMode) {
                "Switched to LIVE FORMULA RPM (auto-scales with AprilTag distance)"
            } else {
                String.format(Locale.US, "Switched to MANUAL TEST RPM (%.0f ticks/s)", manualTestVelocity)
            }
            pendingLogEvent = if (useLiveFormulaMode) "MODE_LIVE_FORMULA" else "MODE_MANUAL_TEST"
        }
        lastB = bPressed

        val rStickPressed = gp1.right_stick_button || gp2.right_stick_button
        if (rStickPressed && !lastRStickBtn) {
            allianceFilter = allianceFilter.next()
            statusBanner = "Tag Filter -> ${allianceFilter.label}"
        }
        lastRStickBtn = rStickPressed

        // GP1 X: Anchor Pinpoint Tape-Measure Ground Truth at tapeAnchorConfigInches
        if (gp1.x && !lastX) {
            isTapeAnchored = true
            anchorOdomX = odometry.posX
            anchorOdomY = odometry.posY
            val tagTx = tag?.txDegrees ?: 0.0
            anchorBearingRad = Math.toRadians(odometry.heading - tagTx)
            statusBanner = String.format(
                Locale.US,
                "Anchored Pinpoint Tape-Measure at %.1f\"! Drive straight back/fwd to vet distance.",
                tapeAnchorConfigInches
            )
            pendingLogEvent = String.format(Locale.US, "TAPE_ANCHOR_%.1fIN", tapeAnchorConfigInches)
        }
        lastX = gp1.x

        // GP1 D-Pad Left / Right: Adjust Tape-Measure Anchor reference distance (+/- 2.0")
        if (gp1.dpad_right && !lastGp1Right) {
            tapeAnchorConfigInches = (tapeAnchorConfigInches + 2.0).coerceIn(18.0, 120.0)
        }
        if (gp1.dpad_left && !lastGp1Left) {
            tapeAnchorConfigInches = (tapeAnchorConfigInches - 2.0).coerceIn(18.0, 120.0)
        }
        lastGp1Right = gp1.dpad_right
        lastGp1Left = gp1.dpad_left

        // D-Pad Up / Down (GP2 or GP1): Coarse Manual Velocity +/- 25 ticks/s
        if ((gp2.dpad_up && !lastGp2Up) || (gp1.dpad_up && !lastGp1Up)) {
            manualTestVelocity = (manualTestVelocity + 25.0).coerceIn(1000.0, 2400.0)
            useLiveFormulaMode = false
        }
        if ((gp2.dpad_down && !lastGp2Down) || (gp1.dpad_down && !lastGp1Down)) {
            manualTestVelocity = (manualTestVelocity - 25.0).coerceIn(1000.0, 2400.0)
            useLiveFormulaMode = false
        }
        lastGp1Up = gp1.dpad_up; lastGp1Down = gp1.dpad_down
        lastGp2Up = gp2.dpad_up; lastGp2Down = gp2.dpad_down

        // GP2 D-Pad Left / Right: Fine Manual Velocity +/- 5 ticks/s
        if (gp2.dpad_right && !lastGp2Right) {
            manualTestVelocity = (manualTestVelocity + 5.0).coerceIn(1000.0, 2400.0)
            useLiveFormulaMode = false
        }
        if (gp2.dpad_left && !lastGp2Left) {
            manualTestVelocity = (manualTestVelocity - 5.0).coerceIn(1000.0, 2400.0)
            useLiveFormulaMode = false
        }
        lastGp2Right = gp2.dpad_right; lastGp2Left = gp2.dpad_left

        // Y (GP2 or GP1): Record (horizDist, velocity, hiveState) sample (or Back + Y to undo last sample)
        val yPressed = gp2.y || gp1.y
        val backHeld = gp1.back || gp2.back
        if (yPressed && !lastY) {
            if (backHeld) {
                if (recordedSamples.isNotEmpty()) {
                    val removed = recordedSamples.removeAt(recordedSamples.lastIndex)
                    recomputeAndApplyFit()
                    statusBanner = String.format(
                        Locale.US,
                        "Removed sample (%.1f\", %.0f). %d samples remaining.",
                        removed.distanceInches,
                        removed.velocityTicksPerSec,
                        recordedSamples.size
                    )
                } else {
                    statusBanner = "Sample list is already empty."
                }
            } else {
                val distToLog = activeHorizDist ?: computePinpointTapeDistance()
                val velToLog = if (useLiveFormulaMode) intakeLauncher.currentTargetVelocity else manualTestVelocity
                if (distToLog != null && distToLog > 0.0 && velToLog > 0.0) {
                    recordedSamples.add(CalibrationSample(distToLog, velToLog, activeState))
                    recomputeAndApplyFit()
                    saveCalibrationJson()
                    statusBanner = String.format(
                        Locale.US,
                        "Recorded #%d: %.1f\" @ %.0f ticks/s [%s]",
                        recordedSamples.size,
                        distToLog,
                        velToLog,
                        activeState.name
                    )
                    pendingLogEvent = String.format(
                        Locale.US,
                        "SAMPLE_RECORDED_#%d_%.1fIN_%.0fRPM_%s",
                        recordedSamples.size,
                        distToLog,
                        velToLog,
                        activeState.name
                    )
                } else {
                    statusBanner = "Cannot record: No AprilTag distance or Pinpoint anchor available!"
                }
            }
        }
        lastY = yPressed
    }

    private fun computePinpointTapeDistance(): Double? {
        if (!isTapeAnchored || !odometry.isInitialized) return null
        val dx = odometry.posX - anchorOdomX
        val dy = odometry.posY - anchorOdomY
        val radialAdvance = dx * cos(anchorBearingRad) + dy * sin(anchorBearingRad)
        return (tapeAnchorConfigInches - radialAdvance).coerceIn(8.0, 150.0)
    }

    private fun recomputeAndApplyFit() {
        val fit = fitLinearVelocityCurve(recordedSamples)
        latestFit = fit
        if (fit != null) {
            IntakeLauncherSubsystem.TARGET_VELOCITY = fit.targetVelocityAtBase
            IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY = fit.targetVelocityAtBase
            IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY = fit.targetVelocityAtBase
            IntakeLauncherSubsystem.VELOCITY_STEP_TICKS = fit.velocityStepPer10In
            LauncherConfig.TARGET_VELOCITY = fit.targetVelocityAtBase
            LauncherConfig.NECTAR_TARGET_VELOCITY = fit.targetVelocityAtBase
            LauncherConfig.POLLEN_TARGET_VELOCITY = fit.targetVelocityAtBase
            LauncherConfig.VELOCITY_STEP_TICKS = fit.velocityStepPer10In
        }
    }

    private fun saveCalibrationJson() {
        try {
            val root = JSONObject()
            root.put("baseDistanceInches", IntakeLauncherSubsystem.BASE_DISTANCE_INCHES)
            latestFit?.let { fit ->
                root.put("fittedTargetVelocityAt56In", fit.targetVelocityAtBase)
                root.put("fittedVelocityStepPer10In", fit.velocityStepPer10In)
                root.put("fittedSlopeTicksPerIn", fit.slopeTicksPerIn)
                root.put("maxResidualTicks", fit.maxResidualTicks)
                root.put("rSquared", fit.rSquared)
            }
            val arr = JSONArray()
            for (s in recordedSamples) {
                arr.put(
                    JSONObject()
                        .put("distanceInches", s.distanceInches)
                        .put("velocityTicksPerSec", s.velocityTicksPerSec)
                        .put("hiveState", s.hiveState.name)
                )
            }
            root.put("samples", arr)
            val file = File(CALIBRATION_FILE_PATH)
            file.parentFile?.mkdirs()
            file.writeText(root.toString(2))
        } catch (_: Exception) {
            // Non-fatal on JVM or restricted storage
        }
    }

    private fun publishCalibrationTelemetry(
        tag: LimelightAimingSubsystem.AprilTagTarget?,
        activeHorizDist: Double?,
        activeState: HiveCellState,
        formulaVel: Double
    ) {
        val tapeDist = computePinpointTapeDistance()
        val refDist = tapeDist ?: activeHorizDist
        val stateKnownHeight = if (activeState == HiveCellState.TIPPED_UP) {
            LimelightAimingSubsystem.TIPPED_UP_TAG_HEIGHT_INCHES
        } else {
            LimelightAimingSubsystem.TIPPED_DOWN_TAG_HEIGHT_INCHES
        }

        val mount = LimelightAimingSubsystem.currentCameraMount()
        val solvedPitchDeg = if (tag != null && tag.isValid && refDist != null && refDist > 12.0) {
            AprilTagAimOptimizer.solvePhysicalCameraPitchDeg(refDist, stateKnownHeight, tag.avgTy2dDegrees, mount)
        } else null
        val tagSizeScale = if (tag != null && tag.isValid && tapeDist != null && tag.avgCamSlantDistanceInches > 1.0) {
            AprilTagAimOptimizer.solveLimelightTagSizeScale(tapeDist, stateKnownHeight, tag.avgCamSlantDistanceInches, mount)
        } else null

        val commandedTarget = if (!flywheelsEnabled) {
            0.0
        } else if (useLiveFormulaMode) {
            formulaVel
        } else {
            manualTestVelocity
        }

        val packet = TelemetryPacket()
        packet.put("Mode", if (useLiveFormulaMode) "LIVE_FORMULA" else "MANUAL_TEST")
        packet.put("Target Vel", commandedTarget)
        packet.put("Nectar Vel", intakeLauncher.measuredNectarVelocity)
        packet.put("Pollen Vel", intakeLauncher.measuredPollenVelocity)
        activeHorizDist?.let { packet.put("AprilTag Horiz Dist (in)", it) }
        tapeDist?.let { packet.put("Pinpoint Tape Dist (in)", it) }
        tag?.mt1HorizontalDistanceInches?.let { packet.put("MT1 4-Tag Dist (in)", it) }
        solvedPitchDeg?.let { packet.put("Solved Cam Pitch (deg)", it) }
        tagSizeScale?.let { packet.put("LL TagSize Scale Ratio", it) }
        FtcDashboard.getInstance().sendTelemetryPacket(packet)

        val aimOff = controls.getAimOffsetDegrees(activeHorizDist)
        val servosOpenNow = abs((robot.nectarLauncherServo?.position ?: IntakeLauncherSubsystem.SERVO_REST_POSITION) - IntakeLauncherSubsystem.SERVO_LAUNCH_POSITION) < 0.08
        flightLogger?.log(
            RobotFlightLogger.LogRow(
                phaseOrStep = if (useLiveFormulaMode) "LIVE_FORMULA" else "MANUAL_TEST",
                event = pendingLogEvent,
                odomXIn = odometry.posX,
                odomYIn = odometry.posY,
                odomHeadingDeg = odometry.heading,
                odomVxInPerSec = odometry.velXInchesPerSec,
                odomVyInPerSec = odometry.velYInchesPerSec,
                odomOmegaDegPerSec = odometry.headingVelocityDegPerSec,
                tag = tag,
                effectiveHorizDistIn = activeHorizDist,
                tapeTrueDistIn = tapeDist,
                aimOffsetDeg = aimOff,
                aimErrDeg = controls.lastAimErrorDegrees,
                isAimed = controls.isAimedAtTarget,
                solvedCamPitchDeg = solvedPitchDeg,
                llTagSizeScale = tagSizeScale,
                targetVelTicksPerSec = commandedTarget,
                nectarVelTicksPerSec = intakeLauncher.measuredNectarVelocity,
                pollenVelTicksPerSec = intakeLauncher.measuredPollenVelocity,
                intakePower = intakeLauncher.intakePower,
                servosOpen = servosOpenNow
            )
        )
        pendingLogEvent = ""

        telemetry.addLine("=== SHOOTER & APRILTAG DISTANCE CALIBRATOR ===")
        telemetry.addData("Status", statusBanner)
        telemetry.addData(
            "1. Shooter Mode (B)",
            "%s | Spin (A): %s | Filter (R3): %s",
            if (useLiveFormulaMode) "LIVE FORMULA" else "MANUAL TEST",
            if (flywheelsEnabled) "ON" else "OFF",
            allianceFilter.label
        )
        telemetry.addData(
            "2. Flywheel Vel",
            "Cmd: %.0f | Nectar: %.0f | Pollen: %.0f | Formula@Here: %.0f",
            if (useLiveFormulaMode) formulaVel else manualTestVelocity,
            intakeLauncher.measuredNectarVelocity,
            intakeLauncher.measuredPollenVelocity,
            formulaVel
        )

        if (tag != null && tag.isValid) {
            val mt1Str = tag.mt1HorizontalDistanceInches?.let { String.format(Locale.US, " | MT1: %.1f\"", it) } ?: ""
            val tiltStr = tag.mt1HiveTiltDegrees?.let { String.format(Locale.US, " (%.1f°)", it) } ?: ""
            telemetry.addData(
                "3. AprilTag Dist",
                "Tag #%d (%dt) [%s%s] | Horiz: %.1f\"%s | tx: %+.1f°",
                tag.id,
                tag.tagCount,
                activeState.name,
                tiltStr,
                activeHorizDist ?: 0.0,
                mt1Str,
                tag.txDegrees
            )
        } else {
            telemetry.addData("3. AprilTag Dist", "NO TAG IN VIEW (${allianceFilter.label})")
        }

        if (tapeDist != null) {
            val err = if (activeHorizDist != null) activeHorizDist - tapeDist else Double.NaN
            val verdict = if (err.isNaN()) "NO TAG" else if (abs(err) <= 1.5) "PASS (<=1.5\")" else "CHECK SCALE/MOUNT"
            telemetry.addData(
                "4. Tape-Measure Vet (X)",
                "True(Pinpoint): %.1f\" | Err: %+.2f\" [%s] (Anchor cfg: %.0f\")",
                tapeDist,
                if (err.isNaN()) 0.0 else err,
                verdict,
                tapeAnchorConfigInches
            )
        } else {
            telemetry.addData(
                "4. Tape-Measure Vet (X)",
                "Not anchored — place robot at %.0f\" (GP1 D-Pad L/R) & press GP1 X",
                tapeAnchorConfigInches
            )
        }

        if (solvedPitchDeg != null || tagSizeScale != null) {
            val pitchStr = solvedPitchDeg?.let {
                String.format(Locale.US, "TrueCamPitch: %.1f° (cfg %.1f°)", it, LimelightAimingSubsystem.CAMERA_PITCH_UP_DEGREES)
            } ?: "Pitch: N/A"
            val scaleStr = tagSizeScale?.let {
                val effMm = AprilTagAimOptimizer.FMAP_CONFIGURED_TAG_SIZE_MM * it
                val warn = if (abs(it - 1.0) > 0.06) " FIX LL UI->82.5mm!" else " OK"
                String.format(Locale.US, " | Scale: %.2fx (%.1fmm%s)", it, effMm, warn)
            } ?: ""
            telemetry.addData("5. Limelight Mount Diag", "%s%s", pitchStr, scaleStr)
        }

        val fit = latestFit
        if (fit != null) {
            telemetry.addData(
                "6. Fitted Formula (%d pts)",
                "TARGET_VEL=%.0f @56\" | STEP=%.1f /10\" (%.2f/in) | MaxErr=%.0f | R²=%.3f",
                fit.sampleCount,
                fit.targetVelocityAtBase,
                fit.velocityStepPer10In,
                fit.slopeTicksPerIn,
                fit.maxResidualTicks,
                fit.rSquared
            )
        } else {
            val recent = recordedSamples.takeLast(3).joinToString(", ") {
                String.format(Locale.US, "%.0f\"->%.0f", it.distanceInches, it.velocityTicksPerSec)
            }
            telemetry.addData(
                "6. Samples (Y=Log, Back+Y=Undo)",
                "%d pts [%s] (Record >=2 spots >=4\" apart to auto-fit)",
                recordedSamples.size,
                recent.ifEmpty { "none" }
            )
        }

        flightLogger?.let { logger ->
            telemetry.addData("7. Flight Log", "%s (%d rows)", logger.logFile.name, logger.rowsQueuedCount)
        }

        telemetry.update()
    }
}
