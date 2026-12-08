package org.firstinspires.ftc.teamcode.subsystems

import com.acmerobotics.dashboard.config.Config
import org.firstinspires.ftc.teamcode.vision.HiveCellState
import org.firstinspires.ftc.teamcode.vision.LimelightAimingSubsystem
import java.io.BufferedWriter
import java.io.File
import java.io.FileWriter
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.concurrent.ConcurrentLinkedQueue
import java.util.concurrent.atomic.AtomicBoolean

/**
 * Zero-jitter asynchronous CSV Black-Box Flight & Calibration Logger.
 *
 * Stores per-run CSV logs on the REV Control Hub at `/sdcard/FIRST/logs/` (plus `latest_run.csv`)
 * so telemetry, AprilTag distances, solved camera mount diagnostics, flywheel RPM recovery dips,
 * and autonomous step transitions can be pulled and analyzed after any match or tuning session.
 */
@Config
class RobotFlightLogger(
    opModeTag: String,
    private val logDir: File = File(DEFAULT_LOG_DIR_PATH),
    private val sampleIntervalMs: Long = DEFAULT_SAMPLE_INTERVAL_MS,
    private val maxRetainedLogs: Int = MAX_RETAINED_LOG_FILES,
    private val clockMs: () -> Long = System::currentTimeMillis
) : AutoCloseable {

    data class LogRow(
        val phaseOrStep: String = "",
        val event: String = "",
        val odomXIn: Double = Double.NaN,
        val odomYIn: Double = Double.NaN,
        val odomHeadingDeg: Double = Double.NaN,
        val odomVxInPerSec: Double = Double.NaN,
        val odomVyInPerSec: Double = Double.NaN,
        val odomOmegaDegPerSec: Double = Double.NaN,
        val tag: LimelightAimingSubsystem.AprilTagTarget? = null,
        val effectiveHorizDistIn: Double? = null,
        val tapeTrueDistIn: Double? = null,
        val aimOffsetDeg: Double? = null,
        val aimErrDeg: Double? = null,
        val isAimed: Boolean = false,
        val solvedCamPitchDeg: Double? = null,
        val llTagSizeScale: Double? = null,
        val targetVelTicksPerSec: Double = 0.0,
        val nectarVelTicksPerSec: Double = 0.0,
        val pollenVelTicksPerSec: Double = 0.0,
        val intakePower: Double = 0.0,
        val servosOpen: Boolean = false
    )

    companion object {
        @JvmField var LOGGING_ENABLED = true
        const val DEFAULT_LOG_DIR_PATH = "/sdcard/FIRST/logs"
        const val LATEST_LOG_FILENAME = "latest_run.csv"
        const val DEFAULT_SAMPLE_INTERVAL_MS = 40L // 25 Hz continuous + instant discrete events
        const val MAX_RETAINED_LOG_FILES = 30

        const val CSV_HEADER =
            "elapsed_ms,loop_dt_ms,phase_or_step,event," +
                "odom_x_in,odom_y_in,odom_heading_deg,odom_vx_in_s,odom_vy_in_s,odom_omega_deg_s," +
                "tag_id,tag_count,hive_state,horiz_dist_in,slant_3d_dist_in,mt1_dist_in,tape_true_dist_in," +
                "tag_height_in,mt1_tilt_deg,tx_deg,ty_deg,aim_offset_deg,aim_err_deg,is_aimed," +
                "solved_cam_pitch_deg,ll_tag_size_scale," +
                "target_vel_ticks_s,nectar_vel_ticks_s,pollen_vel_ticks_s,intake_power,servos_open"

        private fun sanitizeTag(raw: String): String =
            raw.replace(Regex("[^A-Za-z0-9_-]+"), "_").trim('_').ifEmpty { "opmode" }

        private fun csvEscape(text: String): String {
            if (text.isEmpty()) return ""
            val clean = text.replace('\n', ' ').replace('\r', ' ')
            return if (clean.contains(',') || clean.contains('"')) {
                "\"${clean.replace("\"", "\"\"")}\""
            } else {
                clean
            }
        }

        private fun fmt(value: Double?, decimals: Int = 2): String {
            if (value == null || !value.isFinite()) return ""
            return String.format(Locale.US, "%.${decimals}f", value)
        }
    }

    private val queue = ConcurrentLinkedQueue<String>()
    private val running = AtomicBoolean(false)
    private val closed = AtomicBoolean(false)
    private var startTimeMs = 0L
    private var lastCallMs = 0L
    private var lastPeriodicWriteMs = -1_000_000L
    private var writerThread: Thread? = null

    val logFile: File
    var rowsQueuedCount: Int = 0
        private set

    init {
        val stamp = SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date(clockMs()))
        val safeName = sanitizeTag(opModeTag)
        logFile = File(logDir, "${stamp}_${safeName}.csv")
        startWriterIfEnabled()
    }

    private fun startWriterIfEnabled() {
        if (!LOGGING_ENABLED) return
        try {
            logDir.mkdirs()
            pruneOldLogs()
            startTimeMs = clockMs()
            lastCallMs = startTimeMs
            queue.offer(CSV_HEADER)
            running.set(true)
            writerThread = Thread({
                var writer: BufferedWriter? = null
                try {
                    writer = BufferedWriter(FileWriter(logFile, false), 16_384)
                    var lastFlushMs = System.currentTimeMillis()
                    while (running.get() || queue.isNotEmpty()) {
                        var wroteAny = false
                        while (true) {
                            val line = queue.poll() ?: break
                            writer.write(line)
                            writer.newLine()
                            wroteAny = true
                        }
                        val now = System.currentTimeMillis()
                        if (wroteAny && (now - lastFlushMs) >= 500L) {
                            writer.flush()
                            lastFlushMs = now
                        }
                        if (!wroteAny && running.get()) {
                            try {
                                Thread.sleep(25L)
                            } catch (_: InterruptedException) {
                                break
                            }
                        }
                    }
                    // Final drain on shutdown
                    while (true) {
                        val line = queue.poll() ?: break
                        writer.write(line)
                        writer.newLine()
                    }
                    writer.flush()
                } catch (_: Throwable) {
                    // Never crash robot OpMode if storage is unavailable
                } finally {
                    try {
                        writer?.close()
                    } catch (_: Throwable) {}
                }
            }, "BioBuzz-FlightLogger").apply {
                isDaemon = true
                start()
            }
        } catch (_: Throwable) {
            running.set(false)
        }
    }

    private fun pruneOldLogs() {
        try {
            val csvFiles = logDir.listFiles { f ->
                f.isFile && f.name.endsWith(".csv") && f.name != LATEST_LOG_FILENAME
            }?.sortedBy { it.name } ?: return
            val excess = csvFiles.size - (maxRetainedLogs - 1).coerceAtLeast(1)
            if (excess > 0) {
                for (i in 0 until excess) {
                    csvFiles[i].delete()
                }
            }
        } catch (_: Throwable) {}
    }

    /**
     * Enqueues a telemetry/event row in <10 microseconds (non-blocking).
     * Rows with a non-empty [LogRow.event] bypass [sampleIntervalMs] throttling so discrete events
     * (calibration samples, step transitions, tag locks) are always captured immediately.
     */
    fun log(row: LogRow) {
        if (!LOGGING_ENABLED || !running.get()) return
        val now = clockMs()
        val elapsed = (now - startTimeMs).coerceAtLeast(0L)
        val dt = (now - lastCallMs).coerceAtLeast(0L)
        lastCallMs = now

        val isDiscreteEvent = row.event.isNotEmpty()
        if (!isDiscreteEvent && (now - lastPeriodicWriteMs) < sampleIntervalMs) {
            return
        }
        if (!isDiscreteEvent) {
            lastPeriodicWriteMs = now
        }

        val t = row.tag
        val validTag = t != null && t.isValid
        val horizDist = row.effectiveHorizDistIn ?: if (validTag) t?.horizontalDistanceInches else null
        val line = buildString(220) {
            append(elapsed).append(',')
            append(dt).append(',')
            append(csvEscape(row.phaseOrStep)).append(',')
            append(csvEscape(row.event)).append(',')
            append(fmt(row.odomXIn)).append(',')
            append(fmt(row.odomYIn)).append(',')
            append(fmt(row.odomHeadingDeg)).append(',')
            append(fmt(row.odomVxInPerSec)).append(',')
            append(fmt(row.odomVyInPerSec)).append(',')
            append(fmt(row.odomOmegaDegPerSec)).append(',')
            append(if (validTag) t!!.id.toString() else "").append(',')
            append(if (validTag) t!!.tagCount.toString() else "0").append(',')
            append(if (validTag) t!!.hiveState.name else "").append(',')
            append(fmt(horizDist)).append(',')
            append(fmt(if (validTag) t?.distanceInches else null)).append(',')
            append(fmt(if (validTag) t?.mt1HorizontalDistanceInches else null)).append(',')
            append(fmt(row.tapeTrueDistIn)).append(',')
            append(fmt(if (validTag) t?.avgTagHeightInches else null)).append(',')
            append(fmt(if (validTag) t?.mt1HiveTiltDegrees else null)).append(',')
            append(fmt(if (validTag) t?.txDegrees else null)).append(',')
            append(fmt(if (validTag) t?.avgTy2dDegrees else null)).append(',')
            append(fmt(row.aimOffsetDeg)).append(',')
            append(fmt(row.aimErrDeg)).append(',')
            append(if (row.isAimed) '1' else '0').append(',')
            append(fmt(row.solvedCamPitchDeg)).append(',')
            append(fmt(row.llTagSizeScale, 3)).append(',')
            append(fmt(row.targetVelTicksPerSec, 1)).append(',')
            append(fmt(row.nectarVelTicksPerSec, 1)).append(',')
            append(fmt(row.pollenVelTicksPerSec, 1)).append(',')
            append(fmt(row.intakePower, 2)).append(',')
            append(if (row.servosOpen) '1' else '0')
        }
        queue.offer(line)
        rowsQueuedCount++
    }

    override fun close() {
        if (!closed.compareAndSet(false, true)) return
        running.set(false)
        writerThread?.let { thread ->
            try {
                thread.join(750L)
            } catch (_: InterruptedException) {}
        }
        // Mirror completed log to `latest_run.csv` for quick single-file capture
        try {
            if (logFile.exists() && logFile.length() > 0L) {
                logFile.copyTo(File(logDir, LATEST_LOG_FILENAME), overwrite = true)
            }
        } catch (_: Throwable) {}
    }
}
