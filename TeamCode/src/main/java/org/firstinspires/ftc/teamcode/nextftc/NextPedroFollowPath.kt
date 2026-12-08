package org.firstinspires.ftc.teamcode.nextftc

import com.pedropathing.follower.Follower
import com.pedropathing.paths.Path
import org.firstinspires.ftc.teamcode.auto.PassThroughMode

/**
 * NextFTC Pedro Pathing Follow Path Command (https://nextftc.dev/).
 * Natively wraps Pedro Pathing 3.0 Follower path execution into a NextCommand.
 */
class NextPedroFollowPath(
    private val follower: Follower,
    private val path: Path,
    private val timeoutMs: Long = 6000L,
    private val clockMs: () -> Long = System::currentTimeMillis,
    private val updateFollowerInline: Boolean = false,
    private val passThroughMode: PassThroughMode = PassThroughMode.NONE,
    private val onPassThroughModeChange: ((PassThroughMode) -> Unit)? = null,
    private val onProgress: (() -> Unit)? = null,
    private val onTimeout: ((Path) -> Unit)? = null
) : NextCommand {

    private var startTimeMs = 0L
    var timedOut = false
        private set

    override fun start() {
        startTimeMs = clockMs()
        timedOut = false
        follower.follow(path)
        onPassThroughModeChange?.invoke(passThroughMode)
        onProgress?.invoke()
        if (updateFollowerInline) {
            follower.update()
        }
    }

    override fun execute() {
        onProgress?.invoke()
        if (updateFollowerInline) {
            follower.update()
        }
    }

    override fun isFinished(): Boolean {
        if (!follower.isBusy()) return true
        if (clockMs() - startTimeMs >= timeoutMs) {
            timedOut = true
            onTimeout?.invoke(path)
            return true
        }
        return false
    }

    override fun end(interrupted: Boolean) {
        onPassThroughModeChange?.invoke(PassThroughMode.NONE)
        val isBlending = (passThroughMode == PassThroughMode.FAST) ||
            (passThroughMode == PassThroughMode.ALIGNED) ||
            (passThroughMode == PassThroughMode.GARDEN_ALIGN)
        if (interrupted || timedOut || !isBlending) {
            follower.stop()
        }
    }
}

fun followPath(
    follower: Follower,
    path: Path,
    timeoutMs: Long = 6000L,
    clockMs: () -> Long = System::currentTimeMillis,
    updateFollowerInline: Boolean = false,
    passThrough: Boolean = false,
    passThroughMode: PassThroughMode = if (passThrough) PassThroughMode.ALIGNED else PassThroughMode.NONE,
    onPassThroughChange: ((Boolean) -> Unit)? = null,
    onPassThroughModeChange: ((PassThroughMode) -> Unit)? = null,
    onProgress: (() -> Unit)? = null,
    onTimeout: ((Path) -> Unit)? = null
): NextCommand = NextPedroFollowPath(
    follower = follower,
    path = path,
    timeoutMs = timeoutMs,
    clockMs = clockMs,
    updateFollowerInline = updateFollowerInline,
    passThroughMode = passThroughMode,
    onPassThroughModeChange = { mode ->
        onPassThroughModeChange?.invoke(mode)
        val blending = (mode == PassThroughMode.FAST) ||
            (mode == PassThroughMode.ALIGNED) ||
            (mode == PassThroughMode.GARDEN_ALIGN)
        onPassThroughChange?.invoke(blending)
    },
    onProgress = onProgress,
    onTimeout = onTimeout
)
