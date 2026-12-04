package org.firstinspires.ftc.teamcode.nextftc

import com.pedropathing.follower.Follower
import com.pedropathing.paths.Path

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
    private val passThrough: Boolean = false,
    private val onPassThroughChange: ((Boolean) -> Unit)? = null,
    private val onTimeout: ((Path) -> Unit)? = null
) : NextCommand {

    private var startTimeMs = 0L
    var timedOut = false
        private set

    override fun start() {
        startTimeMs = clockMs()
        timedOut = false
        follower.follow(path)
        onPassThroughChange?.invoke(passThrough)
        if (updateFollowerInline) {
            follower.update()
        }
    }

    override fun execute() {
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
        onPassThroughChange?.invoke(false)
        if (interrupted || timedOut || !follower.isBusy()) {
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
    onPassThroughChange: ((Boolean) -> Unit)? = null,
    onTimeout: ((Path) -> Unit)? = null
): NextCommand = NextPedroFollowPath(
    follower = follower,
    path = path,
    timeoutMs = timeoutMs,
    clockMs = clockMs,
    updateFollowerInline = updateFollowerInline,
    passThrough = passThrough,
    onPassThroughChange = onPassThroughChange,
    onTimeout = onTimeout
)
