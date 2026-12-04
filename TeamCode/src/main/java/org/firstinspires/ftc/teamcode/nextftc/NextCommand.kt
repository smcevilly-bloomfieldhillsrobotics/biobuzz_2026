package org.firstinspires.ftc.teamcode.nextftc

/**
 * NextFTC Command Interface & Builders (https://nextftc.dev/).
 */
interface NextCommand {
    fun start() {}
    fun execute() {}
    fun isFinished(): Boolean = true
    fun end(interrupted: Boolean) {}
}

class InstantCommand(private val action: () -> Unit) : NextCommand {
    override fun start() {
        action()
    }
    override fun isFinished(): Boolean = true
}

class DelayCommand(
    private val durationMs: Long,
    private val clockMs: () -> Long = System::currentTimeMillis
) : NextCommand {
    private var startTimeMs = 0L

    override fun start() {
        startTimeMs = clockMs()
    }

    override fun isFinished(): Boolean =
        (clockMs() - startTimeMs) >= durationMs
}

/**
 * Evaluates [supplier] lazily when [start] is called so dynamic trajectories always build
 * from the robot's live pose rather than a stale compile-time pose.
 */
class DeferredCommand(private val supplier: () -> NextCommand) : NextCommand {
    private var delegate: NextCommand? = null

    override fun start() {
        delegate = supplier().also { it.start() }
    }

    override fun execute() {
        delegate?.execute()
    }

    override fun isFinished(): Boolean = delegate?.isFinished() ?: true

    override fun end(interrupted: Boolean) {
        delegate?.end(interrupted)
        delegate = null
    }
}

class SeriesCommand(private val commands: List<NextCommand>) : NextCommand {
    private var currentIndex = 0
    private var currentStarted = false

    override fun start() {
        currentIndex = 0
        currentStarted = false
    }

    override fun execute() {
        while (currentIndex < commands.size) {
            val cmd = commands[currentIndex]
            if (!currentStarted) {
                cmd.start()
                currentStarted = true
            }
            cmd.execute()
            if (cmd.isFinished()) {
                cmd.end(false)
                currentIndex++
                currentStarted = false
                // Continue immediately if cmd was an InstantCommand; stop after advancing one active step
                if (cmd !is InstantCommand) break
            } else {
                break
            }
        }
    }

    override fun isFinished(): Boolean = currentIndex >= commands.size

    override fun end(interrupted: Boolean) {
        if (interrupted && currentIndex < commands.size && currentStarted) {
            commands[currentIndex].end(true)
        }
    }
}

class ParallelCommand(private val commands: List<NextCommand>) : NextCommand {
    private val finished = BooleanArray(commands.size)

    override fun start() {
        finished.fill(false)
        commands.forEach { it.start() }
    }

    override fun execute() {
        for (i in commands.indices) {
            if (!finished[i]) {
                commands[i].execute()
                if (commands[i].isFinished()) {
                    commands[i].end(false)
                    finished[i] = true
                }
            }
        }
    }

    override fun isFinished(): Boolean = finished.all { it }

    override fun end(interrupted: Boolean) {
        if (interrupted) {
            for (i in commands.indices) {
                if (!finished[i]) {
                    commands[i].end(true)
                }
            }
        }
    }
}

fun series(vararg commands: NextCommand): NextCommand = SeriesCommand(commands.toList())
fun parallel(vararg commands: NextCommand): NextCommand = ParallelCommand(commands.toList())
fun delay(durationMs: Long, clockMs: () -> Long = System::currentTimeMillis): NextCommand = DelayCommand(durationMs, clockMs)
fun instant(action: () -> Unit): NextCommand = InstantCommand(action)
fun deferred(supplier: () -> NextCommand): NextCommand = DeferredCommand(supplier)
