package org.firstinspires.ftc.teamcode.auto

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import java.util.Locale

enum class AutoMenuMode(val displayName: String) {
    QUICK("QUICK"),
    ADVANCED("ADVANCED");

    fun toggle(): AutoMenuMode = if (this == QUICK) ADVANCED else QUICK
}

enum class QuickStrategy(val displayName: String) {
    FOUR_CYCLE("4-CYCLE"),
    THREE_CYCLE("3-CYCLE"),
    TWO_CYCLE("2-CYCLE"),
    ONE_CYCLE("1-CYCLE"),
    CUSTOM("CUSTOM");

    companion object {
        @JvmStatic
        val SELECTABLE_PRESETS: List<QuickStrategy> = listOf(
            FOUR_CYCLE,
            THREE_CYCLE,
            TWO_CYCLE,
            ONE_CYCLE
        )
    }
}

enum class QuickPriority(val displayName: String) {
    GARDEN_FIRST("GARDEN FIRST"),
    FLOWERS_FIRST("FLOWERS FIRST");

    fun toggle(): QuickPriority =
        if (this == GARDEN_FIRST) FLOWERS_FIRST else GARDEN_FIRST
}

/**
 * Pure-Kotlin Quick/Advanced menu controller and preset generator for [UniversalAutoOpMode].
 *
 * Keeps all preset math, alliance-relative `GARDEN SIDE` / `PARK SIDE` mapping, menu entry
 * construction, and route summaries decoupled from Android / FTC hardware APIs so every branch
 * can be verified directly in JVM unit tests and closed-loop simulations.
 */
object AutoQuickMenu {

    data class MenuEntry(
        val label: String,
        val value: () -> String,
        val onNext: () -> Unit,
        val onPrev: () -> Unit
    )

    data class DetectedPreset(
        val strategy: QuickStrategy,
        val priority: QuickPriority
    )

    fun gardenFlowerFor(alliance: AllianceColor): PickupTarget =
        if (alliance == AllianceColor.BLUE) PickupTarget.BLUE_GARDEN_SIDE else PickupTarget.RED_GARDEN_SIDE

    fun parkFlowerFor(alliance: AllianceColor): PickupTarget =
        if (alliance == AllianceColor.BLUE) PickupTarget.BLUE_PARK_SIDE else PickupTarget.RED_PARK_SIDE

    /**
     * Computes the default scoring side for [cycleNum] (`2`, `3`, or `4`) given [startSide] and [alliance]:
     * - Starting on `GARDEN SIDE`: initial shot (`C1`) tips the Hive -> `C2`, `C3`, and `C4` default to
     *   the opposite side (`PARK SIDE`).
     * - Starting on `PARK SIDE`: 2 cycles (`C1` + `C2`) are required to tip the Hive -> `C2` stays on
     *   `PARK SIDE`, while `C3` and `C4` default to the opposite side (`GARDEN SIDE`).
     */
    @JvmStatic
    fun defaultShootSideForCycle(
        cycleNum: Int,
        startSide: StartSide,
        alliance: AllianceColor
    ): StartSide {
        val startOnGardenSide = startSide.isGardenSideFor(alliance)
        return if (startOnGardenSide) {
            startSide.opposite()
        } else {
            if (cycleNum <= 2) startSide else startSide.opposite()
        }
    }

    @JvmStatic
    fun applyDefaultCycleSidesForStart(config: AutoConfig) {
        config.cycle2.side = defaultShootSideForCycle(2, config.startSide, config.alliance)
        config.cycle3.side = defaultShootSideForCycle(3, config.startSide, config.alliance)
        config.cycle4.side = defaultShootSideForCycle(4, config.startSide, config.alliance)
    }

    fun defaultShootSideFor(target: PickupTarget, alliance: AllianceColor): StartSide = when (target) {
        PickupTarget.RED_PARK_SIDE, PickupTarget.BLUE_PARK_SIDE -> StartSide.parkSideFor(alliance)
        PickupTarget.GARDEN, PickupTarget.RED_GARDEN_SIDE, PickupTarget.BLUE_GARDEN_SIDE -> StartSide.gardenSideFor(alliance)
        PickupTarget.NONE -> StartSide.gardenSideFor(alliance)
    }

    /**
     * Applies [strategy] and [priority] to [config] using [config]'s current `alliance` and
     * `startSide`, while preserving match-specific overrides (`startDelay`, `parkTarget`,
     * `aprilTagMode`) and applying [shootPos] (`ANGLED` or `STRAIGHT`) across C1–C4.
     */
    fun applyPreset(
        config: AutoConfig,
        strategy: QuickStrategy,
        priority: QuickPriority,
        shootPos: ShootPos = config.c1Shoot
    ) {
        if (strategy == QuickStrategy.CUSTOM) return

        val alliance = config.alliance
        val startOnGardenSide = config.startSide.isGardenSideFor(alliance)
        val gardenFlower = gardenFlowerFor(alliance)
        val parkFlower = parkFlowerFor(alliance)
        val nearFlower = if (startOnGardenSide) gardenFlower else parkFlower
        val otherFlower = if (startOnGardenSide) parkFlower else gardenFlower

        val pickupTargets: List<PickupTarget> = when (strategy) {
            QuickStrategy.FOUR_CYCLE -> when (priority) {
                QuickPriority.GARDEN_FIRST -> listOf(PickupTarget.GARDEN, gardenFlower, parkFlower)
                QuickPriority.FLOWERS_FIRST -> listOf(nearFlower, otherFlower, PickupTarget.GARDEN)
            }
            QuickStrategy.THREE_CYCLE -> when (priority) {
                QuickPriority.GARDEN_FIRST -> listOf(PickupTarget.GARDEN, nearFlower)
                QuickPriority.FLOWERS_FIRST -> listOf(nearFlower, otherFlower)
            }
            QuickStrategy.TWO_CYCLE -> when (priority) {
                QuickPriority.GARDEN_FIRST -> listOf(PickupTarget.GARDEN)
                QuickPriority.FLOWERS_FIRST -> listOf(nearFlower)
            }
            QuickStrategy.ONE_CYCLE -> emptyList()
            QuickStrategy.CUSTOM -> return
        }

        config.pathMode = PathMode.FASTEST
        config.c1Shoot = shootPos
        config.parkRoute = TraverseRoute.CORRIDOR

        fun assignCycle(cycleNum: Int, cycle: CycleConfig, target: PickupTarget) {
            cycle.target = target
            cycle.route = TraverseRoute.CORRIDOR
            cycle.shootPos = shootPos
            cycle.side = defaultShootSideForCycle(cycleNum, config.startSide, alliance)
            cycle.waitCondition = CycleWaitCondition.NONE
            cycle.waitDelaySec = 1.0
            cycle.maxMoveWaitSec = 0.0
        }

        assignCycle(2, config.cycle2, pickupTargets.getOrElse(0) { PickupTarget.NONE })
        assignCycle(3, config.cycle3, pickupTargets.getOrElse(1) { PickupTarget.NONE })
        assignCycle(4, config.cycle4, pickupTargets.getOrElse(2) { PickupTarget.NONE })
        config.sanitizeForAlliance()
    }

    /**
     * Returns the common [ShootPos] if C1 and all active pickup cycles use the same shooting
     * position (`ANGLED` or `STRAIGHT`), or `null` if they were mixed in Advanced mode.
     */
    fun uniformShootPosOrNull(config: AutoConfig): ShootPos? {
        val base = config.c1Shoot
        for (cycle in listOf(config.cycle2, config.cycle3, config.cycle4)) {
            if (cycle.target == PickupTarget.NONE) break
            if (cycle.shootPos != base) return null
        }
        return base
    }

    private fun applyQuickShootPos(config: AutoConfig, shootPos: ShootPos) {
        config.c1Shoot = shootPos
        config.cycle2.shootPos = shootPos
        config.cycle3.shootPos = shootPos
        config.cycle4.shootPos = shootPos
    }

    /**
     * Detects whether [config] matches one of the built-in Quick presets, preserving
     * [preferredPriority] for `1-CYCLE` (which has no pickups) and `CUSTOM`.
     */
    fun detectPreset(
        config: AutoConfig,
        preferredPriority: QuickPriority = QuickPriority.GARDEN_FIRST
    ): DetectedPreset {
        val candidatePriorities = listOf(preferredPriority, preferredPriority.toggle())
        for (strategy in QuickStrategy.SELECTABLE_PRESETS) {
            for (priority in candidatePriorities) {
                val probe = deepCopy(config)
                applyPreset(probe, strategy, priority, config.c1Shoot)
                if (matchesPresetShape(config, probe)) {
                    val resolvedPriority = if (strategy == QuickStrategy.ONE_CYCLE) preferredPriority else priority
                    return DetectedPreset(strategy, resolvedPriority)
                }
            }
        }
        return DetectedPreset(QuickStrategy.CUSTOM, preferredPriority)
    }

    private fun matchesPresetShape(actual: AutoConfig, expected: AutoConfig): Boolean {
        if (actual.pathMode != expected.pathMode) return false
        if (actual.c1Shoot != expected.c1Shoot) return false

        val actualCycles = listOf(actual.cycle2, actual.cycle3, actual.cycle4)
        val expectedCycles = listOf(expected.cycle2, expected.cycle3, expected.cycle4)

        for (i in actualCycles.indices) {
            val a = actualCycles[i]
            val e = expectedCycles[i]
            if (a.target != e.target) return false
            if (e.target == PickupTarget.NONE) {
                // Once a cycle is NONE, subsequent cycles are never executed by UniversalAutoProgram
                return true
            }
            if (a.shootPos != e.shootPos) return false
            if (a.side != e.side) return false
            if (a.waitCondition != e.waitCondition) return false
        }
        return true
    }

    fun deepCopy(config: AutoConfig): AutoConfig = config.copy(
        cycle2 = config.cycle2.copy(),
        cycle3 = config.cycle3.copy(),
        cycle4 = config.cycle4.copy()
    )

    fun nextStrategy(current: QuickStrategy): QuickStrategy {
        val list = QuickStrategy.SELECTABLE_PRESETS
        val idx = list.indexOf(current)
        return if (idx < 0) list.first() else list[(idx + 1) % list.size]
    }

    fun prevStrategy(current: QuickStrategy): QuickStrategy {
        val list = QuickStrategy.SELECTABLE_PRESETS
        val idx = list.indexOf(current)
        return if (idx < 0) list.last() else list[(idx - 1 + list.size) % list.size]
    }

    fun formatStartPosition(config: AutoConfig): String {
        val isBlue = config.alliance == AllianceColor.BLUE
        val isAud = config.startSide == StartSide.AUDIENCE
        val sideLabel = config.startSide.toFieldSideName(config.alliance)
        val wallLabel = if (isAud) "Audience Wall" else "Far Wall"

        val tileAndSeam = if (!isBlue) {
            if (isAud) {
                if (config.c1Shoot == ShootPos.ANGLED) "Tile 2, X=24\" Seam" else "Tile 3, X=48.25\""
            } else {
                if (config.c1Shoot == ShootPos.ANGLED) "Tile 32, X=24\" Seam" else "Tile 33, X=72\" Seam"
            }
        } else {
            if (isAud) {
                if (config.c1Shoot == ShootPos.ANGLED) "Tile 5, X=120\" Seam" else "Tile 4, X=72\" Seam"
            } else {
                if (config.c1Shoot == ShootPos.ANGLED) "Tile 35, X=120\" Seam" else "Tile 34, X=95.75\""
            }
        }
        return "$sideLabel | $tileAndSeam ($wallLabel)"
    }

    fun formatPlanSummary(config: AutoConfig): String {
        val parts = mutableListOf<String>()
        if (config.startDelay > 0) {
            parts.add("Wait ${config.startDelay}s")
        }
        parts.add(if (config.c1Shoot == ShootPos.STRAIGHT) "C1(STR)" else "C1")

        val cycles = listOf(config.cycle2, config.cycle3, config.cycle4)
        for (cycle in cycles) {
            if (cycle.target == PickupTarget.NONE) break
            val waitBadge = when (cycle.waitCondition) {
                CycleWaitCondition.NONE -> ""
                CycleWaitCondition.TIME_DELAY -> String.format(Locale.US, "[+%.1fs] ", cycle.waitDelaySec)
                CycleWaitCondition.APRIL_TAG_MOVED -> {
                    if (cycle.maxMoveWaitSec > 0.0) {
                        String.format(Locale.US, "[TagMove<=%.1fs] ", cycle.maxMoveWaitSec)
                    } else {
                        "[TagMove] "
                    }
                }
            }
            parts.add("$waitBadge${cycle.target.toShortPlanLabel()}")
        }

        parts.add(config.parkTarget.toShortPlanLabel(config.alliance))
        return parts.joinToString(" -> ")
    }

    private inline fun <reified T : Enum<T>> nextEnum(current: T): T {
        val vals = enumValues<T>()
        return vals[(current.ordinal + 1) % vals.size]
    }

    private inline fun <reified T : Enum<T>> prevEnum(current: T): T {
        val vals = enumValues<T>()
        return vals[(current.ordinal - 1 + vals.size) % vals.size]
    }

    /**
     * Builds the ordered Driver Station menu rows for either [AutoMenuMode.QUICK] or
     * [AutoMenuMode.ADVANCED].
     */
    @JvmOverloads
    fun buildEntries(
        config: AutoConfig,
        lockedAlliance: AllianceColor?,
        menuMode: AutoMenuMode,
        preferredPriority: QuickPriority,
        onManualStartOverride: (() -> Unit)? = null,
        onPriorityChanged: (QuickPriority) -> Unit
    ): List<MenuEntry> = when (menuMode) {
        AutoMenuMode.QUICK -> buildQuickEntries(config, lockedAlliance, preferredPriority, onManualStartOverride, onPriorityChanged)
        AutoMenuMode.ADVANCED -> buildAdvancedEntries(config, lockedAlliance, onManualStartOverride)
    }

    private fun buildQuickEntries(
        config: AutoConfig,
        lockedAlliance: AllianceColor?,
        preferredPriority: QuickPriority,
        onManualStartOverride: (() -> Unit)?,
        onPriorityChanged: (QuickPriority) -> Unit
    ): List<MenuEntry> {
        val detected = detectPreset(config, preferredPriority)
        val showPriority = detected.strategy != QuickStrategy.ONE_CYCLE && detected.strategy != QuickStrategy.CUSTOM

        return buildList {
            if (lockedAlliance == null) {
                add(MenuEntry(
                    label = "Alliance",
                    value = { config.alliance.name },
                    onNext = { config.switchAlliance(nextEnum(config.alliance)) },
                    onPrev = { config.switchAlliance(prevEnum(config.alliance)) }
                ))
            }

            add(MenuEntry(
                label = "Strategy",
                value = { detected.strategy.displayName },
                onNext = {
                    val target = nextStrategy(detected.strategy)
                    applyPreset(config, target, detected.priority)
                },
                onPrev = {
                    val target = prevStrategy(detected.strategy)
                    applyPreset(config, target, detected.priority)
                }
            ))

            if (showPriority) {
                add(MenuEntry(
                    label = "Priority",
                    value = { detected.priority.displayName },
                    onNext = {
                        val nextPri = detected.priority.toggle()
                        onPriorityChanged(nextPri)
                        applyPreset(config, detected.strategy, nextPri)
                    },
                    onPrev = {
                        val prevPri = detected.priority.toggle()
                        onPriorityChanged(prevPri)
                        applyPreset(config, detected.strategy, prevPri)
                    }
                ))
            }

            add(MenuEntry(
                label = "Start Side",
                value = { config.startSide.toFieldSideName(config.alliance) },
                onNext = {
                    onManualStartOverride?.invoke()
                    config.startSide = config.startSide.opposite()
                    if (detected.strategy != QuickStrategy.CUSTOM) {
                        applyPreset(config, detected.strategy, detected.priority)
                    }
                },
                onPrev = {
                    onManualStartOverride?.invoke()
                    config.startSide = config.startSide.opposite()
                    if (detected.strategy != QuickStrategy.CUSTOM) {
                        applyPreset(config, detected.strategy, detected.priority)
                    }
                }
            ))

            add(MenuEntry(
                label = "Shoot Pos",
                value = { uniformShootPosOrNull(config)?.name ?: "MIXED" },
                onNext = {
                    onManualStartOverride?.invoke()
                    val current = uniformShootPosOrNull(config)
                    val nextPos = if (current == ShootPos.ANGLED) ShootPos.STRAIGHT else ShootPos.ANGLED
                    applyQuickShootPos(config, nextPos)
                },
                onPrev = {
                    onManualStartOverride?.invoke()
                    val current = uniformShootPosOrNull(config)
                    val prevPos = if (current == ShootPos.STRAIGHT) ShootPos.ANGLED else ShootPos.STRAIGHT
                    applyQuickShootPos(config, prevPos)
                }
            ))

            add(MenuEntry(
                label = "Start Delay",
                value = { "${config.startDelay}s" },
                onNext = { config.startDelay = (config.startDelay + 1).coerceAtMost(15) },
                onPrev = { config.startDelay = (config.startDelay - 1).coerceAtLeast(0) }
            ))

            add(MenuEntry(
                label = "End Game Park",
                value = { config.parkTarget.toFieldParkName(config.alliance) },
                onNext = { config.parkTarget = nextEnum(config.parkTarget) },
                onPrev = { config.parkTarget = prevEnum(config.parkTarget) }
            ))

            add(MenuEntry(
                label = "AprilTag Mode",
                value = { config.aprilTagMode.name },
                onNext = {
                    config.aprilTagMode = nextEnum(config.aprilTagMode)
                    config.strictAprilTag = (config.aprilTagMode != AprilTagMode.OFF)
                },
                onPrev = {
                    config.aprilTagMode = prevEnum(config.aprilTagMode)
                    config.strictAprilTag = (config.aprilTagMode != AprilTagMode.OFF)
                }
            ))
        }
    }

    private fun buildAdvancedEntries(
        config: AutoConfig,
        lockedAlliance: AllianceColor?,
        onManualStartOverride: (() -> Unit)?
    ): List<MenuEntry> {
        val showC3 = config.cycle2.target != PickupTarget.NONE
        val showC4 = showC3 && config.cycle3.target != PickupTarget.NONE
        val showPerCycleRoutes = config.pathMode == PathMode.PER_CYCLE

        fun MutableList<MenuEntry>.addCycleEntries(prefix: String, cycle: CycleConfig) {
            add(MenuEntry(
                label = "$prefix Target",
                value = { cycle.target.toMenuLabel() },
                onNext = { cycle.target = cycle.target.nextForAlliance(config.alliance) },
                onPrev = { cycle.target = cycle.target.prevForAlliance(config.alliance) }
            ))
            if (cycle.target != PickupTarget.NONE) {
                add(MenuEntry(
                    label = "$prefix Start Cond",
                    value = { cycle.waitCondition.name },
                    onNext = { cycle.waitCondition = nextEnum(cycle.waitCondition) },
                    onPrev = { cycle.waitCondition = prevEnum(cycle.waitCondition) }
                ))
                if (cycle.waitCondition == CycleWaitCondition.TIME_DELAY) {
                    add(MenuEntry(
                        label = "$prefix Wait Delay",
                        value = { String.format(Locale.US, "%.1fs", cycle.waitDelaySec) },
                        onNext = { cycle.waitDelaySec = (cycle.waitDelaySec + 0.5).coerceAtMost(15.0) },
                        onPrev = { cycle.waitDelaySec = (cycle.waitDelaySec - 0.5).coerceAtLeast(0.5) }
                    ))
                }
                if (cycle.waitCondition == CycleWaitCondition.APRIL_TAG_MOVED) {
                    add(MenuEntry(
                        label = "$prefix Max Tag Wait",
                        value = {
                            if (cycle.maxMoveWaitSec <= 0.0) "NO TIMEOUT"
                            else String.format(Locale.US, "%.1fs", cycle.maxMoveWaitSec)
                        },
                        onNext = {
                            cycle.maxMoveWaitSec = if (cycle.maxMoveWaitSec <= 0.0) 1.0
                            else (cycle.maxMoveWaitSec + 0.5).coerceAtMost(20.0)
                        },
                        onPrev = {
                            cycle.maxMoveWaitSec = if (cycle.maxMoveWaitSec <= 1.0) 0.0
                            else (cycle.maxMoveWaitSec - 0.5).coerceAtLeast(0.0)
                        }
                    ))
                }
                if (showPerCycleRoutes) {
                    add(MenuEntry(
                        label = "$prefix Route",
                        value = { cycle.route.name },
                        onNext = { cycle.route = nextEnum(cycle.route) },
                        onPrev = { cycle.route = prevEnum(cycle.route) }
                    ))
                }
                add(MenuEntry(
                    label = "$prefix Shoot Side",
                    value = { cycle.side.toFieldSideName(config.alliance) },
                    onNext = { cycle.side = cycle.side.opposite() },
                    onPrev = { cycle.side = cycle.side.opposite() }
                ))
                add(MenuEntry(
                    label = "$prefix Shoot Pos",
                    value = { cycle.shootPos.name },
                    onNext = { cycle.shootPos = nextEnum(cycle.shootPos) },
                    onPrev = { cycle.shootPos = prevEnum(cycle.shootPos) }
                ))
            }
        }

        return buildList {
            if (lockedAlliance == null) {
                add(MenuEntry(
                    label = "Alliance",
                    value = { config.alliance.name },
                    onNext = { config.switchAlliance(nextEnum(config.alliance)) },
                    onPrev = { config.switchAlliance(prevEnum(config.alliance)) }
                ))
            }
            add(MenuEntry(
                label = "Path Mode",
                value = { config.pathMode.name },
                onNext = { config.pathMode = nextEnum(config.pathMode) },
                onPrev = { config.pathMode = prevEnum(config.pathMode) }
            ))
            add(MenuEntry(
                label = "Start Side",
                value = { config.startSide.toFieldSideName(config.alliance) },
                onNext = {
                    onManualStartOverride?.invoke()
                    config.startSide = config.startSide.opposite()
                    applyDefaultCycleSidesForStart(config)
                },
                onPrev = {
                    onManualStartOverride?.invoke()
                    config.startSide = config.startSide.opposite()
                    applyDefaultCycleSidesForStart(config)
                }
            ))
            add(MenuEntry(
                label = "C1 Start Delay",
                value = { "${config.startDelay}s" },
                onNext = { config.startDelay = (config.startDelay + 1).coerceAtMost(15) },
                onPrev = { config.startDelay = (config.startDelay - 1).coerceAtLeast(0) }
            ))
            add(MenuEntry(
                label = "C1 Shoot Pos",
                value = { config.c1Shoot.name },
                onNext = {
                    onManualStartOverride?.invoke()
                    config.c1Shoot = nextEnum(config.c1Shoot)
                },
                onPrev = {
                    onManualStartOverride?.invoke()
                    config.c1Shoot = prevEnum(config.c1Shoot)
                }
            ))

            addCycleEntries("C2", config.cycle2)
            if (showC3) addCycleEntries("C3", config.cycle3)
            if (showC4) addCycleEntries("C4", config.cycle4)

            add(MenuEntry(
                label = "AprilTag Mode",
                value = { config.aprilTagMode.name },
                onNext = {
                    config.aprilTagMode = nextEnum(config.aprilTagMode)
                    config.strictAprilTag = (config.aprilTagMode != AprilTagMode.OFF)
                },
                onPrev = {
                    config.aprilTagMode = prevEnum(config.aprilTagMode)
                    config.strictAprilTag = (config.aprilTagMode != AprilTagMode.OFF)
                }
            ))
            add(MenuEntry(
                label = "End Game Park",
                value = { config.parkTarget.toFieldParkName(config.alliance) },
                onNext = { config.parkTarget = nextEnum(config.parkTarget) },
                onPrev = { config.parkTarget = prevEnum(config.parkTarget) }
            ))
            if (showPerCycleRoutes) {
                add(MenuEntry(
                    label = "End Game Route",
                    value = { config.parkRoute.name },
                    onNext = { config.parkRoute = nextEnum(config.parkRoute) },
                    onPrev = { config.parkRoute = prevEnum(config.parkRoute) }
                ))
            }
        }
    }
}
