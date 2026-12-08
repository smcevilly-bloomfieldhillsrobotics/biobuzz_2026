package org.firstinspires.ftc.teamcode.subsystems

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.bylazar.panels.PanelsConfig

/**
 * Custom configuration for Panels Dashboard (http://192.168.43.1:8001).
 * Panels automatically discovers and applies this configuration on startup.
 */
class CustomPanelsConfig : PanelsConfig() {
    companion object {
        @JvmField var isPanelsDisabled: Boolean = false
    }

    override var isDisabled: Boolean
        get() = isPanelsDisabled
        set(value) { isPanelsDisabled = value }

    override var enableLogs: Boolean = false
    override var enableClassCallerLogs: Boolean = false
}
