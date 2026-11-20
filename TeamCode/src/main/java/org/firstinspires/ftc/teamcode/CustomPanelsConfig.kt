package org.firstinspires.ftc.teamcode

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
