/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode.subsystems

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.acmerobotics.dashboard.config.Config
import com.qualcomm.hardware.rev.RevBlinkinLedDriver
import org.firstinspires.ftc.teamcode.nextftc.NextSubsystem

/**
 * RgbIndicatorSubsystem manages robot visual feedback via full-spectrum servo-driven
 * indicator lights and optional REV Blinkin LED Driver.
 */
@Config
class RgbIndicatorSubsystem(val robot: RobotHardware) : NextSubsystem() {

    companion object {
        // Full Spectrum REV Digital/Servo Indicator positions (0.0 to 1.0)
        @JvmField var COLOR_OFF = 0.000
        @JvmField var COLOR_RED = 0.277
        @JvmField var COLOR_ORANGE = 0.333
        @JvmField var COLOR_GREEN = 0.500
        @JvmField var COLOR_BLUE = 0.611
        @JvmField var COLOR_PURPLE = 0.722
    }

    enum class LightState {
        OFF,
        RED,
        ORANGE,
        GREEN,
        BLUE,
        PURPLE
    }

    var currentState: LightState = LightState.OFF
        private set

    var currentPosition: Double = COLOR_OFF
        private set

    private var lastAppliedState: LightState? = null
    private var lastAppliedPosition: Double = Double.NaN

    val isConnected: Boolean
        get() = robot.aimLightServo != null || robot.blinkin != null

    fun setColor(position: Double) {
        currentPosition = position
        if (lastAppliedPosition.isNaN() || kotlin.math.abs(position - lastAppliedPosition) > 1e-4) {
            lastAppliedPosition = position
            robot.aimLightServo?.position = position
        }
    }

    fun setState(state: LightState) {
        currentState = state
        if (state == lastAppliedState) return
        lastAppliedState = state
        when (state) {
            LightState.OFF -> {
                setColor(COLOR_OFF)
                robot.blinkin?.setPattern(RevBlinkinLedDriver.BlinkinPattern.BLACK)
            }
            LightState.RED -> {
                setColor(COLOR_RED)
                robot.blinkin?.setPattern(RevBlinkinLedDriver.BlinkinPattern.RED)
            }
            LightState.ORANGE -> {
                setColor(COLOR_ORANGE)
                robot.blinkin?.setPattern(RevBlinkinLedDriver.BlinkinPattern.ORANGE)
            }
            LightState.GREEN -> {
                setColor(COLOR_GREEN)
                robot.blinkin?.setPattern(RevBlinkinLedDriver.BlinkinPattern.GREEN)
            }
            LightState.BLUE -> {
                setColor(COLOR_BLUE)
                robot.blinkin?.setPattern(RevBlinkinLedDriver.BlinkinPattern.BLUE)
            }
            LightState.PURPLE -> {
                setColor(COLOR_PURPLE)
                robot.blinkin?.setPattern(RevBlinkinLedDriver.BlinkinPattern.VIOLET)
            }
        }
    }

    /**
     * Updates indicator logic based on teleop/init match states:
     * - [cameraInitialized]: false -> PURPLE
     * - [isInitPhase]: true -> Alliance Color (RED or BLUE)
     * - [isAimed]: true -> GREEN
     * - [aprilTagValid]: true -> ORANGE
     * - otherwise: OFF
     */
    fun updateStatus(
        cameraInitialized: Boolean,
        aprilTagValid: Boolean,
        isAimed: Boolean,
        isBlueAlliance: Boolean,
        isInitPhase: Boolean = false
    ) {
        when {
            !cameraInitialized -> setState(LightState.PURPLE)
            isInitPhase -> setState(if (isBlueAlliance) LightState.BLUE else LightState.RED)
            aprilTagValid && isAimed -> setState(LightState.GREEN)
            aprilTagValid -> setState(LightState.ORANGE)
            else -> setState(LightState.OFF)
        }
    }

    override fun stop() {
        setState(LightState.OFF)
    }
}
