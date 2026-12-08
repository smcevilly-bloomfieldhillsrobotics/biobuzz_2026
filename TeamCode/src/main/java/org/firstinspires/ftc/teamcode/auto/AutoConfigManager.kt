package org.firstinspires.ftc.teamcode.auto

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import android.content.Context
import org.firstinspires.ftc.robotcore.internal.system.AppUtil
import org.json.JSONObject
import java.io.File

object AutoConfigManager {
    private const val PREFS_NAME = "BioBuzzAutoConfig"
    private const val JSON_FILE_NAME = "auto_config.json"
    
    fun saveConfig(config: AutoConfig) {
        config.sanitizeForAlliance()
        val prefs = AppUtil.getDefContext().getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE)
        val editor = prefs.edit()
        
        editor.putString("alliance", config.alliance.name)
        editor.putString("pathMode", config.pathMode.name)
        editor.putString("startSide", config.startSide.name)
        editor.putInt("startDelay", config.startDelay)
        editor.putString("c1Shoot", config.c1Shoot.name)
        
        editor.putString("cycle2_target", config.cycle2.target.name)
        editor.putString("cycle2_route", config.cycle2.route.name)
        editor.putString("cycle2_shootPos", config.cycle2.shootPos.name)
        editor.putString("cycle2_side", config.cycle2.side.name)
        editor.putString("cycle2_waitCondition", config.cycle2.waitCondition.name)
        editor.putFloat("cycle2_waitDelaySec", config.cycle2.waitDelaySec.toFloat())
        editor.putFloat("cycle2_maxMoveWaitSec", config.cycle2.maxMoveWaitSec.toFloat())
        
        editor.putString("cycle3_target", config.cycle3.target.name)
        editor.putString("cycle3_route", config.cycle3.route.name)
        editor.putString("cycle3_shootPos", config.cycle3.shootPos.name)
        editor.putString("cycle3_side", config.cycle3.side.name)
        editor.putString("cycle3_waitCondition", config.cycle3.waitCondition.name)
        editor.putFloat("cycle3_waitDelaySec", config.cycle3.waitDelaySec.toFloat())
        editor.putFloat("cycle3_maxMoveWaitSec", config.cycle3.maxMoveWaitSec.toFloat())
        
        editor.putString("cycle4_target", config.cycle4.target.name)
        editor.putString("cycle4_route", config.cycle4.route.name)
        editor.putString("cycle4_shootPos", config.cycle4.shootPos.name)
        editor.putString("cycle4_side", config.cycle4.side.name)
        editor.putString("cycle4_waitCondition", config.cycle4.waitCondition.name)
        editor.putFloat("cycle4_waitDelaySec", config.cycle4.waitDelaySec.toFloat())
        editor.putFloat("cycle4_maxMoveWaitSec", config.cycle4.maxMoveWaitSec.toFloat())
        
        editor.putString("aprilTagMode", config.aprilTagMode.name)
        editor.putBoolean("strictAprilTag", config.aprilTagMode != AprilTagMode.OFF)
        editor.putString("parkTarget", config.parkTarget.name)
        editor.putString("parkRoute", config.parkRoute.name)
        editor.putString("quickPriority", config.quickPriority.name)
        editor.putBoolean("autoDetectStart", config.autoDetectStart)
        
        editor.apply()
        AutoTeleOpPreselector.syncPreselectedTeleOp(
            opModeName = AutoTeleOpPreselector.UNIVERSAL_AUTO_NAME,
            alliance = config.alliance
        )
    }

    private fun parseQuickPriority(raw: String?): QuickPriority {
        if (raw.isNullOrEmpty()) return QuickPriority.GARDEN_FIRST
        return runCatching { QuickPriority.valueOf(raw) }.getOrDefault(QuickPriority.GARDEN_FIRST)
    }

    private fun parseWaitCondition(raw: String?): CycleWaitCondition {
        if (raw.isNullOrEmpty()) return CycleWaitCondition.NONE
        return runCatching { CycleWaitCondition.valueOf(raw) }.getOrDefault(CycleWaitCondition.NONE)
    }

    private fun clampMaxMoveWaitSec(raw: Double): Double {
        if (!raw.isFinite() || raw <= 0.0) return 0.0
        return raw.coerceIn(0.5, 20.0)
    }

    private fun clampWaitDelaySec(raw: Double): Double {
        if (!raw.isFinite()) return 1.0
        return raw.coerceIn(0.5, 15.0)
    }
    
    private fun importJsonIfPresent(config: AutoConfig) {
        val file = File(AppUtil.FIRST_FOLDER, JSON_FILE_NAME)
        if (file.exists()) {
            try {
                val jsonString = file.readText()
                val obj = JSONObject(jsonString)
                
                config.alliance = AllianceColor.valueOf(obj.getString("alliance"))
                val pathModeStr = obj.optString("pathMode", "")
                if (pathModeStr.isNotEmpty()) {
                    config.pathMode = runCatching { PathMode.valueOf(pathModeStr) }
                        .getOrDefault(PathMode.FASTEST)
                }
                config.startSide = StartSide.valueOf(obj.getString("startSide"))
                config.startDelay = obj.getInt("startDelay")
                config.c1Shoot = ShootPos.valueOf(obj.getString("c1Shoot"))
                
                config.cycle2.target = PickupTarget.valueOf(obj.getString("cycle2_target"))
                config.cycle2.route = TraverseRoute.valueOf(obj.getString("cycle2_route"))
                config.cycle2.shootPos = ShootPos.valueOf(obj.getString("cycle2_shootPos"))
                config.cycle2.side = StartSide.valueOf(obj.getString("cycle2_side"))
                config.cycle2.waitCondition = parseWaitCondition(obj.optString("cycle2_waitCondition", ""))
                config.cycle2.waitDelaySec = clampWaitDelaySec(obj.optDouble("cycle2_waitDelaySec", config.cycle2.waitDelaySec))
                config.cycle2.maxMoveWaitSec = clampMaxMoveWaitSec(obj.optDouble("cycle2_maxMoveWaitSec", 0.0))
                
                config.cycle3.target = PickupTarget.valueOf(obj.getString("cycle3_target"))
                config.cycle3.route = TraverseRoute.valueOf(obj.getString("cycle3_route"))
                config.cycle3.shootPos = ShootPos.valueOf(obj.getString("cycle3_shootPos"))
                config.cycle3.side = StartSide.valueOf(obj.getString("cycle3_side"))
                config.cycle3.waitCondition = parseWaitCondition(obj.optString("cycle3_waitCondition", ""))
                config.cycle3.waitDelaySec = clampWaitDelaySec(obj.optDouble("cycle3_waitDelaySec", config.cycle3.waitDelaySec))
                config.cycle3.maxMoveWaitSec = clampMaxMoveWaitSec(obj.optDouble("cycle3_maxMoveWaitSec", 0.0))
                
                config.cycle4.target = PickupTarget.valueOf(obj.optString("cycle4_target", config.cycle4.target.name))
                config.cycle4.route = TraverseRoute.valueOf(obj.optString("cycle4_route", config.cycle4.route.name))
                config.cycle4.shootPos = ShootPos.valueOf(obj.optString("cycle4_shootPos", config.cycle4.shootPos.name))
                config.cycle4.side = StartSide.valueOf(obj.optString("cycle4_side", config.cycle4.side.name))
                config.cycle4.waitCondition = parseWaitCondition(obj.optString("cycle4_waitCondition", ""))
                config.cycle4.waitDelaySec = clampWaitDelaySec(obj.optDouble("cycle4_waitDelaySec", config.cycle4.waitDelaySec))
                config.cycle4.maxMoveWaitSec = clampMaxMoveWaitSec(obj.optDouble("cycle4_maxMoveWaitSec", 0.0))
                
                val strictFallback = obj.optBoolean("strictAprilTag", true)
                val modeStr = obj.optString("aprilTagMode", "")
                config.aprilTagMode = if (modeStr.isNotEmpty()) {
                    runCatching { AprilTagMode.valueOf(modeStr) }
                        .getOrDefault(if (strictFallback) AprilTagMode.REROUTE else AprilTagMode.OFF)
                } else {
                    if (strictFallback) AprilTagMode.REROUTE else AprilTagMode.OFF
                }
                config.strictAprilTag = (config.aprilTagMode != AprilTagMode.OFF)
                config.parkTarget = ParkTarget.valueOf(obj.getString("parkTarget"))
                config.parkRoute = TraverseRoute.valueOf(obj.getString("parkRoute"))
                config.quickPriority = parseQuickPriority(obj.optString("quickPriority", ""))
                config.autoDetectStart = obj.optBoolean("autoDetectStart", config.autoDetectStart)
                
                // Save to shared prefs immediately so it persists, then delete the file
                saveConfig(config)
                file.delete()
            } catch (e: Exception) {
                // If parsing fails, ignore it to prevent crashing the OpMode
            }
        }
    }
    
    fun loadConfig(): AutoConfig {
        val config = AutoConfig()
        
        // 1. Try to load from SharedPreferences first
        val prefs = AppUtil.getDefContext().getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE)
        try {
            if (prefs.contains("alliance")) {
                config.alliance = AllianceColor.valueOf(prefs.getString("alliance", config.alliance.name)!!)
                val savedPathMode = prefs.getString("pathMode", null)
                if (!savedPathMode.isNullOrEmpty()) {
                    config.pathMode = runCatching { PathMode.valueOf(savedPathMode) }
                        .getOrDefault(PathMode.FASTEST)
                }
                config.startSide = StartSide.valueOf(prefs.getString("startSide", config.startSide.name)!!)
                config.startDelay = prefs.getInt("startDelay", config.startDelay)
                config.c1Shoot = ShootPos.valueOf(prefs.getString("c1Shoot", config.c1Shoot.name)!!)
                
                config.cycle2.target = PickupTarget.valueOf(prefs.getString("cycle2_target", config.cycle2.target.name)!!)
                config.cycle2.route = TraverseRoute.valueOf(prefs.getString("cycle2_route", config.cycle2.route.name)!!)
                config.cycle2.shootPos = ShootPos.valueOf(prefs.getString("cycle2_shootPos", config.cycle2.shootPos.name)!!)
                config.cycle2.side = StartSide.valueOf(prefs.getString("cycle2_side", config.cycle2.side.name)!!)
                config.cycle2.waitCondition = parseWaitCondition(prefs.getString("cycle2_waitCondition", null))
                config.cycle2.waitDelaySec = clampWaitDelaySec(prefs.getFloat("cycle2_waitDelaySec", config.cycle2.waitDelaySec.toFloat()).toDouble())
                config.cycle2.maxMoveWaitSec = clampMaxMoveWaitSec(prefs.getFloat("cycle2_maxMoveWaitSec", 0f).toDouble())
                
                config.cycle3.target = PickupTarget.valueOf(prefs.getString("cycle3_target", config.cycle3.target.name)!!)
                config.cycle3.route = TraverseRoute.valueOf(prefs.getString("cycle3_route", config.cycle3.route.name)!!)
                config.cycle3.shootPos = ShootPos.valueOf(prefs.getString("cycle3_shootPos", config.cycle3.shootPos.name)!!)
                config.cycle3.side = StartSide.valueOf(prefs.getString("cycle3_side", config.cycle3.side.name)!!)
                config.cycle3.waitCondition = parseWaitCondition(prefs.getString("cycle3_waitCondition", null))
                config.cycle3.waitDelaySec = clampWaitDelaySec(prefs.getFloat("cycle3_waitDelaySec", config.cycle3.waitDelaySec.toFloat()).toDouble())
                config.cycle3.maxMoveWaitSec = clampMaxMoveWaitSec(prefs.getFloat("cycle3_maxMoveWaitSec", 0f).toDouble())
                
                config.cycle4.target = PickupTarget.valueOf(prefs.getString("cycle4_target", config.cycle4.target.name)!!)
                config.cycle4.route = TraverseRoute.valueOf(prefs.getString("cycle4_route", config.cycle4.route.name)!!)
                config.cycle4.shootPos = ShootPos.valueOf(prefs.getString("cycle4_shootPos", config.cycle4.shootPos.name)!!)
                config.cycle4.side = StartSide.valueOf(prefs.getString("cycle4_side", config.cycle4.side.name)!!)
                config.cycle4.waitCondition = parseWaitCondition(prefs.getString("cycle4_waitCondition", null))
                config.cycle4.waitDelaySec = clampWaitDelaySec(prefs.getFloat("cycle4_waitDelaySec", config.cycle4.waitDelaySec.toFloat()).toDouble())
                config.cycle4.maxMoveWaitSec = clampMaxMoveWaitSec(prefs.getFloat("cycle4_maxMoveWaitSec", 0f).toDouble())
                
                val strictFallback = prefs.getBoolean("strictAprilTag", config.strictAprilTag)
                val savedMode = prefs.getString("aprilTagMode", null)
                config.aprilTagMode = if (!savedMode.isNullOrEmpty()) {
                    runCatching { AprilTagMode.valueOf(savedMode) }
                        .getOrDefault(if (strictFallback) AprilTagMode.REROUTE else AprilTagMode.OFF)
                } else {
                    if (strictFallback) AprilTagMode.REROUTE else AprilTagMode.OFF
                }
                config.strictAprilTag = (config.aprilTagMode != AprilTagMode.OFF)
                config.parkTarget = ParkTarget.valueOf(prefs.getString("parkTarget", config.parkTarget.name)!!)
                config.parkRoute = TraverseRoute.valueOf(prefs.getString("parkRoute", config.parkRoute.name)!!)
                config.quickPriority = parseQuickPriority(prefs.getString("quickPriority", null))
                config.autoDetectStart = prefs.getBoolean("autoDetectStart", config.autoDetectStart)
            }
        } catch (e: Exception) {
            // Fallback to defaults
        }
        
        // 2. Check if a new JSON config was pushed via ADB. If so, it overrides the prefs.
        importJsonIfPresent(config)
        config.sanitizeForAlliance()
        
        return config
    }
}
