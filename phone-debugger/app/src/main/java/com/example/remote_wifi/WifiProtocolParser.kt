package com.example.remote_wifi

import android.util.Log
import androidx.compose.ui.graphics.Color

/**
 * 车上 -> APP 的 UDP 协议解析器 (跟 Project/CODE/WIFI_SPI.c 1:1 对接)
 *
 * 完整协议表:见 README.md "协议对接清单"
 *
 * 历史:
 *   2026-07-01 从 MainActivity.kt 协议 if/else 链 (855-969) 拆出
 *   原协议链改为 sealed class CarEvent 派发
 *
 * 设计:
 *   - parse() 是纯函数,无副作用,不持任何状态
 *   - 解析失败统一降级为 CarEvent.Unknown(走 messages 列表)
 *   - #REQ_ID# 早退不在本类,由 caller 处理 (见 commit message)
 */
object WifiProtocolParser {
    private const val TAG = "WifiProtocolParser"

    /**
     * 解析后的事件,caller 用 when 派发到 UI 状态
     */
    sealed class CarEvent {
        /** #IPS#x,y,rgb565,text — text 可能含 \n,留给 caller 拆行 */
        data class Ips(
            val x: Float,
            val y: Float,
            val color: Color,
            val text: String
        ) : CarEvent()

        /** #MAP#<12 行 × 16 字符> — 每行补 '-' 或截断到 16 */
        data class Map(
            val lines: List<String>
        ) : CarEvent()

        /** #POS#x,y (cm) */
        data class Pos(
            val x: Float,
            val y: Float
        ) : CarEvent()

        /** 未匹配任何已知协议 -> 走 messages 列表 */
        data class Unknown(
            val raw: String
        ) : CarEvent()
    }

    /**
     * 解析一条 UDP 消息
     *
     * 注意: #REQ_ID# 早退由 caller 处理 (原 L857-859: contains 检测,设
     * hasUnreadRequest=true 后继续走链 — parser 不接 #REQ_ID#,保持 1:1)
     */
    fun parse(data: String): CarEvent {
        return when {
            data.startsWith("#IPS#") -> parseIps(data)
            data.startsWith("#MAP#") -> parseMap(data)
            data.startsWith("#POS#") -> parsePos(data)
            else -> CarEvent.Unknown(data)
        }
    }

    private fun parseIps(data: String): CarEvent {
        return try {
            val content = data.substring(5)  // skip "#IPS#"
            val parts = content.split(",", limit = 4)
            if (parts.size != 4) return CarEvent.Unknown(data)
            val x = parts[0].toFloatOrNull() ?: 0f
            val y = parts[1].toFloatOrNull() ?: 0f
            val colorInt = parts[2].toIntOrNull() ?: 0
            val text = parts[3]
            CarEvent.Ips(x, y, rgb565ToColor(colorInt), text)
        } catch (e: Exception) {
            Log.e(TAG, "Error parsing IPS: $data", e)
            CarEvent.Unknown(data)
        }
    }

    private fun parseMap(data: String): CarEvent {
        return try {
            val payload = data.removePrefix("#MAP#")
            val lines = payload.split("\r\n", "\n", "\r", "\\n")
                .map { it.trimEnd() }
                .filter { it.isNotBlank() }
            if (lines.isEmpty()) return CarEvent.Unknown(data)
            val normalized = lines.take(12).map { line ->
                // Keep @ (initial static car position) but sanitize nulls
                val cleaned = line.replace("\u0000", "")
                when {
                    cleaned.length >= 16 -> cleaned.substring(0, 16)
                    else -> cleaned.padEnd(16, '-')
                }
            }
            CarEvent.Map(normalized)
        } catch (e: Exception) {
            Log.e(TAG, "Error parsing MAP: $data", e)
            CarEvent.Unknown(data)
        }
    }

    private fun parsePos(data: String): CarEvent {
        return try {
            val payload = data.removePrefix("#POS#")
            val parts = payload.split(",")
            if (parts.size < 2) return CarEvent.Unknown(data)
            // 保持原 L923-924 行为: toFloatOrNull 失败时 x/y 默认为 0f
            val x = parts[0].toFloatOrNull() ?: 0f
            val y = parts[1].toFloatOrNull() ?: 0f
            CarEvent.Pos(x, y)
        } catch (e: Exception) {
            Log.e(TAG, "Error parsing POS: $data", e)
            CarEvent.Unknown(data)
        }
    }
}
