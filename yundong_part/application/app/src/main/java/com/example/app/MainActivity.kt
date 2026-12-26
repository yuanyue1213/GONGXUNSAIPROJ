package com.example.app

import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import com.example.app.ui.theme.AppTheme

/** v1只提供单次调试，比赛运行继续使用v2 App。 */
class MainActivity : ComponentActivity() {
    private lateinit var client: RobotTcpClient
    private var connected by mutableStateOf(false)
    private var busy by mutableStateOf(false)
    private var connection by mutableStateOf("未连接")
    private var status by mutableStateOf("等待调试指令")
    private var pose by mutableStateOf("上电不动作，请先确认机械臂零点")
    private var log by mutableStateOf("")
    private var active = 0L

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        client = RobotTcpClient(
            onConnectionChanged = { ok, text -> runOnUiThread {
                connected = ok; connection = text
                if (!ok) { busy = false; active = 0 }
                else client.sendDebug("STATUS")
            } },
            onMessage = { line -> runOnUiThread {
                log = (log.lineSequence().filter { it.isNotEmpty() }.toList() + line).takeLast(18).joinToString("\n")
                val f = line.split(',')
                if (f.firstOrNull() == "DEBUG" && f.size >= 4) {
                    val state = f[2]
                    status = when (state) {
                        "ACCEPTED" -> "动作已接收"
                        "WORK" -> when (f[3]) {
                            "ALIGN" -> "中心校准中"
                            "SEARCH" -> "寻找原料目标中"
                            "PARALLEL" -> "平行校准中"
                            "UNALIGN" -> "去校准中"
                            "SET_ORIGIN_FIRST" -> "请先确认R/Z零点"
                            else -> f[3]
                        }
                        "DONE" -> "动作完成"
                        "STOPPED" -> "已停止，请重新确认R/Z零点"
                        "BUSY" -> "执行器忙碌"
                        else -> "未执行或失败：" + when (f[3]) {
                            "SET_ORIGIN_FIRST" -> "请先确认R/Z零点"
                            "UNALIGN_FIRST" -> "请先去校准回原位"
                            "CENTER_FIRST" -> "请先完成当前区域的中心校准"
                            "NO_ALIGNMENT" -> "没有待撤销的校准记录"
                            else -> f[3]
                        }
                    }
                    if ((f[1].toLongOrNull() == active || f[1] == "0") && state in listOf("DONE", "ERROR", "BUSY", "STOPPED")) busy = false
                    if (state == "STOPPED") busy = false
                } else if (f.firstOrNull() == "POS" && f.size == 7) {
                    val radial = f[1].toIntOrNull()?.div(10.0)
                    fun angle(i: Int) = f[i].takeIf { it != "-1" } ?: "未知"
                    pose = "逻辑姿态 R=${radial}mm Z=${f[2]}mm 底座PWM=${angle(3)}µs\n夹爪=${angle(4)}° 转盘=${angle(5)}° 零点${if (f[6] == "1") "已确认" else "未确认"}"
                } else if (f.firstOrNull() == "TASK") status = "二维码：${f.getOrNull(2)}"
            } },
        )
        enableEdgeToEdge()
        setContent {
            AppTheme {
                androidx.compose.runtime.key("base_pwm_us") {
                    DebugPanel(connected, busy, connection, status, pose, log,
                        connect = client::connect, disconnect = { client.disconnect() }, send = ::send)
                }
            }
        }
    }
    private fun send(body: String) {
        if (!connected) return
        if (body == "STATUS") { client.sendDebug(body); return }
        active = client.sendDebug(body)
        busy = body != "STATUS" && body != "STOP"
        status = if (body == "STOP") "正在停止" else "已发送，等待STM32回复"
    }
    override fun onStop() {
        if (connected && busy) client.sendDebug("STOP")
        super.onStop()
    }
    override fun onDestroy() {
        client.close()
        super.onDestroy()
    }
}
