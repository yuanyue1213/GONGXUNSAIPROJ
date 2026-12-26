package com.example.app

import android.content.Context
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp

@Composable
internal fun DebugPanel(
    connected: Boolean, busy: Boolean, connection: String, status: String, poseText: String, log: String,
    connect: (String, Int) -> Unit, disconnect: () -> Unit, send: (String) -> Unit,
) {
    val prefs = LocalContext.current.getSharedPreferences("robot_debug_v1", Context.MODE_PRIVATE)
    var host by rememberSaveable { mutableStateOf(prefs.getString("host", "192.168.4.1")!!) }
    var port by rememberSaveable { mutableStateOf("3333") }
    var originBase by rememberSaveable { mutableStateOf(basePulseSetting(prefs.getString("origin_base_us", null), prefs.getString("origin_base", null), 1000)) }
    var tab by rememberSaveable { mutableIntStateOf(0) }
    val enabled = connected && !busy
    Column(Modifier.fillMaxSize().safeDrawingPadding().imePadding().padding(12.dp)) {
        Text("v1 机器人调试", style = MaterialTheme.typography.titleLarge)
        Text(connection)
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            OutlinedTextField(host, { host = it }, label = { Text("ESP地址") }, modifier = Modifier.weight(2f), singleLine = true)
            OutlinedTextField(port, { port = it }, label = { Text("端口") }, modifier = Modifier.weight(1f), singleLine = true)
        }
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Button(onClick = {
                port.toIntOrNull()?.takeIf { it in 1..65535 }?.let {
                    prefs.edit().putString("host", host.trim()).apply(); connect(host.trim(), it)
                }
            }, enabled = !connected) { Text("连接") }
            OutlinedButton(onClick = disconnect, enabled = connected) { Text("断开") }
            Button(onClick = { send("STOP") }, enabled = connected,
                colors = ButtonDefaults.buttonColors(containerColor = MaterialTheme.colorScheme.error)) { Text("停止全部") }
        }
        Text(status)
        Text(poseText, style = MaterialTheme.typography.bodySmall)
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            listOf("三区机械臂", "视觉校准", "单轴/底盘").forEachIndexed { index, text ->
                FilterChip(selected = tab == index, onClick = { tab = index }, label = { Text(text) })
            }
        }
        Column(Modifier.weight(1f).verticalScroll(rememberScrollState()), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            Text("初次调试：手动将伸缩、升降置于约定R=0/Z=0，再设置零点。停止或失败后需重新确认零点。")
            NumberField("零点设置时底座PWM脉宽（500～2500µs）", originBase) { originBase = it }
            val initialBase = originBase.trim().toIntOrNull()
            val validBase = initialBase != null && initialBase in 500..2500
            if (!validBase) Text("底座PWM请输入500～2500µs的整数", color = MaterialTheme.colorScheme.error)
            Text("确认后：R/Z逻辑位置清零，底座输出填写的PWM脉宽，夹爪15°、转盘0°。")
            Button(onClick = {
                prefs.edit().putString("origin_base_us", initialBase.toString()).apply()
                send("INIT,$initialBase")
            }, enabled = enabled && validBase) { Text("确认R/Z零点并设置底座") }
            when (tab) {
                0 -> ArmDebug(enabled, send)
                1 -> VisionDebug(enabled, send)
                else -> ManualDebug(enabled, send)
            }
            OutlinedButton(onClick = { send("STATUS") }, enabled = connected) { Text("读取逻辑姿态") }
            Text("最近通信", style = MaterialTheme.typography.titleSmall)
            Text(log, style = MaterialTheme.typography.bodySmall)
        }
    }
}

@Composable
private fun Options(labels: List<String>, selected: Int, select: (Int) -> Unit) {
    labels.indices.chunked(3).forEach { indices ->
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            indices.forEach { i -> FilterChip(selected == i, { select(i) }, label = { Text(labels[i]) }) }
        }
    }
}

@Composable
private fun NumberField(label: String, value: String, change: (String) -> Unit) {
    OutlinedTextField(value, change, label = { Text(label) }, singleLine = true,
        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal), modifier = Modifier.fillMaxWidth())
}

@Composable
private fun ArmDebug(enabled: Boolean, send: (String) -> Unit) {
    val prefs = LocalContext.current.getSharedPreferences("robot_debug_v1", Context.MODE_PRIVATE)
    var zone by rememberSaveable { mutableIntStateOf(0) }
    var job by rememberSaveable { mutableIntStateOf(0) }
    var position by rememberSaveable { mutableIntStateOf(1) }
    var slot by rememberSaveable { mutableIntStateOf(0) }
    Options(listOf("原料区", "粗加工区", "暂存/堆叠"), zone) { zone = it; job = if (it == 2) 1 else 0 }
    val jobs = if (zone == 0) listOf("抓取回槽") else if (zone == 1) listOf("抓取回槽", "放置到工位") else
        listOf("抓取回槽", "暂存放置", "堆叠放置")
    Options(jobs, job) { job = it }
    Options(listOf("左工位", "中工位", "右工位"), position) { position = it }
    Options(listOf("槽位0°", "槽位120°", "槽位240°"), slot) { slot = it }
    val slotPose = key("car_slot_$slot") { SlotSettings(slot) }
    HorizontalDivider()
    Text("当前工位抓取/放置姿态", style = MaterialTheme.typography.titleSmall)
    val poseKey = "pose_${zone}_${job}_$position"
    key(poseKey) {
        val defaults = DebugPose.default(zone, job, position)
        var r by rememberSaveable { mutableStateOf(prefs.getString("${poseKey}_r", defaults.rText())!!) }
        var z by rememberSaveable { mutableStateOf(prefs.getString("${poseKey}_z", defaults.z.toString())!!) }
        var baseUs by rememberSaveable { mutableStateOf(basePulseSetting(prefs.getString("${poseKey}_b_us", null), prefs.getString("${poseKey}_b", null), defaults.baseUs)) }
        var rpm by rememberSaveable { mutableStateOf(prefs.getString("${poseKey}_rpm", defaults.rpm.toString())!!) }
        var message by remember { mutableStateOf("") }
        NumberField("R伸缩（mm，0～250，支持0.1mm）", r) { r = it }
        NumberField("Z升降（mm，-300～100）", z) { z = it }
        NumberField("底座PWM脉宽（500～2500µs）", baseUs) { baseUs = it }
        NumberField("伸缩/升降速度（1～2000 RPM）", rpm) { rpm = it }
        Text(if (job == 2) "Z为堆叠最终放置高度，已含60mm抬高，不会再次叠加。" else "参数为相对逻辑零点的目标姿态，不是移动增量。")
        val parsed = DebugPose.parse(r, z, baseUs, rpm)
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Button(onClick = {
                prefs.edit().putString("${poseKey}_r", r).putString("${poseKey}_z", z)
                    .putString("${poseKey}_b_us", baseUs).putString("${poseKey}_rpm", rpm).apply()
                message = "已保存当前区域/任务/工位参数"
            }, enabled = parsed != null) { Text("保存参数") }
            OutlinedButton(onClick = {
                r = defaults.rText(); z = defaults.z.toString(); baseUs = defaults.baseUs.toString(); rpm = defaults.rpm.toString()
                message = "已载入v2默认参数，点击保存后持久保存"
            }) { Text("v2默认值") }
        }
        if (parsed == null) Text("参数超出范围或格式不正确", color = MaterialTheme.colorScheme.error)
        Text(message)
        Button(onClick = { parsed?.let { send("POSE,${it.body()}") } }, enabled = enabled && parsed != null) { Text("只到此姿态（不开合夹爪）") }
        Button(onClick = { parsed?.let {
            val area = if (job == 2) 4 else zone + 1
            slotPose?.let { car ->
                send("ARM,$area,${if (job == 0) "G" else "P"},${it.body()},${slot * 120},${car.r},${car.z},${car.baseUs}")
            }
        } }, enabled = enabled && parsed != null && slotPose != null) { Text("执行一次${jobs[job]}") }
        Text("单次抓放不等待颜色判断。夹取后先抬升、沿原方向收回R=11mm，再转向选中的车载槽位；放入和取出均使用该槽位设置的姿态。")
        OutlinedButton(onClick = { send("STOW") }, enabled = enabled) { Text("收臂：Z=0 → R=0 / 底座1500µs → 转盘0°") }
    }
}

@Composable
private fun SlotSettings(slot: Int): DebugPose? {
    val prefs = LocalContext.current.getSharedPreferences("robot_debug_v1", Context.MODE_PRIVATE)
    val prefix = "car_slot_$slot"
    var expanded by rememberSaveable { mutableStateOf(false) }
    var r by rememberSaveable { mutableStateOf(prefs.getString("${prefix}_r", "15")!!) }
    var z by rememberSaveable { mutableStateOf(prefs.getString("${prefix}_z", "-10")!!) }
    var baseUs by rememberSaveable { mutableStateOf(basePulseSetting(prefs.getString("${prefix}_b_us", null), prefs.getString("${prefix}_b", null), 833)) }
    var message by remember { mutableStateOf("") }
    // 槽位只保存位置；实际速度沿用本次工位动作的RPM。
    val pose = DebugPose.parse(r, z, baseUs, "2000")
    OutlinedButton(onClick = { expanded = !expanded }) {
        Text("${if (expanded) "收起" else "展开"}车载槽位${slot * 120}°设置")
    }
    Text("槽位姿态：R=${r}mm / Z=${z}mm / 底座${baseUs}µs（放入、取出共用）")
    if (expanded) {
        NumberField("槽位R伸缩（mm，0～250，支持0.1mm）", r) { r = it }
        NumberField("槽位Z升降（mm，-300～100）", z) { z = it }
        NumberField("槽位底座PWM脉宽（500～2500µs）", baseUs) { baseUs = it }
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Button(onClick = {
                prefs.edit().putString("${prefix}_r", r).putString("${prefix}_z", z)
                    .putString("${prefix}_b_us", baseUs).apply()
                message = "已保存车载槽位${slot * 120}°的姿态"
            }, enabled = pose != null) { Text("保存槽位参数") }
            OutlinedButton(onClick = {
                r = "15"; z = "-10"; baseUs = "833"
                message = "已载入默认值，点击保存后持久保存"
            }) { Text("默认值") }
        }
        Text(message)
    }
    if (pose == null) Text("槽位参数超出范围或格式不正确", color = MaterialTheme.colorScheme.error)
    return pose
}

@Composable
private fun VisionDebug(enabled: Boolean, send: (String) -> Unit) {
    var zone by rememberSaveable { mutableIntStateOf(0) }
    var colors by rememberSaveable { mutableStateOf("123") }
    Options(listOf("原料", "粗加工", "暂存空环", "堆叠物块"), zone) { zone = it }
    if (zone == 0 || zone == 3) NumberField("三色顺序（堆叠按下层左→中→右）", colors) { colors = it }
    val target = if (zone in 1..2) "2" else colors
    val valid = target == "2" || (target.length == 3 && target.all { it in '1'..'6' } && target.toSet().size == 3)
    Text("原料：单物块粗调/搜索＋中心精调；其他区：中心精调＋平行，目标为图像中心(256,160)。无需PC路径规划。")
    Button(onClick = { send("ALIGN,${zone + 1},$target") }, enabled = enabled && valid) { Text(if (zone == 0) "原料完整校准" else "中心＋平行校准") }
    OutlinedButton(onClick = { send("CENTER,${zone + 1},$target") }, enabled = enabled && valid) { Text("只执行中心校准") }
    OutlinedButton(onClick = { send("PARALLEL,${zone + 1},$target") }, enabled = enabled && valid && zone != 0) { Text("接着执行平行校准") }
    Button(onClick = { send("UNALIGN") }, enabled = enabled) { Text("收臂并去校准（先恢复角度，再返回平移）") }
    OutlinedButton(onClick = { send("QR") }, enabled = enabled) { Text("测试读取二维码") }
    Text("请使用当前v2相机main.py。校准后可切换到机械臂页单次取放；去校准前不执行底盘移动。无视觉回复时持续等待，可点停止。")
}

@Composable
private fun ManualDebug(enabled: Boolean, send: (String) -> Unit) {
    var channel by rememberSaveable { mutableIntStateOf(0) }
    var angle by rememberSaveable { mutableStateOf("0") }
    var basePulse by rememberSaveable { mutableStateOf("1000") }
    Options(listOf("底座", "转盘", "夹爪"), channel) { channel = it }
    if (channel == 0) NumberField("底座PWM脉宽（500～2500µs）", basePulse) { basePulse = it }
    else NumberField("舵机目标角度（0～270°）", angle) { angle = it }
    val value = (if (channel == 0) basePulse else angle).toIntOrNull()
    Button(onClick = { send("SERVO,${"BTG"[channel]},$value") },
        enabled = enabled && value != null && value in (if (channel == 0) 500..2500 else 0..270)) { Text("舵机到位") }
    var distance by rememberSaveable { mutableStateOf("100") }
    var rpm by rememberSaveable { mutableStateOf("300") }
    NumberField("底盘单次距离（1～3000mm）", distance) { distance = it }
    NumberField("底盘速度（RPM）", rpm) { rpm = it }
    val speed = rpm.toIntOrNull(); val mm = distance.toIntOrNull()
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        listOf('F' to "前", 'B' to "后", 'L' to "左", 'R' to "右").forEach { (d, text) ->
            OutlinedButton(onClick = { send("MOVE,$d,$mm,$speed") }, enabled = enabled && mm != null && mm in 1..3000 && speed != null && speed in 1..2000) { Text(text) }
        }
    }
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        OutlinedButton(onClick = { send("TURN,L,90,150") }, enabled = enabled) { Text("左转90°") }
        OutlinedButton(onClick = { send("TURN,R,90,150") }, enabled = enabled) { Text("右转90°") }
    }
    Text("转向需IMU；首次转向记录参考，后续按累计路线角度转向。")
}
