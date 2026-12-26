package com.example.app

import java.math.BigDecimal

/** R内部为0.1mm，界面显示mm；Z为mm，底座为500..2500us。堆叠Z填写最终高度。 */
internal data class DebugPose(val r: Int, val z: Int, val baseUs: Int, val rpm: Int = 2000) {
    fun valid() = r in 0..2500 && z in -300..100 && baseUs in 500..2500 && rpm in 1..2000
    fun body() = "$r,$z,$baseUs,$rpm"
    fun rText() = BigDecimal(r).movePointLeft(1).stripTrailingZeros().toPlainString()
    companion object {
        fun parse(r: String, z: String, baseUs: String, rpm: String): DebugPose? = runCatching {
            DebugPose(BigDecimal(r.trim()).movePointRight(1).intValueExact(), z.trim().toInt(),
                baseUs.trim().toInt(), rpm.trim().toInt()).takeIf { it.valid() }
        }.getOrNull()
        fun default(zone: Int, job: Int, position: Int): DebugPose {
            require(zone in 0..2 && job in 0..2 && position in 0..2)
            if (zone == 0 && position == 1) return DebugPose(1100, -40, 1500)
            val r = if (job == 0) listOf(1540, 1190, 1850) else listOf(1520, 1200, 1850)
            return DebugPose(r[position], listOf(-128, -126, -120)[position] + if (job == 2) 60 else 0,
                listOf(1661, 1444, 1244)[position])
        }
    }
}

/** 仅迁移旧App保存的角度；运行指令及新设置都直接使用us，不反算角度。 */
internal fun basePulseSetting(savedUs: String?, legacyDegrees: String?, defaultUs: Int): String {
    if (savedUs != null) return savedUs
    val degrees = legacyDegrees?.toIntOrNull()?.takeIf { it in 0..360 }
        ?: return defaultUs.toString()
    return (500 + (degrees * 2000 + 180) / 360).toString()
}
