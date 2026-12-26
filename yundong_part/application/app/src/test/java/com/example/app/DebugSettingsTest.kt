package com.example.app

import java.net.ServerSocket
import java.util.concurrent.CountDownLatch
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit
import org.junit.Assert.*
import org.junit.Test

class DebugSettingsTest {
    @Test fun migratesOldBaseAnglesOnceAndUsesPulseLimits() {
        assertEquals("500", basePulseSetting(null, "0", 1000))
        assertEquals("833", basePulseSetting(null, "60", 1000))
        assertEquals("1000", basePulseSetting(null, "90", 1000))
        assertEquals("1500", basePulseSetting(null, "180", 1000))
        assertEquals("2500", basePulseSetting(null, "360", 1000))
        assertEquals("1501", basePulseSetting("1501", "180", 1000))
        assertEquals("1000", basePulseSetting(null, "invalid", 1000))
        assertNotNull(DebugPose.parse("15", "-10", "500", "2000"))
        assertNotNull(DebugPose.parse("15", "-10", "2500", "2000"))
        assertNull(DebugPose.parse("15", "-10", "180", "2000"))
        assertNull(DebugPose.parse("15", "-10", "499", "2000"))
        assertNull(DebugPose.parse("15", "-10", "2501", "2000"))
    }
    @Test fun convertsMmWithoutLosingTenthsAndRejectsInvalidMotion() {
        assertEquals(DebugPose(1101, -40, 1500, 2000), DebugPose.parse("110.1", "-40", "1500", "2000"))
        assertEquals("110.1", DebugPose(1101, -40, 1500).rText())
        assertNull(DebugPose.parse("110.01", "-40", "1500", "2000"))
        assertNull(DebugPose.parse("251", "-40", "1500", "2000"))
        assertNull(DebugPose.parse("110", "-301", "1500", "2000"))
        assertNull(DebugPose.parse("110", "-40", "2501", "2000"))
        assertNull(DebugPose.parse("NaN", "-40", "1500", "2000"))
    }
    @Test fun defaultsMatchV2SeparatePickPutAndStackHeights() {
        assertEquals(DebugPose(1100, -40, 1500), DebugPose.default(0, 0, 1))
        assertEquals(DebugPose(1190, -126, 1444), DebugPose.default(1, 0, 1))
        assertEquals(DebugPose(1200, -126, 1444), DebugPose.default(1, 1, 1))
        assertEquals(DebugPose(1200, -66, 1444), DebugPose.default(2, 2, 1))
    }
    @Test fun debugCommandIsOneLineAndDoesNotStartAutonomousMission() {
        ServerSocket(0).use { server ->
            val connected = CountDownLatch(1)
            val executor = Executors.newSingleThreadExecutor()
            val result = executor.submit<String> {
                server.accept().use { socket -> socket.soTimeout = 3000; socket.getInputStream().bufferedReader().readLine() }
            }
            val client = RobotTcpClient({ ok, _ -> if (ok) connected.countDown() }, {})
            try {
                client.connect("127.0.0.1", server.localPort)
                assertTrue(connected.await(3, TimeUnit.SECONDS))
                val id = client.sendDebug("ARM,2,G,1190,-126,1444,2000,120,225,-17,917")
                assertTrue(id in 1..2147483647L)
                assertEquals("DBG,$id,ARM,2,G,1190,-126,1444,2000,120,225,-17,917", result.get(3, TimeUnit.SECONDS))
                assertThrows(IllegalArgumentException::class.java) { client.sendDebug("STOP\nDBG,9,INIT") }
            } finally { client.close(); executor.shutdownNow() }
        }
    }
}
