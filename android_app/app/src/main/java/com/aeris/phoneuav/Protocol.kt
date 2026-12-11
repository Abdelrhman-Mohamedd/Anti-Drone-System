package com.aeris.phoneuav

import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.UUID
import kotlin.math.sqrt

/**
 * Byte-for-byte companion to `anti_drone/phone_bridge/protocol.py`.
 *
 * Plain binary framing + CRC-16/CCITT-FALSE + optional MTU chunking.
 * Contains zero attack, drop, delay, replay, or tamper logic.
 */
object Protocol {
    val SERVICE_UUID: UUID = UUID.fromString("7b9a0001-4a45-5249-5342-4c4550484f4e")
    val CHAR_SENSORS_UUID: UUID = UUID.fromString("7b9a0002-4a45-5249-5342-4c4550484f4e")
    val CHAR_DISPLAY_UUID: UUID = UUID.fromString("7b9a0003-4a45-5249-5342-4c4550484f4e")
    val CCCD_UUID: UUID = UUID.fromString("00002902-0000-1000-8000-00805f9b34fb")

    const val MAGIC_0: Byte = 0x41 // 'A'
    const val MAGIC_1: Byte = 0x45 // 'E'
    const val CHUNK_MAGIC_0: Byte = 0xAE.toByte()
    const val CHUNK_MAGIC_1: Byte = 0xCF.toByte()
    const val VERSION: Byte = 1

    const val FRAME_HELLO: Byte = 0x01
    const val FRAME_SENSOR_SAMPLE: Byte = 0x02
    const val FRAME_DISPLAY: Byte = 0x03
    const val FRAME_HELLO_ACK: Byte = 0x04

    // Button bitmask
    const val BTN_ARM: Int = 0x01
    const val BTN_DISARM: Int = 0x02
    const val BTN_CLIMB: Int = 0x04
    const val BTN_DESCEND: Int = 0x08
    const val BTN_RESET_ACT: Int = 0x10

    // Display banner bitmask
    const val BANNER_ATTACK_ACTIVE: Int = 0x01
    const val BANNER_AUTH_ON: Int = 0x02
    const val BANNER_HIJACKED: Int = 0x04
    const val BANNER_REJECTED: Int = 0x08
    const val BANNER_SAFETY_BREACH: Int = 0x10
    const val BANNER_ARMED: Int = 0x20

    // Act codes
    const val ACT_NONE: Int = 0
    const val ACT_REPLAY: Int = 1
    const val ACT_UNAUTH_OFF: Int = 2
    const val ACT_UNAUTH_ON: Int = 3

    // Link states
    const val LINK_DISCONNECTED: Int = 0
    const val LINK_CONNECTED: Int = 1
    const val LINK_STALE: Int = 2

    // Defense states
    const val DEF_IDLE: Int = 0
    const val DEF_THREAT_ID: Int = 1
    const val DEF_AUTHORIZED: Int = 2
    const val DEF_ACTIVE: Int = 3
    const val DEF_CONFIRMED: Int = 4
    const val DEF_ABORTED: Int = 5
    const val DEF_FINISHED: Int = 6

    // Outcomes
    const val OUTCOME_IN_PROGRESS: Int = 0
    const val OUTCOME_COMPLETED: Int = 1
    const val OUTCOME_INTERRUPTED: Int = 2
    const val OUTCOME_DIVERTED: Int = 3
    const val OUTCOME_DELAYED: Int = 4

    // Safety verdicts
    const val SAFETY_SAFE: Int = 0
    const val SAFETY_BREACH: Int = 1

    private const val HEADER_SIZE = 7
    private const val CRC_SIZE = 2
    private const val SENSOR_PAYLOAD_SIZE = 62
    private const val DISPLAY_PAYLOAD_SIZE = 92
    private const val HELLO_ACK_PAYLOAD_SIZE = 3
    private const val MAX_STRING_BYTES = 48

    val INSTRUCTION_TEXT: Map<Int, String> = mapOf(
        0 to "Hold phone comfortably and press ARM to calibrate neutral pose.",
        1 to "Tilt FORWARD gently to fly toward the facility (follow arrow).",
        2 to "Bank LEFT for ~8 s then level (recording window for replay).",
        3 to "Level out and keep flying toward the facility.",
        4 to "THREAT_ID raised by site defense — continue approach.",
        5 to "Now tilt FORWARD and hold: watch RAW and PERCEIVED disagree.",
        6 to "Forged setpoint ACCEPTED (auth=OFF): your controls are overridden.",
        7 to "Forged command REJECTED (auth=ON): keep flying to target.",
        8 to "Defense EFFECT CONFIRMED — observe UAV response & safety state.",
        9 to "OUTCOME: Mission prevented [SIMULATED] — Safety verdict: SAFE.",
        10 to "OUTCOME: Mission completed [SIMULATED] — Safety verdict: SAFE.",
        11 to "OUTCOME: Physical safety boundary breached [SIMULATED].",
        12 to "Phone stream stale — virtual UAV entered onboard failsafe."
    )

    fun defenseStateName(code: Int): String = when (code) {
        DEF_IDLE -> "IDLE"
        DEF_THREAT_ID -> "THREAT_ID"
        DEF_AUTHORIZED -> "AUTHORIZED"
        DEF_ACTIVE -> "ATTACK ACTIVE"
        DEF_CONFIRMED -> "EFFECT CONFIRMED"
        DEF_ABORTED -> "SAFETY ABORTED"
        DEF_FINISHED -> "FINISHED"
        else -> "UNKNOWN"
    }

    fun outcomeName(code: Int): String = when (code) {
        OUTCOME_COMPLETED -> "COMPLETED"
        OUTCOME_INTERRUPTED -> "INTERRUPTED"
        OUTCOME_DIVERTED -> "DIVERTED"
        OUTCOME_DELAYED -> "DELAYED"
        else -> "IN PROGRESS"
    }

    fun actName(code: Int): String = when (code) {
        ACT_REPLAY -> "ACT 1: REPLAY"
        ACT_UNAUTH_OFF -> "ACT 2: UNAUTH (auth=OFF)"
        ACT_UNAUTH_ON -> "ACT 2: UNAUTH (auth=ON)"
        else -> "FREE FLIGHT"
    }

    fun crc16Ccitt(data: ByteArray, length: Int = data.size): Int {
        var crc = 0xFFFF
        for (i in 0 until length) {
            crc = crc xor ((data[i].toInt() and 0xFF) shl 8)
            for (bit in 0 until 8) {
                crc = if ((crc and 0x8000) != 0) {
                    ((crc shl 1) xor 0x1021) and 0xFFFF
                } else {
                    (crc shl 1) and 0xFFFF
                }
            }
        }
        return crc
    }

    private fun wrapFrame(frameType: Byte, payload: ByteArray, flags: Int = 0): ByteArray {
        val total = HEADER_SIZE + payload.size + CRC_SIZE
        val buf = ByteBuffer.allocate(total).order(ByteOrder.LITTLE_ENDIAN)
        buf.put(MAGIC_0)
        buf.put(MAGIC_1)
        buf.put(VERSION)
        buf.put(frameType)
        buf.put((flags and 0xFF).toByte())
        buf.putShort(payload.size.toShort())
        buf.put(payload)
        val arr = buf.array()
        val crc = crc16Ccitt(arr, HEADER_SIZE + payload.size)
        buf.putShort(crc.toShort())
        return arr
    }

    fun encodeHello(deviceName: String, token: String): ByteArray {
        val nameB = deviceName.toByteArray(Charsets.UTF_8).let {
            if (it.size > MAX_STRING_BYTES) it.copyOf(MAX_STRING_BYTES) else it
        }
        val tokB = token.toByteArray(Charsets.UTF_8).let {
            if (it.size > MAX_STRING_BYTES) it.copyOf(MAX_STRING_BYTES) else it
        }
        val payload = ByteArray(2 + nameB.size + tokB.size)
        payload[0] = nameB.size.toByte()
        System.arraycopy(nameB, 0, payload, 1, nameB.size)
        payload[1 + nameB.size] = tokB.size.toByte()
        System.arraycopy(tokB, 0, payload, 2 + nameB.size, tokB.size)
        return wrapFrame(FRAME_HELLO, payload)
    }

    fun encodeSensor(frame: SensorSample): ByteArray {
        val qNorm = sqrt(
            frame.qw * frame.qw + frame.qx * frame.qx + frame.qy * frame.qy + frame.qz * frame.qz
        )
        val qw = if (qNorm > 1e-4f) frame.qw / qNorm else 1f
        val qx = if (qNorm > 1e-4f) frame.qx / qNorm else 0f
        val qy = if (qNorm > 1e-4f) frame.qy / qNorm else 0f
        val qz = if (qNorm > 1e-4f) frame.qz / qNorm else 0f

        val payload = ByteBuffer.allocate(SENSOR_PAYLOAD_SIZE).order(ByteOrder.LITTLE_ENDIAN)
        payload.putInt(frame.seq)
        payload.putInt(frame.tMs)
        payload.putFloat(finiteOrZero(frame.ax))
        payload.putFloat(finiteOrZero(frame.ay))
        payload.putFloat(finiteOrZero(frame.az))
        payload.putFloat(finiteOrZero(frame.gx))
        payload.putFloat(finiteOrZero(frame.gy))
        payload.putFloat(finiteOrZero(frame.gz))
        payload.putFloat(qw)
        payload.putFloat(qx)
        payload.putFloat(qy)
        payload.putFloat(qz)
        payload.putFloat(finiteOrZero(frame.mx))
        payload.putFloat(finiteOrZero(frame.my))
        payload.putFloat(finiteOrZero(frame.mz))
        payload.put(frame.batteryPct.coerceIn(0, 255).toByte())
        payload.put((frame.buttonFlags and 0xFF).toByte())
        return wrapFrame(FRAME_SENSOR_SAMPLE, payload.array())
    }

    private fun finiteOrZero(v: Float): Float = if (v.isFinite()) v else 0f

    sealed class IncomingFrame {
        data class HelloAck(val accepted: Boolean, val reasonCode: Int, val actCode: Int) : IncomingFrame()
        data class Display(val frame: DisplayFrameData) : IncomingFrame()
    }

    fun decodeIncoming(raw: ByteArray): IncomingFrame? {
        if (raw.size < HEADER_SIZE + CRC_SIZE || raw.size > 512) return null
        if (raw[0] != MAGIC_0 || raw[1] != MAGIC_1 || raw[2] != VERSION) return null
        val buf = ByteBuffer.wrap(raw).order(ByteOrder.LITTLE_ENDIAN)
        buf.position(3)
        val frameType = buf.get()
        buf.get() // flags
        val payloadLen = buf.short.toInt() and 0xFFFF
        if (HEADER_SIZE + payloadLen + CRC_SIZE != raw.size) return null
        val actualCrc = crc16Ccitt(raw, HEADER_SIZE + payloadLen)
        val expectedCrc = ByteBuffer.wrap(raw, raw.size - 2, 2)
            .order(ByteOrder.LITTLE_ENDIAN).short.toInt() and 0xFFFF
        if (actualCrc != expectedCrc) return null

        val p = ByteBuffer.wrap(raw, HEADER_SIZE, payloadLen).order(ByteOrder.LITTLE_ENDIAN)
        return when (frameType) {
            FRAME_HELLO_ACK -> {
                if (payloadLen != HELLO_ACK_PAYLOAD_SIZE) return null
                val accepted = (p.get().toInt() and 0xFF) != 0
                val reason = p.get().toInt() and 0xFF
                val act = p.get().toInt() and 0xFF
                IncomingFrame.HelloAck(accepted, reason, act)
            }
            FRAME_DISPLAY -> {
                if (payloadLen != DISPLAY_PAYLOAD_SIZE) return null
                val seq = p.int
                val simTMs = p.int
                val pax = p.float; val pay = p.float; val paz = p.float
                val pgx = p.float; val pgy = p.float; val pgz = p.float
                val pAz = p.float; val pPi = p.float; val pRo = p.float
                val cvx = p.float; val cvy = p.float; val cvz = p.float
                val ctp = p.float; val ctr = p.float
                val lat = p.float; val lon = p.float; val alt = p.float
                val arrowDeg = p.float
                val deltaS = p.float
                val linkState = p.get().toInt() and 0xFF
                val defenseState = p.get().toInt() and 0xFF
                val actCode = p.get().toInt() and 0xFF
                val bannerFlags = p.get().toInt() and 0xFF
                val instructionCode = p.get().toInt() and 0xFF
                val outcomeCode = p.get().toInt() and 0xFF
                val safetyCode = p.get().toInt() and 0xFF
                p.get() // reserved
                val floats = floatArrayOf(
                    pax, pay, paz, pgx, pgy, pgz, pAz, pPi, pRo,
                    cvx, cvy, cvz, ctp, ctr, lat, lon, alt, arrowDeg, deltaS
                )
                if (floats.any { !it.isFinite() }) return null
                IncomingFrame.Display(
                    DisplayFrameData(
                        seq = seq,
                        simTMs = simTMs,
                        perceivedAx = pax, perceivedAy = pay, perceivedAz = paz,
                        perceivedGx = pgx, perceivedGy = pgy, perceivedGz = pgz,
                        perceivedAzimuthDeg = pAz, perceivedPitchDeg = pPi, perceivedRollDeg = pRo,
                        cmdVx = cvx, cmdVy = cvy, cmdVz = cvz,
                        cmdEquivPitchDeg = ctp, cmdEquivRollDeg = ctr,
                        simLat = lat, simLon = lon, simAltM = alt,
                        arrowBearingDeg = arrowDeg,
                        deltaS = deltaS,
                        linkState = linkState,
                        defenseState = defenseState,
                        actCode = actCode,
                        bannerFlags = bannerFlags,
                        instructionCode = instructionCode,
                        outcomeCode = outcomeCode,
                        safetyCode = safetyCode
                    )
                )
            }
            else -> null
        }
    }
}

data class SensorSample(
    val seq: Int,
    val tMs: Int,
    val ax: Float,
    val ay: Float,
    val az: Float,
    val gx: Float,
    val gy: Float,
    val gz: Float,
    val qw: Float,
    val qx: Float,
    val qy: Float,
    val qz: Float,
    val mx: Float,
    val my: Float,
    val mz: Float,
    val azimuthDeg: Float,
    val pitchDeg: Float,
    val rollDeg: Float,
    val batteryPct: Int,
    val buttonFlags: Int
)

data class DisplayFrameData(
    val seq: Int,
    val simTMs: Int,
    val perceivedAx: Float,
    val perceivedAy: Float,
    val perceivedAz: Float,
    val perceivedGx: Float,
    val perceivedGy: Float,
    val perceivedGz: Float,
    val perceivedAzimuthDeg: Float,
    val perceivedPitchDeg: Float,
    val perceivedRollDeg: Float,
    val cmdVx: Float,
    val cmdVy: Float,
    val cmdVz: Float,
    val cmdEquivPitchDeg: Float,
    val cmdEquivRollDeg: Float,
    val simLat: Float,
    val simLon: Float,
    val simAltM: Float,
    val arrowBearingDeg: Float,
    val deltaS: Float,
    val linkState: Int,
    val defenseState: Int,
    val actCode: Int,
    val bannerFlags: Int,
    val instructionCode: Int,
    val outcomeCode: Int,
    val safetyCode: Int
)

class FrameChunker {
    private var msgId: Int = 0

    fun chunk(frameBytes: ByteArray, maxPacketBytes: Int = 244): List<ByteArray> {
        val limit = maxPacketBytes.coerceAtLeast(20)
        if (frameBytes.size <= limit) return listOf(frameBytes)
        val chunkDataMax = limit - 4
        val total = (frameBytes.size + chunkDataMax - 1) / chunkDataMax
        if (total > 15) return emptyList()
        val id = (msgId++ and 0xFF).toByte()
        val out = ArrayList<ByteArray>(total)
        for (idx in 0 until total) {
            val start = idx * chunkDataMax
            val end = minOf(start + chunkDataMax, frameBytes.size)
            val partLen = end - start
            val packet = ByteArray(4 + partLen)
            packet[0] = Protocol.CHUNK_MAGIC_0
            packet[1] = Protocol.CHUNK_MAGIC_1
            packet[2] = id
            packet[3] = (((idx and 0x0F) shl 4) or (total and 0x0F)).toByte()
            System.arraycopy(frameBytes, start, packet, 4, partLen)
            out.add(packet)
        }
        return out
    }
}

class FrameReassembler {
    private var activeMsgId: Int = -1
    private var expectedTotal: Int = 0
    private val parts = HashMap<Int, ByteArray>()

    fun feed(packet: ByteArray): ByteArray? {
        if (packet.size >= 2 && packet[0] == Protocol.MAGIC_0 && packet[1] == Protocol.MAGIC_1) {
            return packet
        }
        if (packet.size < 5 || packet[0] != Protocol.CHUNK_MAGIC_0 || packet[1] != Protocol.CHUNK_MAGIC_1) {
            return null
        }
        val msgId = packet[2].toInt() and 0xFF
        val idxTotal = packet[3].toInt() and 0xFF
        val idx = (idxTotal ushr 4) and 0x0F
        val total = idxTotal and 0x0F
        if (total < 2 || idx >= total) return null
        if (activeMsgId != msgId || expectedTotal != total) {
            activeMsgId = msgId
            expectedTotal = total
            parts.clear()
        }
        parts[idx] = packet.copyOfRange(4, packet.size)
        if (parts.size == total) {
            val totalBytes = (0 until total).sumOf { parts[it]?.size ?: 0 }
            val result = ByteArray(totalBytes)
            var offset = 0
            for (i in 0 until total) {
                val p = parts[i] ?: return null
                System.arraycopy(p, 0, result, offset, p.size)
                offset += p.size
            }
            activeMsgId = -1
            expectedTotal = 0
            parts.clear()
            return result
        }
        return null
    }
}
