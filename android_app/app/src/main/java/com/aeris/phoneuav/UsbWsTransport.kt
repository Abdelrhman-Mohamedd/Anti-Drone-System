package com.aeris.phoneuav

import android.util.Base64
import java.io.BufferedInputStream
import java.io.DataInputStream
import java.io.OutputStream
import java.net.InetSocketAddress
import java.net.Socket
import java.security.MessageDigest
import java.security.SecureRandom
import java.util.concurrent.LinkedBlockingQueue
import java.util.concurrent.TimeUnit

/**
 * Pure Java-socket RFC 6455 binary WebSocket client for USB `adb reverse tcp:8766 tcp:8766`.
 *
 * Connects strictly to loopback `127.0.0.1:8766` (USB port-forwarded to laptop's WebSocketPhoneTransport),
 * performs the same HELLO/HELLO_ACK token verification, and exchanges identical binary frames.
 * Zero attack, drop, delay, replay, or tamper logic.
 */
class UsbWsTransport(
    private val host: String = "127.0.0.1",
    private val port: Int = 8766,
    private val onStatus: (connected: Boolean, statusText: String) -> Unit,
    private val onIncoming: (Protocol.IncomingFrame) -> Unit
) {
    private val rng = SecureRandom()
    private val txQueue = LinkedBlockingQueue<ByteArray>(32)
    @Volatile private var running = false
    @Volatile private var socket: Socket? = null
    private var workerThread: Thread? = null

    fun start(deviceName: String, token: String) {
        stop()
        running = true
        val t = Thread { runLoop(deviceName, token) }
        t.isDaemon = true
        t.name = "UsbWsTransport"
        workerThread = t
        t.start()
    }

    fun stop() {
        running = false
        txQueue.clear()
        try {
            socket?.close()
        } catch (_: Exception) {
        }
        socket = null
        workerThread?.interrupt()
        workerThread = null
        onStatus(false, "USB WS Stopped")
    }

    fun sendSensorSample(sample: SensorSample) {
        if (!running || socket == null) return
        val wire = Protocol.encodeSensor(sample)
        if (txQueue.remainingCapacity() == 0) {
            txQueue.poll()
        }
        txQueue.offer(wire)
    }

    private fun runLoop(deviceName: String, token: String) {
        while (running) {
            onStatus(false, "USB WS Connecting to $host:$port (adb reverse)...")
            var sock: Socket? = null
            try {
                sock = Socket()
                sock.connect(InetSocketAddress(host, port), 2000)
                sock.tcpNoDelay = true
                sock.soTimeout = 1000
                socket = sock

                val input = DataInputStream(BufferedInputStream(sock.getInputStream()))
                val output = sock.getOutputStream()
                performHandshake(input, output)

                // Send HELLO immediately
                writeWsBinaryFrame(output, Protocol.encodeHello(deviceName, token))
                onStatus(true, "USB WS Connected ($host:$port)")

                val writer = Thread {
                    try {
                        while (running && !sock.isClosed) {
                            val frame = txQueue.poll(100, TimeUnit.MILLISECONDS) ?: continue
                            synchronized(output) {
                                writeWsBinaryFrame(output, frame)
                            }
                        }
                    } catch (_: Exception) {
                    }
                }
                writer.isDaemon = true
                writer.start()

                while (running && !sock.isClosed) {
                    val wsFrame = try {
                        readWsFrame(input)
                    } catch (_: java.net.SocketTimeoutException) {
                        continue
                    } ?: break

                    when (wsFrame.first) {
                        0x8 -> break // CLOSE
                        0x9 -> synchronized(output) { writeWsFrame(output, 0xA, wsFrame.second) } // PING -> PONG
                        0x2 -> Protocol.decodeIncoming(wsFrame.second)?.let(onIncoming)
                    }
                }
                writer.interrupt()
            } catch (_: Exception) {
                if (running) {
                    onStatus(false, "USB WS Waiting for laptop ($host:$port)...")
                }
            } finally {
                socket = null
                try {
                    sock?.close()
                } catch (_: Exception) {
                }
            }
            if (running) {
                try {
                    Thread.sleep(1000)
                } catch (_: InterruptedException) {
                    break
                }
            }
        }
    }

    private fun performHandshake(input: DataInputStream, output: OutputStream) {
        val keyBytes = ByteArray(16)
        rng.nextBytes(keyBytes)
        val key = Base64.encodeToString(keyBytes, Base64.NO_WRAP)
        val req = buildString {
            append("GET /phone HTTP/1.1\r\n")
            append("Host: $host:$port\r\n")
            append("Upgrade: websocket\r\n")
            append("Connection: Upgrade\r\n")
            append("Sec-WebSocket-Key: $key\r\n")
            append("Sec-WebSocket-Version: 13\r\n\r\n")
        }
        output.write(req.toByteArray(Charsets.US_ASCII))
        output.flush()

        val headerBuf = StringBuilder()
        var lastFour = 0
        while (true) {
            val b = input.read()
            if (b < 0) throw IllegalStateException("EOF during WS handshake")
            headerBuf.append(b.toChar())
            lastFour = ((lastFour shl 8) or (b and 0xFF))
            if (lastFour == 0x0D0A0D0A) break
            if (headerBuf.length > 8192) throw IllegalStateException("WS response header too large")
        }
        val lines = headerBuf.toString().split("\r\n")
        if (lines.isEmpty() || !lines[0].contains("101")) {
            throw IllegalStateException("WS upgrade failed: ${lines.firstOrNull()}")
        }
        val expectedAccept = Base64.encodeToString(
            MessageDigest.getInstance("SHA-1")
                .digest((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").toByteArray(Charsets.US_ASCII)),
            Base64.NO_WRAP
        )
        val gotAccept = lines.drop(1)
            .firstOrNull { it.lowercase().startsWith("sec-websocket-accept:") }
            ?.substringAfter(":")?.trim()
        if (gotAccept != expectedAccept) {
            throw IllegalStateException("Invalid Sec-WebSocket-Accept")
        }
    }

    private fun writeWsBinaryFrame(output: OutputStream, payload: ByteArray) {
        writeWsFrame(output, 0x2, payload)
    }

    private fun writeWsFrame(output: OutputStream, opcode: Int, payload: ByteArray) {
        val maskKey = ByteArray(4)
        rng.nextBytes(maskKey)
        val len = payload.size
        val header = when {
            len < 126 -> byteArrayOf((0x80 or opcode).toByte(), (0x80 or len).toByte())
            len < 65536 -> byteArrayOf(
                (0x80 or opcode).toByte(),
                (0x80 or 126).toByte(),
                ((len ushr 8) and 0xFF).toByte(),
                (len and 0xFF).toByte()
            )
            else -> throw IllegalArgumentException("Payload too large")
        }
        val masked = ByteArray(len)
        for (i in 0 until len) {
            masked[i] = (payload[i].toInt() xor maskKey[i and 3].toInt()).toByte()
        }
        output.write(header)
        output.write(maskKey)
        output.write(masked)
        output.flush()
    }

    private fun readWsFrame(input: DataInputStream): Pair<Int, ByteArray>? {
        val b0 = input.read()
        if (b0 < 0) return null
        val b1 = input.read()
        if (b1 < 0) return null
        val opcode = b0 and 0x0F
        val masked = (b1 and 0x80) != 0
        var len = b1 and 0x7F
        if (len == 126) {
            len = input.readUnsignedShort()
        } else if (len == 127) {
            val l = input.readLong()
            if (l > 65536L) throw IllegalStateException("WS frame too large")
            len = l.toInt()
        }
        val maskKey = if (masked) ByteArray(4).also { input.readFully(it) } else null
        val payload = ByteArray(len)
        if (len > 0) input.readFully(payload)
        if (maskKey != null) {
            for (i in 0 until len) {
                payload[i] = (payload[i].toInt() xor maskKey[i and 3].toInt()).toByte()
            }
        }
        return opcode to payload
    }
}
