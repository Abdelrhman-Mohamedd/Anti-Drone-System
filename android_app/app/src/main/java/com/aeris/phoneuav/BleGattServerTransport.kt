package com.aeris.phoneuav

import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothGatt
import android.bluetooth.BluetoothGattCharacteristic
import android.bluetooth.BluetoothGattDescriptor
import android.bluetooth.BluetoothGattServer
import android.bluetooth.BluetoothGattServerCallback
import android.bluetooth.BluetoothGattService
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothProfile
import android.bluetooth.le.AdvertiseCallback
import android.bluetooth.le.AdvertiseData
import android.bluetooth.le.AdvertiseSettings
import android.bluetooth.le.BluetoothLeAdvertiser
import android.content.Context
import android.os.Build
import android.os.ParcelUuid
import java.util.concurrent.Executors
import java.util.concurrent.LinkedBlockingQueue

/**
 * Plain Bluetooth LE GATT Server transport (Samsung phone peripheral -> laptop bleak central).
 *
 * Key Android 12+ / Samsung S21 implementation details:
 * - Primary AdvertiseData carries only the 128-bit SERVICE_UUID (fits easily in 31-byte legacy adv).
 * - ScanResponse carries the Bluetooth device name (`setIncludeDeviceName(true)`), allowing the
 *   laptop to allowlist by SERVICE_UUID + Device Name + HELLO token without relying on rotating MACs.
 * - CHAR_SENSORS_UUID includes the standard CCCD (0x2902) descriptor for Notify subscriptions.
 * - Handles `onMtuChanged` dynamically and uses `FrameChunker` / `FrameReassembler` transparently
 *   so frames work cleanly at both MTU >= 247 (single packet) and fallback MTU 23 (chunked).
 * - Zero attack, drop, delay, replay, or tamper logic.
 */
@SuppressLint("MissingPermission")
class BleGattServerTransport(
    private val context: Context,
    private val onStatus: (connected: Boolean, statusText: String, mtu: Int) -> Unit,
    private val onIncoming: (Protocol.IncomingFrame) -> Unit
) {
    private val btManager = context.getSystemService(Context.BLUETOOTH_SERVICE) as BluetoothManager
    private val btAdapter: BluetoothAdapter? = btManager.adapter
    private var advertiser: BluetoothLeAdvertiser? = null
    private var gattServer: BluetoothGattServer? = null
    private var sensorsChar: BluetoothGattCharacteristic? = null

    private val txExecutor = Executors.newSingleThreadExecutor()
    private val txQueue = LinkedBlockingQueue<ByteArray>(32)
    private val chunker = FrameChunker()
    private val reassembler = FrameReassembler()

    @Volatile private var connectedDevice: BluetoothDevice? = null
    @Volatile private var notificationsEnabled = false
    @Volatile private var negotiatedMtu = 23
    @Volatile private var notifyInFlight = false
    @Volatile private var running = false
    @Volatile private var deviceNameForHello = "Galaxy-S21"
    @Volatile private var sharedToken = ""

    fun adapterDisplayName(): String {
        return try {
            btAdapter?.name?.takeIf { it.isNotBlank() } ?: Build.MODEL
        } catch (_: SecurityException) {
            Build.MODEL
        }
    }

    fun start(deviceName: String, token: String) {
        stop()
        deviceNameForHello = deviceName.ifBlank { adapterDisplayName() }
        sharedToken = token.trim()

        val adapter = btAdapter
        if (adapter == null || !adapter.isEnabled) {
            onStatus(false, "Bluetooth is OFF — enable Bluetooth", negotiatedMtu)
            return
        }
        val adv = adapter.bluetoothLeAdvertiser
        if (adv == null) {
            onStatus(false, "BLE peripheral advertising unsupported on adapter", negotiatedMtu)
            return
        }

        val server = btManager.openGattServer(context, gattCallback)
        if (server == null) {
            onStatus(false, "Failed to open GATT server (check permissions)", negotiatedMtu)
            return
        }

        val service = BluetoothGattService(
            Protocol.SERVICE_UUID,
            BluetoothGattService.SERVICE_TYPE_PRIMARY
        )
        val sensors = BluetoothGattCharacteristic(
            Protocol.CHAR_SENSORS_UUID,
            BluetoothGattCharacteristic.PROPERTY_NOTIFY,
            BluetoothGattCharacteristic.PERMISSION_READ
        )
        val cccd = BluetoothGattDescriptor(
            Protocol.CCCD_UUID,
            BluetoothGattDescriptor.PERMISSION_READ or BluetoothGattDescriptor.PERMISSION_WRITE
        )
        sensors.addDescriptor(cccd)

        val display = BluetoothGattCharacteristic(
            Protocol.CHAR_DISPLAY_UUID,
            BluetoothGattCharacteristic.PROPERTY_WRITE_NO_RESPONSE or BluetoothGattCharacteristic.PROPERTY_WRITE,
            BluetoothGattCharacteristic.PERMISSION_WRITE
        )
        service.addCharacteristic(sensors)
        service.addCharacteristic(display)
        server.addService(service)

        this.gattServer = server
        this.sensorsChar = sensors
        this.advertiser = adv
        this.running = true

        val settings = AdvertiseSettings.Builder()
            .setAdvertiseMode(AdvertiseSettings.ADVERTISE_MODE_LOW_LATENCY)
            .setTxPowerLevel(AdvertiseSettings.ADVERTISE_TX_POWER_HIGH)
            .setConnectable(true)
            .setTimeout(0)
            .build()

        // Keep 128-bit UUID in primary adv (21B <= 31B), device name in scanResponse!
        val advData = AdvertiseData.Builder()
            .setIncludeDeviceName(false)
            .setIncludeTxPowerLevel(false)
            .addServiceUuid(ParcelUuid(Protocol.SERVICE_UUID))
            .build()

        val scanResp = AdvertiseData.Builder()
            .setIncludeDeviceName(true)
            .build()

        adv.startAdvertising(settings, advData, scanResp, advertiseCallback)
        onStatus(false, "BLE Advertising (${adapterDisplayName()})...", negotiatedMtu)
    }

    fun stop() {
        running = false
        notificationsEnabled = false
        notifyInFlight = false
        connectedDevice = null
        txQueue.clear()
        try {
            advertiser?.stopAdvertising(advertiseCallback)
        } catch (_: Exception) {
        }
        try {
            gattServer?.close()
        } catch (_: Exception) {
        }
        advertiser = null
        gattServer = null
        sensorsChar = null
        onStatus(false, "BLE Stopped", negotiatedMtu)
    }

    fun sendSensorSample(sample: SensorSample) {
        if (!running || !notificationsEnabled || connectedDevice == null) return
        val wire = Protocol.encodeSensor(sample)
        enqueueFrame(wire, dropOldestIfFull = true)
    }

    private fun enqueueFrame(wireFrame: ByteArray, dropOldestIfFull: Boolean) {
        val attPayload = (negotiatedMtu - 3).coerceAtLeast(20)
        val chunks = chunker.chunk(wireFrame, attPayload)
        if (chunks.isEmpty()) return
        txExecutor.execute {
            if (dropOldestIfFull && txQueue.remainingCapacity() < chunks.size) {
                txQueue.clear()
            }
            for (c in chunks) {
                txQueue.offer(c)
            }
            drainNextPacket()
        }
    }

    private fun drainNextPacket() {
        if (!running || !notificationsEnabled || notifyInFlight) return
        val dev = connectedDevice ?: return
        val server = gattServer ?: return
        val ch = sensorsChar ?: return
        val pkt = txQueue.poll() ?: return
        notifyInFlight = true
        val ok = sendNotifyCompat(server, dev, ch, pkt)
        if (!ok) {
            notifyInFlight = false
        }
    }

    @Suppress("DEPRECATION")
    private fun sendNotifyCompat(
        server: BluetoothGattServer,
        device: BluetoothDevice,
        characteristic: BluetoothGattCharacteristic,
        value: ByteArray
    ): Boolean {
        return try {
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
                server.notifyCharacteristicChanged(device, characteristic, false, value) ==
                    BluetoothGatt.GATT_SUCCESS
            } else {
                characteristic.value = value
                server.notifyCharacteristicChanged(device, characteristic, false)
            }
        } catch (_: Exception) {
            false
        }
    }

    private val advertiseCallback = object : AdvertiseCallback() {
        override fun onStartSuccess(settingsInEffect: AdvertiseSettings?) {
            onStatus(false, "BLE Advertising (${adapterDisplayName()}) — Waiting for laptop", negotiatedMtu)
        }

        override fun onStartFailure(errorCode: Int) {
            onStatus(false, "BLE Advertise failed (code=$errorCode)", negotiatedMtu)
        }
    }

    private val gattCallback = object : BluetoothGattServerCallback() {
        override fun onConnectionStateChange(device: BluetoothDevice, status: Int, newState: Int) {
            if (newState == BluetoothProfile.STATE_CONNECTED) {
                connectedDevice = device
                notificationsEnabled = false
                notifyInFlight = false
                negotiatedMtu = 23
                txQueue.clear()
                onStatus(true, "BLE Connected (subscribing...)", negotiatedMtu)
            } else if (newState == BluetoothProfile.STATE_DISCONNECTED) {
                if (connectedDevice?.address == device.address) {
                    connectedDevice = null
                    notificationsEnabled = false
                    notifyInFlight = false
                    txQueue.clear()
                    onStatus(false, "BLE Disconnected — Advertising (${adapterDisplayName()})", negotiatedMtu)
                }
            }
        }

        override fun onMtuChanged(device: BluetoothDevice, mtu: Int) {
            negotiatedMtu = mtu.coerceAtLeast(23)
            val label = if (notificationsEnabled) "BLE Streaming (MTU=$negotiatedMtu)" else "BLE Connected (MTU=$negotiatedMtu)"
            onStatus(connectedDevice != null, label, negotiatedMtu)
        }

        override fun onDescriptorReadRequest(
            device: BluetoothDevice,
            requestId: Int,
            offset: Int,
            descriptor: BluetoothGattDescriptor
        ) {
            if (descriptor.uuid == Protocol.CCCD_UUID) {
                val value = if (notificationsEnabled) {
                    BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE
                } else {
                    BluetoothGattDescriptor.DISABLE_NOTIFICATION_VALUE
                }
                gattServer?.sendResponse(device, requestId, BluetoothGatt.GATT_SUCCESS, offset, value)
            } else {
                gattServer?.sendResponse(device, requestId, BluetoothGatt.GATT_FAILURE, offset, null)
            }
        }

        override fun onDescriptorWriteRequest(
            device: BluetoothDevice,
            requestId: Int,
            descriptor: BluetoothGattDescriptor,
            preparedWrite: Boolean,
            responseNeeded: Boolean,
            offset: Int,
            value: ByteArray?
        ) {
            if (descriptor.uuid == Protocol.CCCD_UUID) {
                val enable = value != null && value.contentEquals(BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE)
                if (responseNeeded) {
                    gattServer?.sendResponse(device, requestId, BluetoothGatt.GATT_SUCCESS, offset, value)
                }
                if (enable) {
                    // Enqueue HELLO first on txExecutor before opening sensor traffic
                    val helloWire = Protocol.encodeHello(deviceNameForHello, sharedToken)
                    txExecutor.execute {
                        txQueue.clear()
                        val attPayload = (negotiatedMtu - 3).coerceAtLeast(20)
                        for (c in chunker.chunk(helloWire, attPayload)) {
                            txQueue.offer(c)
                        }
                        notificationsEnabled = true
                        drainNextPacket()
                    }
                    onStatus(true, "BLE Streaming (MTU=$negotiatedMtu)", negotiatedMtu)
                } else {
                    notificationsEnabled = false
                    onStatus(true, "BLE Connected (notify disabled)", negotiatedMtu)
                }
            } else if (responseNeeded) {
                gattServer?.sendResponse(device, requestId, BluetoothGatt.GATT_FAILURE, offset, null)
            }
        }

        override fun onCharacteristicWriteRequest(
            device: BluetoothDevice,
            requestId: Int,
            characteristic: BluetoothGattCharacteristic,
            preparedWrite: Boolean,
            responseNeeded: Boolean,
            offset: Int,
            value: ByteArray?
        ) {
            if (characteristic.uuid == Protocol.CHAR_DISPLAY_UUID && value != null) {
                val assembled = reassembler.feed(value)
                if (assembled != null) {
                    Protocol.decodeIncoming(assembled)?.let(onIncoming)
                }
                if (responseNeeded) {
                    gattServer?.sendResponse(device, requestId, BluetoothGatt.GATT_SUCCESS, offset, null)
                }
            } else if (responseNeeded) {
                gattServer?.sendResponse(device, requestId, BluetoothGatt.GATT_FAILURE, offset, null)
            }
        }

        override fun onNotificationSent(device: BluetoothDevice, status: Int) {
            txExecutor.execute {
                notifyInFlight = false
                drainNextPacket()
            }
        }
    }
}
