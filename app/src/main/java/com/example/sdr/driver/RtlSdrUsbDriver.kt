package com.example.sdr.driver

import android.content.Context
import android.hardware.usb.UsbConstants
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbEndpoint
import android.hardware.usb.UsbInterface
import android.hardware.usb.UsbManager
import com.example.sdr.model.DirectSamplingMode
import com.example.sdr.model.SdrSourceType
import com.example.sdr.model.TunerType
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.sync.Mutex
import kotlinx.coroutines.sync.withLock
import kotlinx.coroutines.withContext
import kotlin.math.roundToLong

/**
 * Native Kotlin Android USB Host driver for Realtek RTL2832U + Rafael Micro R820T/R820T2/R860/R828D
 * dongles (including Nooelec NESDR SMArt v5 and RTL-SDR Blog V3/V4/V5). Uses UsbDeviceConnection
 * control and bulk transfers directly via android.hardware.usb without requiring root or external
 * driver APKs. Includes the v5-required I2C repeater settle delay, retried I2C control transfers,
 * and R820T2/R860 PLL lock recovery.
 */
class RtlSdrUsbDriver(
    private val context: Context,
    private val device: UsbDevice
) : SdrSource {

    override val sourceType: SdrSourceType = SdrSourceType.USB_OTG
    override var tunerType: TunerType = TunerType.R820T
        private set

    override val isConnected: Boolean
        get() = connection != null && bulkEndpoint != null

    private val usbManager: UsbManager
        get() = context.getSystemService(Context.USB_SERVICE) as UsbManager

    private val controlMutex = Mutex()
    private val bulkMutex = Mutex()
    @Volatile
    private var closing: Boolean = false
    @Volatile
    private var needsEndpointReset: Boolean = false
    private var connection: UsbDeviceConnection? = null
    private var usbInterface: UsbInterface? = null
    private var bulkEndpoint: UsbEndpoint? = null

    private var currentSampleRateHz: Int = 2_400_000
    private var currentCenterFreqHz: Long = 100_000_000L
    private var currentPpm: Int = 0
    private var currentDirectSampling: DirectSamplingMode = DirectSamplingMode.DISABLED

    // Reusable zero-offset buffer capped at 16 KB for Android usbfs compatibility
    private val bulkScratch = ByteArray(MAX_BULK_TRANSFER_BYTES)

    // R820T shadow registers (0x05..0x1F)
    private val r82xxRegs = IntArray(R82XX_NUM_REGS).apply {
        R82XX_INIT_REGS.copyInto(this)
    }

    override suspend fun open(): Result<Unit> = withContext(Dispatchers.IO) {
        controlMutex.withLock {
            runCatching {
                if (!usbManager.hasPermission(device)) {
                    throw IllegalStateException("USB permission not granted for ${device.deviceName}. Tap Permit to grant access.")
                }
                val conn = usbManager.openDevice(device)
                    ?: throw IllegalStateException(
                        "Unable to open USB device ${device.deviceName}. Check your OTG adapter/cable and close any other SDR apps."
                    )

                val iface = findInterface(device)
                    ?: run {
                        conn.close()
                        throw IllegalStateException("No RTL2832U bulk USB interface found on ${device.deviceName}")
                    }
                if (!conn.claimInterface(iface, true)) {
                    conn.close()
                    throw IllegalStateException(
                        "Failed to claim USB interface ${iface.id}. Another app or driver may be using the dongle."
                    )
                }

                connection = conn
                usbInterface = iface

                val ep = findBulkInEndpoint(iface)
                    ?: throw IllegalStateException("Bulk IN endpoint not found on USB interface ${iface.id}")
                bulkEndpoint = ep

                R82XX_INIT_REGS.copyInto(r82xxRegs)
                currentDirectSampling = DirectSamplingMode.DISABLED
                currentPpm = 0
                closing = false

                initializeRtl2832u(conn)
                detectAndInitTuner(conn)
                resetBulkEndpointBuffer(conn)
                needsEndpointReset = false
                delay(8L)
            }.onFailure {
                closeInternal()
            }
        }
    }

    override suspend fun close() = withContext(Dispatchers.IO) {
        closing = true
        controlMutex.withLock {
            closeInternal()
        }
    }

    private fun closeInternal() {
        closing = true
        val conn = connection
        val iface = usbInterface
        if (conn != null) {
            runCatching {
                demodWriteReg(conn, 1, 0x01, 0x10, 1)
                // Power down baseband
                writeReg(conn, BLOCK_SYSB, REG_DEMOD_CTL, 0x20, 1)
            }
            if (iface != null) {
                runCatching { conn.releaseInterface(iface) }
            }
            runCatching { conn.close() }
        }
        connection = null
        usbInterface = null
        bulkEndpoint = null
    }

    override suspend fun setCenterFrequency(freqHz: Long) {
        withContext(Dispatchers.IO) {
            controlMutex.withLock {
                val conn = connection ?: return@withLock
                currentCenterFreqHz = freqHz
                val correctedFreq = (freqHz * (1.0 + currentPpm / 1_000_000.0)).roundToLong()

                if (currentDirectSampling != DirectSamplingMode.DISABLED) {
                    setIfFrequency(conn, correctedFreq)
                } else {
                    withI2cRepeater(conn) {
                        tuneR82xx(conn, correctedFreq)
                    }
                }
            }
        }
    }

    override suspend fun setSampleRate(sampleRateHz: Int) {
        withContext(Dispatchers.IO) {
            controlMutex.withLock {
                val conn = connection ?: return@withLock
                val clamped = sampleRateHz.coerceIn(225_001, 3_200_000)
                currentSampleRateHz = clamped

                val rsampRatio = ((RTL_XTAL_HZ.toDouble() * (1 shl 22)) / clamped.toDouble()).roundToLong()
                val realRsampRatio = rsampRatio and 0x0FFFFFFCL
                val realRate = (RTL_XTAL_HZ.toDouble() * (1 shl 22)) / realRsampRatio.toDouble()

                // Configure R82xx IF bandwidth if needed
                withI2cRepeater(conn) {
                    setR82xxBandwidth(conn, clamped)
                }

                val tmp1 = ((realRsampRatio ushr 16) and 0xFFFF).toInt()
                val tmp2 = (realRsampRatio and 0xFFFF).toInt()
                demodWriteReg(conn, 1, 0x9F, tmp1, 2)
                demodWriteReg(conn, 1, 0xA1, tmp2, 2)

                // Reset demodulator for new sample rate
                demodWriteReg(conn, 1, 0x01, 0x14, 1)
                demodWriteReg(conn, 1, 0x01, 0x10, 1)
                needsEndpointReset = true
                currentSampleRateHz = realRate.toInt()
            }
        }
    }

    override suspend fun setGainMode(manual: Boolean) {
        withContext(Dispatchers.IO) {
            controlMutex.withLock {
                val conn = connection ?: return@withLock
                withI2cRepeater(conn) {
                    setR82xxGainMode(conn, manual)
                }
            }
        }
    }

    override suspend fun setGain(tenthsDb: Int) {
        withContext(Dispatchers.IO) {
            controlMutex.withLock {
                val conn = connection ?: return@withLock
                withI2cRepeater(conn) {
                    setR82xxGain(conn, tenthsDb)
                }
            }
        }
    }

    override suspend fun setRtlAgc(enabled: Boolean) {
        withContext(Dispatchers.IO) {
            controlMutex.withLock {
                val conn = connection ?: return@withLock
                demodWriteReg(conn, 0, 0x19, if (enabled) 0x25 else 0x05, 1)
            }
        }
    }

    override suspend fun setBiasTee(enabled: Boolean) {
        withContext(Dispatchers.IO) {
            controlMutex.withLock {
                val conn = connection ?: return@withLock
                // GPIO 0 controls Bias-T on RTL-SDR Blog V3/V4/V5
                setGpioOutput(conn, 0)
                setGpioBit(conn, 0, enabled)
            }
        }
    }

    override suspend fun setDirectSampling(mode: DirectSamplingMode) {
        withContext(Dispatchers.IO) {
            controlMutex.withLock {
                val conn = connection ?: return@withLock
                if (mode == currentDirectSampling) return@withLock
                currentDirectSampling = mode
                when (mode) {
                    DirectSamplingMode.DISABLED -> {
                        demodWriteReg(conn, 1, 0xB1, 0x1B, 1)
                        demodWriteReg(conn, 0, 0x08, 0xCD, 1)
                        demodWriteReg(conn, 0, 0x06, 0x80, 1)
                        setIfFrequency(conn, R82XX_IF_FREQ_HZ)
                        // Re-enable spectral inversion for high-side LO on R820T/R820T2/R828D
                        demodWriteReg(conn, 1, 0x15, 0x01, 1)
                    }
                    DirectSamplingMode.I_BRANCH -> {
                        demodWriteReg(conn, 1, 0xB1, 0x1A, 1)
                        demodWriteReg(conn, 0, 0x08, 0x4D, 1)
                        demodWriteReg(conn, 0, 0x06, 0x80, 1)
                        // Direct sampling does not use high-side R820T2 LO mixing
                        demodWriteReg(conn, 1, 0x15, 0x00, 1)
                    }
                    DirectSamplingMode.Q_BRANCH -> {
                        demodWriteReg(conn, 1, 0xB1, 0x1A, 1)
                        demodWriteReg(conn, 0, 0x08, 0x4D, 1)
                        demodWriteReg(conn, 0, 0x06, 0x90, 1)
                        // Direct sampling on Q-branch (Nooelec NESDR SMArt v5 100 kHz - 25 MHz)
                        demodWriteReg(conn, 1, 0x15, 0x00, 1)
                    }
                }
                needsEndpointReset = true
            }
        }
    }

    override suspend fun setPpmCorrection(ppm: Int) {
        withContext(Dispatchers.IO) {
            controlMutex.withLock {
                currentPpm = ppm.coerceIn(-200, 200)
                val conn = connection ?: return@withLock
                val correctedFreq = (currentCenterFreqHz * (1.0 + currentPpm / 1_000_000.0)).roundToLong()
                if (currentDirectSampling != DirectSamplingMode.DISABLED) {
                    setIfFrequency(conn, correctedFreq)
                } else {
                    withI2cRepeater(conn) {
                        tuneR82xx(conn, correctedFreq)
                    }
                }
            }
        }
    }

    override suspend fun readIqSamples(buffer: ByteArray, byteCount: Int): Int =
        withContext(Dispatchers.IO) {
            bulkMutex.withLock {
                val target = (byteCount.coerceAtMost(buffer.size)) and 1.inv()
                if (target <= 0) return@withLock 0

                var offset = 0
                var zeroReads = 0
                var errorRetries = 0
                while (offset < target && !closing) {
                    val conn = connection ?: return@withLock if (offset > 0) (offset and 1.inv()) else -1
                    val ep = bulkEndpoint ?: return@withLock if (offset > 0) (offset and 1.inv()) else -1
                    // Keep every bulkTransfer zero-offset and <= 16 KB for Android usbfs compatibility
                    val chunkLen = (target - offset).coerceAtMost(MAX_BULK_TRANSFER_BYTES)
                    val n = conn.bulkTransfer(ep, bulkScratch, chunkLen, BULK_TIMEOUT_MS)
                    when {
                        n < 0 -> {
                            if (closing || connection !== conn) {
                                return@withLock if (offset > 0) (offset and 1.inv()) else -1
                            }
                            if (errorRetries < MAX_BULK_RETRIES) {
                                errorRetries++
                                // Recover a stalled RTL2832U endpoint FIFO before giving up
                                controlMutex.withLock {
                                    if (!closing && connection === conn) {
                                        runCatching { resetBulkEndpointBuffer(conn) }
                                    }
                                }
                                delay(5L)
                            } else {
                                return@withLock if (offset > 0) (offset and 1.inv()) else -1
                            }
                        }
                        n == 0 -> {
                            zeroReads++
                            if (zeroReads >= MAX_ZERO_READS) {
                                return@withLock offset and 1.inv()
                            }
                            delay(2L)
                        }
                        else -> {
                            val copyLen = n.coerceAtMost(target - offset)
                            System.arraycopy(bulkScratch, 0, buffer, offset, copyLen)
                            offset += copyLen
                            zeroReads = 0
                            errorRetries = 0
                        }
                    }
                }
                offset and 1.inv()
            }
        }

    override suspend fun flushBuffer() {
        withContext(Dispatchers.IO) {
            bulkMutex.withLock {
                val conn = connection ?: return@withLock
                val ep = bulkEndpoint ?: return@withLock
                val shouldReset = needsEndpointReset
                if (shouldReset) {
                    needsEndpointReset = false
                    controlMutex.withLock {
                        if (!closing && connection === conn) {
                            runCatching { resetBulkEndpointBuffer(conn) }
                        }
                    }
                    delay(4L)
                }
                // Drain up to two stale 16 KB buffers without stalling the endpoint on every tune hop
                repeat(2) {
                    if (closing || connection !== conn) return@withLock
                    val n = conn.bulkTransfer(ep, bulkScratch, bulkScratch.size, FLUSH_TIMEOUT_MS)
                    if (n <= 0) return@withLock
                }
            }
        }
    }

    private suspend fun initializeRtl2832u(conn: UsbDeviceConnection) {
        // Wake & verify control endpoint with a 1-time retry for cold-plugged dongles
        var sysctlRc = writeRegChecked(conn, BLOCK_USBB, REG_USB_SYSCTL, 0x09, 1)
        if (sysctlRc < 0) {
            delay(25)
            sysctlRc = writeRegChecked(conn, BLOCK_USBB, REG_USB_SYSCTL, 0x09, 1)
        }
        if (sysctlRc < 0) {
            throw IllegalStateException(
                "RTL2832U USB control transfer failed (rc=$sysctlRc). Use a powered OTG adapter or reconnect the dongle."
            )
        }
        writeReg(conn, BLOCK_USBB, REG_USB_EPA_MAXPKT, 0x0002, 2)
        writeReg(conn, BLOCK_USBB, REG_USB_EPA_CTL, 0x1002, 2)

        // Power on demodulator
        writeReg(conn, BLOCK_SYSB, REG_DEMOD_CTL_1, 0x22, 1)
        writeReg(conn, BLOCK_SYSB, REG_DEMOD_CTL, 0xE8, 1)

        // Reset demodulator
        demodWriteReg(conn, 1, 0x01, 0x14, 1)
        demodWriteReg(conn, 1, 0x01, 0x10, 1)

        // Disable spectrum inversion and adjacent channel rejection
        demodWriteReg(conn, 1, 0x15, 0x00, 1)
        demodWriteReg(conn, 1, 0x16, 0x0000, 2)

        // Clear DDC shift registers
        for (i in 0..5) {
            demodWriteReg(conn, 1, 0x16 + i, 0x00, 1)
        }

        // Load FIR filter coefficients
        for (i in FIR_COEFFS.indices) {
            demodWriteReg(conn, 1, 0x1C + i, FIR_COEFFS[i], 1)
        }

        // Enable SDR mode, disable DAGC, enable zero-IF
        demodWriteReg(conn, 0, 0x19, 0x05, 1)
        demodWriteReg(conn, 1, 0x93, 0xF0, 1)
        demodWriteReg(conn, 1, 0x94, 0x0F, 1)
        demodWriteReg(conn, 1, 0x11, 0x00, 1)
        demodWriteReg(conn, 1, 0x04, 0x00, 1)
        demodWriteReg(conn, 0, 0x61, 0x60, 1)
        demodWriteReg(conn, 0, 0x06, 0x80, 1)
        demodWriteReg(conn, 1, 0xB1, 0x1B, 1)
        demodWriteReg(conn, 0, 0x0D, 0x83, 1)
    }

    private suspend fun detectAndInitTuner(conn: UsbDeviceConnection) {
        withI2cRepeater(conn) {
            var r820tChipRaw = i2cReadReg(conn, R820T_I2C_ADDR, 0x00)
            if (r820tChipRaw < 0) {
                // Extra settle retry for cold-plugged Nooelec NESDR SMArt v5 silicon
                delay(10L)
                r820tChipRaw = i2cReadReg(conn, R820T_I2C_ADDR, 0x00)
            }
            val r828dChipRaw = if (r820tChipRaw >= 0 && (bitRev8(r820tChipRaw) == 0x69 || r820tChipRaw == 0x69)) {
                -1
            } else {
                i2cReadReg(conn, R828D_I2C_ADDR, 0x00)
            }

            tunerType = detectTunerType(r820tChipRaw, r828dChipRaw)

            val i2cAddr = if (tunerType == TunerType.R828D) R828D_I2C_ADDR else R820T_I2C_ADDR
            for (i in R82XX_INIT_REGS.indices) {
                i2cWriteReg(conn, i2cAddr, 0x05 + i, R82XX_INIT_REGS[i], maxRetries = I2C_INIT_MAX_RETRIES)
            }
            setR82xxBandwidth(conn, currentSampleRateHz)
            tuneR82xx(conn, currentCenterFreqHz.coerceIn(24_000_000L, 1_766_000_000L))
        }
        setIfFrequency(conn, R82XX_IF_FREQ_HZ)
        // Enable spectral inversion for high-side LO in R820T/R820T2/R860/R828D
        demodWriteReg(conn, 1, 0x15, 0x01, 1)
    }

    private suspend fun tuneR82xx(conn: UsbDeviceConnection, freqHz: Long) {
        val i2cAddr = if (tunerType == TunerType.R828D) R828D_I2C_ADDR else R820T_I2C_ADDR
        val safeFreqHz = freqHz.coerceIn(24_000_000L, 1_766_000_000L)
        setR82xxMux(conn, i2cAddr, safeFreqHz)

        val loFreqHz = safeFreqHz + R82XX_IF_FREQ_HZ
        val vcoMin = 1_770_000_000L
        var mixDiv = 2
        var divNum = 0
        while (mixDiv < 64 && loFreqHz * mixDiv < vcoMin) {
            mixDiv = mixDiv shl 1
            divNum++
        }

        // Write divider bits [7:5] in register 0x10 while preserving lower bits
        writeR82xxRegMask(conn, i2cAddr, 0x10, (divNum and 0x07) shl 5, 0xE0)

        val vcoFreq = loFreqHz.toDouble() * mixDiv.toDouble()
        val pllRef = RTL_XTAL_HZ.toDouble()
        val nint = (vcoFreq / (2.0 * pllRef)).toInt().coerceAtLeast(13)
        val vcoFra = vcoFreq - 2.0 * pllRef * nint
        val sdm = ((65536.0 * vcoFra) / (2.0 * pllRef)).roundToLong().toInt().coerceIn(0, 65535)

        val ni = ((nint - 13) / 4).coerceIn(0, 63)
        val si = (nint - 13) % 4
        writeR82xxReg(conn, i2cAddr, 0x14, (ni and 0x3F) or ((si and 0x03) shl 6))
        // Toggle only PW_SDM bit 3 in 0x12 so VCO bias bits stay intact on R820T/R820T2/R860
        writeR82xxRegMask(conn, i2cAddr, 0x12, if (sdm == 0) 0x08 else 0x00, 0x08)
        writeR82xxReg(conn, i2cAddr, 0x16, sdm and 0xFF)
        writeR82xxReg(conn, i2cAddr, 0x15, (sdm ushr 8) and 0xFF)

        // Verify PLL lock (status reg 0x02 bit 6 after bit-reversal); step VCO current on miss
        val status = i2cReadBytes(conn, i2cAddr, 0x00, 3)
        if (status != null && !isR82xxPllLocked(status[2].toInt() and 0xFF)) {
            writeR82xxRegMask(conn, i2cAddr, 0x12, 0x60, 0xE0)
            delay(2L)
        }
    }

    private fun setR82xxMux(conn: UsbDeviceConnection, i2cAddr: Int, freqHz: Long) {
        val range = selectR82xxFreqRange(freqHz)
        // Open-drain setting (bit 3) for VHF low / UHF sub-bands
        writeR82xxRegMask(conn, i2cAddr, 0x17, range.openD, 0x08)
        // RF mux and polyphase filter bypass/routing (bits [7:6] and [1:0])
        writeR82xxRegMask(conn, i2cAddr, 0x1A, range.rfMuxPloy, 0xC3)
        // Tracking preselector capacitor (tf_c)
        writeR82xxReg(conn, i2cAddr, 0x1B, range.tfC)
        // Low crystal load cap (0 pF for R820T2 TCXO)
        writeR82xxRegMask(conn, i2cAddr, 0x10, 0x00, 0x03)
        // Clear IMR phase/gain calibration bits [5:0] before PLL lock
        writeR82xxRegMask(conn, i2cAddr, 0x08, 0x00, 0x3F)
        writeR82xxRegMask(conn, i2cAddr, 0x09, 0x00, 0x3F)
    }

    private fun setR82xxBandwidth(conn: UsbDeviceConnection, sampleRateHz: Int) {
        val i2cAddr = if (tunerType == TunerType.R828D) R828D_I2C_ADDR else R820T_I2C_ADDR
        val (reg0AVal, reg0BVal) = when {
            sampleRateHz <= 600_000 -> 0x1F to 0x6B
            sampleRateHz <= 1_200_000 -> 0x1F to 0x68
            sampleRateHz <= 2_000_000 -> 0x1E to 0x60
            else -> 0x1B to 0x60
        }
        writeR82xxRegMask(conn, i2cAddr, 0x0A, reg0AVal, 0x1F)
        writeR82xxRegMask(conn, i2cAddr, 0x0B, reg0BVal, 0xEF)
    }

    private fun setR82xxGainMode(conn: UsbDeviceConnection, manual: Boolean) {
        val i2cAddr = if (tunerType == TunerType.R828D) R828D_I2C_ADDR else R820T_I2C_ADDR
        // LNA AGC: 0x05 bit 4 (1 = manual, 0 = AGC)
        writeR82xxRegMask(conn, i2cAddr, 0x05, if (manual) 0x10 else 0x00, 0x10)
        // Mixer AGC: 0x07 bit 4 (0 = manual, 1 = AGC)
        writeR82xxRegMask(conn, i2cAddr, 0x07, if (manual) 0x00 else 0x10, 0x10)
        // VGA gain mode: 0x0C mask 0x9F (0x08 manual / 0x0B auto)
        writeR82xxRegMask(conn, i2cAddr, 0x0C, if (manual) 0x08 else 0x0B, 0x9F)
    }

    private fun setR82xxGain(conn: UsbDeviceConnection, tenthsDb: Int) {
        val i2cAddr = if (tunerType == TunerType.R828D) R828D_I2C_ADDR else R820T_I2C_ADDR
        val nearest = RtlSdrDeviceRegistry.nearestR820tGain(tenthsDb)
        val idx = RtlSdrDeviceRegistry.r820tGainsTenthsDb.indexOf(nearest).coerceIn(0, 28)
        val lnaIndex = ((idx + 1) / 2).coerceIn(0, 15)
        val mixerIndex = (idx / 2).coerceIn(0, 15)
        writeR82xxRegMask(conn, i2cAddr, 0x05, lnaIndex, 0x0F)
        writeR82xxRegMask(conn, i2cAddr, 0x07, mixerIndex, 0x0F)
    }

    private fun writeR82xxRegMask(
        conn: UsbDeviceConnection,
        i2cAddr: Int,
        reg: Int,
        value: Int,
        mask: Int
    ) {
        val idx = reg - 5
        val cur = if (idx in r82xxRegs.indices) r82xxRegs[idx] else 0
        val next = (cur and mask.inv()) or (value and mask)
        writeR82xxReg(conn, i2cAddr, reg, next)
    }

    private fun writeR82xxReg(conn: UsbDeviceConnection, i2cAddr: Int, reg: Int, value: Int) {
        val idx = reg - 5
        if (idx in r82xxRegs.indices) {
            r82xxRegs[idx] = value and 0xFF
        }
        i2cWriteReg(conn, i2cAddr, reg, value and 0xFF)
    }

    private fun setIfFrequency(conn: UsbDeviceConnection, freqHz: Long) {
        val ifFreq = ((-freqHz.toDouble() * (1 shl 22)) / RTL_XTAL_HZ.toDouble()).roundToLong()
        demodWriteReg(conn, 1, 0x19, ((ifFreq ushr 16) and 0x3F).toInt(), 1)
        demodWriteReg(conn, 1, 0x1A, ((ifFreq ushr 8) and 0xFF).toInt(), 1)
        demodWriteReg(conn, 1, 0x1B, (ifFreq and 0xFF).toInt(), 1)
    }

    private fun setGpioOutput(conn: UsbDeviceConnection, gpio: Int) {
        val gpd = readReg(conn, BLOCK_SYSB, REG_GPD, 1)
        if (gpd >= 0) {
            writeReg(conn, BLOCK_SYSB, REG_GPD, gpd and (1 shl gpio).inv(), 1)
        }
        val gpoe = readReg(conn, BLOCK_SYSB, REG_GPOE, 1)
        if (gpoe >= 0) {
            writeReg(conn, BLOCK_SYSB, REG_GPOE, gpoe or (1 shl gpio), 1)
        }
    }

    private fun setGpioBit(conn: UsbDeviceConnection, gpio: Int, high: Boolean) {
        val r = readReg(conn, BLOCK_SYSB, REG_GPO, 1)
        if (r < 0) return
        val next = if (high) r or (1 shl gpio) else r and (1 shl gpio).inv()
        writeReg(conn, BLOCK_SYSB, REG_GPO, next, 1)
    }

    private fun resetBulkEndpointBuffer(conn: UsbDeviceConnection) {
        writeReg(conn, BLOCK_USBB, REG_USB_EPA_CTL, 0x1002, 2)
        writeReg(conn, BLOCK_USBB, REG_USB_EPA_CTL, 0x0000, 2)
    }

    private suspend inline fun withI2cRepeater(
        conn: UsbDeviceConnection,
        block: () -> Unit
    ) {
        setI2cRepeater(conn, true)
        try {
            block()
        } finally {
            runCatching { setI2cRepeater(conn, false) }
        }
    }

    private suspend fun setI2cRepeater(conn: UsbDeviceConnection, enable: Boolean) {
        demodWriteReg(conn, 1, 0x01, if (enable) 0x18 else 0x10, 1)
        if (enable) {
            // Nooelec NESDR SMArt v5 requires ~5 ms settling after enabling the I2C repeater
            // to avoid EPIPE (broken pipe) stalls on initial R820T2/R860 tuner writes.
            delay(I2C_REPEATER_SETTLE_MS)
        }
    }

    private fun i2cWriteReg(
        conn: UsbDeviceConnection,
        i2cAddr: Int,
        reg: Int,
        value: Int,
        maxRetries: Int = I2C_MAX_RETRIES
    ) {
        val buf = byteArrayOf(reg.toByte(), value.toByte())
        var lastRc = -1
        repeat(maxRetries) { attempt ->
            lastRc = conn.controlTransfer(
                CTRL_OUT,
                0,
                i2cAddr,
                (BLOCK_IICB shl 8) or 0x10,
                buf,
                buf.size,
                CTRL_TIMEOUT_MS
            )
            if (lastRc == buf.size) return
            if (attempt < maxRetries - 1) {
                Thread.sleep(I2C_RETRY_DELAY_MS)
            }
        }
        throw IllegalStateException(
            "R820T2/R860 I2C write failed (addr=0x${i2cAddr.toString(16)}, reg=0x${reg.toString(16)}, rc=$lastRc). " +
                "Reconnect the Nooelec NESDR SMArt v5 via a reliable OTG adapter."
        )
    }

    private fun i2cReadReg(conn: UsbDeviceConnection, i2cAddr: Int, reg: Int): Int {
        val bytes = i2cReadBytes(conn, i2cAddr, reg, 1) ?: return -1
        return bytes[0].toInt() and 0xFF
    }

    private fun i2cReadBytes(
        conn: UsbDeviceConnection,
        i2cAddr: Int,
        reg: Int,
        len: Int
    ): ByteArray? {
        val regBuf = byteArrayOf(reg.toByte())
        val readBuf = ByteArray(len)
        repeat(I2C_MAX_RETRIES) { attempt ->
            val wr = conn.controlTransfer(CTRL_OUT, 0, i2cAddr, (BLOCK_IICB shl 8) or 0x10, regBuf, 1, CTRL_TIMEOUT_MS)
            if (wr >= 0) {
                val rd = conn.controlTransfer(CTRL_IN, 0, i2cAddr, BLOCK_IICB shl 8, readBuf, len, CTRL_TIMEOUT_MS)
                if (rd == len) return readBuf
            }
            if (attempt < I2C_MAX_RETRIES - 1) {
                Thread.sleep(I2C_RETRY_DELAY_MS)
            }
        }
        return null
    }

    private fun writeRegChecked(conn: UsbDeviceConnection, block: Int, addr: Int, value: Int, len: Int): Int {
        val data = if (len == 1) {
            byteArrayOf((value and 0xFF).toByte())
        } else {
            byteArrayOf(((value ushr 8) and 0xFF).toByte(), (value and 0xFF).toByte())
        }
        return conn.controlTransfer(CTRL_OUT, 0, addr, (block shl 8) or 0x10, data, len, CTRL_TIMEOUT_MS)
    }

    private fun writeReg(conn: UsbDeviceConnection, block: Int, addr: Int, value: Int, len: Int) {
        val rc = writeRegChecked(conn, block, addr, value, len)
        if (rc < 0) {
            throw IllegalStateException("USB register write failed (block=$block, addr=0x${addr.toString(16)}, rc=$rc)")
        }
    }

    private fun readReg(conn: UsbDeviceConnection, block: Int, addr: Int, len: Int): Int {
        val buf = ByteArray(len)
        val rc = conn.controlTransfer(CTRL_IN, 0, addr, block shl 8, buf, len, CTRL_TIMEOUT_MS)
        if (rc < len) return -1
        return if (len == 1) buf[0].toInt() and 0xFF
        else ((buf[1].toInt() and 0xFF) shl 8) or (buf[0].toInt() and 0xFF)
    }

    private fun demodWriteReg(conn: UsbDeviceConnection, page: Int, addr: Int, value: Int, len: Int) {
        val index = 0x10 or page
        val shiftedAddr = (addr shl 8) or 0x20
        val data = if (len == 1) {
            byteArrayOf((value and 0xFF).toByte())
        } else {
            byteArrayOf(((value ushr 8) and 0xFF).toByte(), (value and 0xFF).toByte())
        }
        val rc = conn.controlTransfer(CTRL_OUT, 0, shiftedAddr, index, data, len, CTRL_TIMEOUT_MS)
        if (rc < 0) {
            throw IllegalStateException("RTL2832U demod write failed (page=$page, addr=0x${addr.toString(16)}, rc=$rc)")
        }
        // Dummy demod read required by RTL2832U register latch
        val latch = ByteArray(1)
        conn.controlTransfer(CTRL_IN, 0, 0x0120, 0x0A, latch, 1, CTRL_TIMEOUT_MS)
    }

    private fun findInterface(device: UsbDevice): UsbInterface? {
        var fallback: UsbInterface? = null
        for (i in 0 until device.interfaceCount) {
            val iface = device.getInterface(i)
            if (findBulkInEndpoint(iface) != null) {
                if (iface.interfaceClass == UsbConstants.USB_CLASS_VENDOR_SPEC || iface.id == 0) {
                    return iface
                }
                if (fallback == null) fallback = iface
            }
        }
        return fallback
    }

    private fun findBulkInEndpoint(iface: UsbInterface): UsbEndpoint? {
        for (i in 0 until iface.endpointCount) {
            val ep = iface.getEndpoint(i)
            if (ep.type == UsbConstants.USB_ENDPOINT_XFER_BULK &&
                ep.direction == UsbConstants.USB_DIR_IN
            ) {
                return ep
            }
        }
        return null
    }

    companion object {
        private const val CTRL_OUT = UsbConstants.USB_TYPE_VENDOR or UsbConstants.USB_DIR_OUT
        private const val CTRL_IN = UsbConstants.USB_TYPE_VENDOR or UsbConstants.USB_DIR_IN
        private const val CTRL_TIMEOUT_MS = 500
        internal const val BULK_TIMEOUT_MS = 2500
        private const val FLUSH_TIMEOUT_MS = 40
        internal const val MAX_BULK_RETRIES = 3
        internal const val MAX_ZERO_READS = 12
        internal const val I2C_REPEATER_SETTLE_MS = 6L
        private const val I2C_RETRY_DELAY_MS = 3L
        private const val I2C_MAX_RETRIES = 3
        private const val I2C_INIT_MAX_RETRIES = 4
        internal const val MAX_BULK_TRANSFER_BYTES = 16_384

        private const val RTL_XTAL_HZ = 28_800_000L
        private const val R82XX_IF_FREQ_HZ = 3_570_000L

        private const val BLOCK_DEMOD = 0
        private const val BLOCK_USBB = 1
        private const val BLOCK_SYSB = 2
        private const val BLOCK_IICB = 6

        private const val REG_USB_SYSCTL = 0x2000
        private const val REG_USB_EPA_CTL = 0x2148
        private const val REG_USB_EPA_MAXPKT = 0x2158

        private const val REG_GPO = 0x3001
        private const val REG_GPOE = 0x3003
        private const val REG_GPD = 0x3004
        private const val REG_DEMOD_CTL = 0x3000
        private const val REG_DEMOD_CTL_1 = 0x300B

        private const val R820T_I2C_ADDR = 0x34
        private const val R828D_I2C_ADDR = 0x74
        private const val R82XX_NUM_REGS = 27

        private val FIR_COEFFS = intArrayOf(
            0xCA, 0xDC, 0xD7, 0xD8, 0xE0, 0xF2, 0x0E, 0x35,
            0x06, 0x50, 0x9C, 0x0D, 0x71, 0x11, 0x14, 0x71,
            0x74, 0x19, 0x41, 0xA5
        )

        private val R82XX_INIT_REGS = intArrayOf(
            0x83, 0x32, 0x75, 0xC0, 0x40, 0xD6, 0x6C, 0xF5,
            0x63, 0x75, 0x68, 0x6C, 0x83, 0x80, 0x00, 0x0F,
            0x00, 0xC0, 0x30, 0x48, 0xCC, 0x60, 0x00, 0x54,
            0xAE, 0x4A, 0xC0
        )

        internal data class R82xxFreqRange(
            val freqMhz: Int,
            val openD: Int,
            val rfMuxPloy: Int,
            val tfC: Int
        )

        private val R82XX_FREQ_RANGES = listOf(
            R82xxFreqRange(0, 0x08, 0x02, 0xDF),
            R82xxFreqRange(50, 0x08, 0x02, 0xBE),
            R82xxFreqRange(55, 0x08, 0x02, 0x8B),
            R82xxFreqRange(60, 0x08, 0x02, 0x7B),
            R82xxFreqRange(65, 0x08, 0x02, 0x69),
            R82xxFreqRange(70, 0x08, 0x02, 0x58),
            R82xxFreqRange(75, 0x00, 0x02, 0x48),
            R82xxFreqRange(80, 0x00, 0x02, 0x38),
            R82xxFreqRange(85, 0x00, 0x02, 0x28),
            R82xxFreqRange(90, 0x00, 0x02, 0x18),
            R82xxFreqRange(100, 0x00, 0x02, 0x18),
            R82xxFreqRange(110, 0x00, 0x02, 0x08),
            R82xxFreqRange(120, 0x00, 0x02, 0x24),
            R82xxFreqRange(140, 0x00, 0x02, 0x24),
            R82xxFreqRange(180, 0x00, 0x02, 0x13),
            R82xxFreqRange(220, 0x00, 0x02, 0x13),
            R82xxFreqRange(250, 0x08, 0x02, 0x13),
            R82xxFreqRange(280, 0x08, 0x02, 0x12),
            R82xxFreqRange(300, 0x08, 0x02, 0x12),
            R82xxFreqRange(320, 0x08, 0x02, 0x11),
            R82xxFreqRange(350, 0x08, 0x02, 0x11),
            R82xxFreqRange(400, 0x08, 0x02, 0x10),
            R82xxFreqRange(450, 0x08, 0x02, 0x10),
            R82xxFreqRange(500, 0x08, 0x42, 0x10),
            R82xxFreqRange(600, 0x08, 0x42, 0x10),
            R82xxFreqRange(650, 0x00, 0x40, 0x00)
        )

        internal fun bitRev8(value: Int): Int {
            var b = value and 0xFF
            b = ((b and 0xF0) ushr 4) or ((b and 0x0F) shl 4)
            b = ((b and 0xCC) ushr 2) or ((b and 0x33) shl 2)
            b = ((b and 0xAA) ushr 1) or ((b and 0x55) shl 1)
            return b
        }

        internal fun isR82xxPllLocked(rawStatusByte2: Int): Boolean {
            val decoded = bitRev8(rawStatusByte2)
            return (decoded and 0x40) != 0
        }

        internal fun detectTunerType(r820tRaw: Int, r828dRaw: Int): TunerType {
            val isR820t = r820tRaw >= 0 && (bitRev8(r820tRaw) == 0x69 || r820tRaw == 0x69)
            val isR828d = r828dRaw >= 0 && (bitRev8(r828dRaw) == 0x69 || r828dRaw == 0x69)
            return when {
                isR820t -> TunerType.R820T
                isR828d -> TunerType.R828D
                else -> TunerType.R820T
            }
        }

        internal fun selectR82xxFreqRange(freqHz: Long): R82xxFreqRange {
            val freqMhz = (freqHz / 1_000_000L).toInt()
            for (i in 0 until R82XX_FREQ_RANGES.lastIndex) {
                if (freqMhz < R82XX_FREQ_RANGES[i + 1].freqMhz) {
                    return R82XX_FREQ_RANGES[i]
                }
            }
            return R82XX_FREQ_RANGES.last()
        }
    }
}
