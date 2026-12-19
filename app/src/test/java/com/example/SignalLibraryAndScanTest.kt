package com.example

import android.app.Application
import android.content.Intent
import android.hardware.usb.UsbManager
import androidx.test.core.app.ApplicationProvider
import com.example.sdr.driver.RtlSdrUsbDriver
import com.example.sdr.driver.SdrSource
import com.example.sdr.dsp.SpectrumSweepController
import com.example.sdr.model.AnalyzerMode
import com.example.sdr.model.DetectedSignal
import com.example.sdr.model.DirectSamplingMode
import com.example.sdr.model.ScanConfig
import com.example.sdr.model.SdrSettings
import com.example.sdr.model.SdrSourceType
import com.example.sdr.model.SignalQuality
import com.example.sdr.model.TunerType
import com.example.sdr.ui.SdrViewModel
import kotlinx.coroutines.flow.first
import kotlinx.coroutines.runBlocking
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.annotation.Config
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.sin

@RunWith(RobolectricTestRunner::class)
@Config(sdk = [36])
class SignalLibraryAndScanTest {

    @Test
    fun `viewmodel deletes single, batch selected, keeps strongest, and clears all saved signals`() {
        val app = ApplicationProvider.getApplicationContext<Application>()
        val vm = SdrViewModel(app)
        vm.clearAllSavedSignals()

        val sigWeak = DetectedSignal(
            freqHz = 91_300_000L,
            peakDbFs = -55f,
            noiseFloorDbFs = -90f,
            snrDb = 35f,
            quality = SignalQuality.STRONG,
            bandLabel = "FM Broadcast"
        )
        val sigStrongest = DetectedSignal(
            freqHz = 98_500_000L,
            peakDbFs = -25f,
            noiseFloorDbFs = -90f,
            snrDb = 65f,
            quality = SignalQuality.STRONG,
            bandLabel = "FM Broadcast"
        )
        val sigMid = DetectedSignal(
            freqHz = 104_300_000L,
            peakDbFs = -42f,
            noiseFloorDbFs = -90f,
            snrDb = 48f,
            quality = SignalQuality.STRONG,
            bandLabel = "FM Broadcast"
        )

        vm.saveDetectedSignalManually(sigWeak)
        vm.saveDetectedSignalManually(sigStrongest)
        vm.saveDetectedSignalManually(sigMid)
        assertEquals(3, vm.uiState.value.savedSignals.size)

        // Pin strongest and keep only strongest
        val strongestId = vm.uiState.value.savedSignals.first { it.freqHz == 98_500_000L }.id
        vm.toggleSavedSignalPin(strongestId)
        vm.keepOnlyStrongestSavedSignal()
        assertEquals(1, vm.uiState.value.savedSignals.size)
        assertEquals(98_500_000L, vm.uiState.value.savedSignals.first().freqHz)

        // Re-add and test batch delete + single delete + clearAll (even pinned)
        vm.saveDetectedSignalManually(sigWeak)
        vm.saveDetectedSignalManually(sigMid)
        assertEquals(3, vm.uiState.value.savedSignals.size)

        val weakId = vm.uiState.value.savedSignals.first { it.freqHz == 91_300_000L }.id
        vm.deleteSavedSignal(weakId)
        assertEquals(2, vm.uiState.value.savedSignals.size)

        val midId = vm.uiState.value.savedSignals.first { it.freqHz == 104_300_000L }.id
        vm.deleteSavedSignals(setOf(midId))
        assertEquals(1, vm.uiState.value.savedSignals.size)

        vm.clearAllSavedSignals()
        assertTrue(vm.uiState.value.savedSignals.isEmpty())
    }

    @Test
    fun `band scan with onlySaveStrongest enabled saves only the single highest SNR peak`() = runBlocking {
        val sampleRate = 2_400_000
        val controller = SpectrumSweepController()
        val settings = SdrSettings(
            analyzerMode = AnalyzerMode.BAND_SCAN,
            sampleRateHz = sampleRate,
            fftSize = 1024,
            scanConfig = ScanConfig(
                minFreqHz = 96_000_000L,
                maxFreqHz = 101_000_000L,
                minSnrDb = 10f,
                autoSaveFairSignals = true,
                onlySaveStrongest = true,
                continuousLoop = false
            )
        )

        val twoToneSource = object : SdrSource {
            override val sourceType = SdrSourceType.RTL_TCP
            override val tunerType = TunerType.R820T
            override var isConnected = true
            private var tunedCenter = 96_000_000L

            override suspend fun open() = Result.success(Unit)
            override suspend fun close() { isConnected = false }
            override suspend fun setCenterFrequency(freqHz: Long) { tunedCenter = freqHz }
            override suspend fun setSampleRate(sampleRateHz: Int) = Unit
            override suspend fun setGainMode(manual: Boolean) = Unit
            override suspend fun setGain(tenthsDb: Int) = Unit
            override suspend fun setRtlAgc(enabled: Boolean) = Unit
            override suspend fun setBiasTee(enabled: Boolean) = Unit
            override suspend fun setDirectSampling(mode: DirectSamplingMode) = Unit
            override suspend fun setPpmCorrection(ppm: Int) = Unit
            override suspend fun flushBuffer() = Unit

            override suspend fun readIqSamples(buffer: ByteArray, byteCount: Int): Int {
                val pairs = byteCount / 2
                val rng = kotlin.random.Random(42)
                // Place moderate tone at 97.0 MHz and dominant tone at 99.2 MHz with thermal noise
                for (n in 0 until pairs) {
                    val t = n.toDouble() / sampleRate.toDouble()
                    var iAcc = rng.nextDouble(-3.0, 3.0)
                    var qAcc = rng.nextDouble(-3.0, 3.0)
                    val f1Offset = 97_000_000.0 - tunedCenter
                    if (kotlin.math.abs(f1Offset) < sampleRate * 0.45) {
                        val ph = 2.0 * PI * f1Offset * t
                        iAcc += 18.0 * cos(ph)
                        qAcc += 18.0 * sin(ph)
                    }
                    val f2Offset = 99_200_000.0 - tunedCenter
                    if (kotlin.math.abs(f2Offset) < sampleRate * 0.45) {
                        val ph = 2.0 * PI * f2Offset * t
                        iAcc += 95.0 * cos(ph)
                        qAcc += 95.0 * sin(ph)
                    }
                    buffer[n * 2] = (127.5 + iAcc).toInt().coerceIn(0, 255).toByte()
                    buffer[n * 2 + 1] = (127.5 + qAcc).toInt().coerceIn(0, 255).toByte()
                }
                return byteCount
            }
        }

        val savedPeaks = mutableListOf<DetectedSignal>()
        val discoveredPeaks = mutableListOf<DetectedSignal>()

        controller.runStream(
            source = twoToneSource,
            settingsProvider = { settings },
            onFrame = {},
            onSignalsDetected = { peaks, allowAutoSave ->
                discoveredPeaks.addAll(peaks)
                if (allowAutoSave) {
                    savedPeaks.addAll(peaks)
                    peaks.size
                } else {
                    0
                }
            },
            onScanPassComplete = {},
            onError = { throw it }
        )

        assertTrue("Expected at least 2 peaks discovered", discoveredPeaks.size >= 2)
        assertEquals("Expected exactly 1 strongest peak saved", 1, savedPeaks.size)
        assertTrue(
            "Expected strongest peak near 99.2 MHz, got ${savedPeaks[0].freqHz}",
            kotlin.math.abs(savedPeaks[0].freqHz - 99_200_000L) <= 25_000L
        )
    }

    @Test
    fun `band scan handles chunked partial USB reads, clamps top frequency, and skips redundant direct sampling`() = runBlocking {
        val sampleRate = 2_400_000
        val controller = SpectrumSweepController()
        val settings = SdrSettings(
            analyzerMode = AnalyzerMode.BAND_SCAN,
            sampleRateHz = sampleRate,
            fftSize = 1024,
            directSampling = DirectSamplingMode.DISABLED,
            scanConfig = ScanConfig(
                minFreqHz = 1_760_000_000L,
                maxFreqHz = 1_766_000_000L,
                minSnrDb = 12f,
                autoSaveFairSignals = false,
                continuousLoop = false
            )
        )

        val tunedFrequencies = mutableListOf<Long>()
        val directSamplingCalls = mutableListOf<DirectSamplingMode>()

        val chunkedUsbLikeSource = object : SdrSource {
            override val sourceType = SdrSourceType.USB_OTG
            override val tunerType = TunerType.R820T
            override var isConnected = true

            override suspend fun open() = Result.success(Unit)
            override suspend fun close() { isConnected = false }
            override suspend fun setCenterFrequency(freqHz: Long) { tunedFrequencies.add(freqHz) }
            override suspend fun setSampleRate(sampleRateHz: Int) = Unit
            override suspend fun setGainMode(manual: Boolean) = Unit
            override suspend fun setGain(tenthsDb: Int) = Unit
            override suspend fun setRtlAgc(enabled: Boolean) = Unit
            override suspend fun setBiasTee(enabled: Boolean) = Unit
            override suspend fun setDirectSampling(mode: DirectSamplingMode) { directSamplingCalls.add(mode) }
            override suspend fun setPpmCorrection(ppm: Int) = Unit
            override suspend fun flushBuffer() = Unit

            override suspend fun readIqSamples(buffer: ByteArray, byteCount: Int): Int {
                // Simulate USB host returning 512-byte partial transfers instead of full 2048-byte FFT buffer
                val toWrite = byteCount.coerceAtMost(512)
                for (i in 0 until toWrite) {
                    buffer[i] = 127.toByte()
                }
                return toWrite
            }
        }

        var completedCount = 0
        controller.runStream(
            source = chunkedUsbLikeSource,
            settingsProvider = { settings },
            onFrame = {},
            onScanPassComplete = { completedCount++ },
            onError = { throw it }
        )

        assertEquals("Scan pass should complete cleanly", 1, completedCount)
        assertTrue("Expected at least 1 tuned frequency", tunedFrequencies.isNotEmpty())
        assertTrue(
            "No tuned hop should exceed 1766 MHz, got ${tunedFrequencies.maxOrNull()}",
            tunedFrequencies.all { it <= 1_766_000_000L }
        )
        assertTrue(
            "Redundant setDirectSampling(DISABLED) should not be called when already disabled above 24 MHz",
            directSamplingCalls.isEmpty()
        )
    }

    @Test
    fun `AM sub-24MHz scan enables Q_BRANCH without tuning R820T to kHz first, then restores DISABLED`() = runBlocking {
        val sampleRate = 2_400_000
        val controller = SpectrumSweepController()
        val settings = SdrSettings(
            analyzerMode = AnalyzerMode.BAND_SCAN,
            sampleRateHz = sampleRate,
            fftSize = 1024,
            directSampling = DirectSamplingMode.DISABLED,
            scanConfig = ScanConfig(
                minFreqHz = 535_000L,
                maxFreqHz = 1_705_000L,
                minSnrDb = 12f,
                autoSaveFairSignals = false,
                continuousLoop = false
            )
        )

        val events = mutableListOf<String>()
        val mockSource = object : SdrSource {
            override val sourceType = SdrSourceType.RTL_TCP
            override val tunerType = TunerType.R820T
            override var isConnected = true

            override suspend fun open() = Result.success(Unit)
            override suspend fun close() { isConnected = false }
            override suspend fun setCenterFrequency(freqHz: Long) { events.add("freq:$freqHz") }
            override suspend fun setSampleRate(sampleRateHz: Int) = Unit
            override suspend fun setGainMode(manual: Boolean) = Unit
            override suspend fun setGain(tenthsDb: Int) = Unit
            override suspend fun setRtlAgc(enabled: Boolean) = Unit
            override suspend fun setBiasTee(enabled: Boolean) = Unit
            override suspend fun setDirectSampling(mode: DirectSamplingMode) { events.add("direct:${mode.name}") }
            override suspend fun setPpmCorrection(ppm: Int) = Unit
            override suspend fun flushBuffer() = Unit

            override suspend fun readIqSamples(buffer: ByteArray, byteCount: Int): Int {
                buffer.fill(127.toByte(), 0, byteCount)
                return byteCount
            }
        }

        var completedCount = 0
        controller.runStream(
            source = mockSource,
            settingsProvider = { settings },
            onFrame = {},
            onScanPassComplete = { completedCount++ },
            onError = { throw it }
        )

        assertEquals(1, completedCount)
        assertTrue(events.size >= 3)
        assertEquals("direct:Q_BRANCH", events.first())
        assertTrue(events[1].startsWith("freq:"))
        assertEquals("direct:DISABLED", events.last())
    }

    @Test
    fun `NESDR SMArt v5 100 kHz to 26 MHz scan switches from Q_BRANCH to DISABLED at 24 MHz boundary`() = runBlocking {
        val sampleRate = 2_400_000
        val controller = SpectrumSweepController()
        val settings = SdrSettings(
            analyzerMode = AnalyzerMode.BAND_SCAN,
            sampleRateHz = sampleRate,
            fftSize = 1024,
            directSampling = DirectSamplingMode.DISABLED,
            scanConfig = ScanConfig(
                minFreqHz = 100_000L,
                maxFreqHz = 26_000_000L,
                minSnrDb = 12f,
                autoSaveFairSignals = false,
                continuousLoop = false
            )
        )

        val directTransitions = mutableListOf<Pair<Long, DirectSamplingMode>>()
        var activeDirect = DirectSamplingMode.DISABLED
        val tunedFreqs = mutableListOf<Long>()

        val mockSource = object : SdrSource {
            override val sourceType = SdrSourceType.USB_OTG
            override val tunerType = TunerType.R820T
            override var isConnected = true

            override suspend fun open() = Result.success(Unit)
            override suspend fun close() { isConnected = false }
            override suspend fun setCenterFrequency(freqHz: Long) {
                tunedFreqs.add(freqHz)
                directTransitions.add(freqHz to activeDirect)
            }
            override suspend fun setSampleRate(sampleRateHz: Int) = Unit
            override suspend fun setGainMode(manual: Boolean) = Unit
            override suspend fun setGain(tenthsDb: Int) = Unit
            override suspend fun setRtlAgc(enabled: Boolean) = Unit
            override suspend fun setBiasTee(enabled: Boolean) = Unit
            override suspend fun setDirectSampling(mode: DirectSamplingMode) { activeDirect = mode }
            override suspend fun setPpmCorrection(ppm: Int) = Unit
            override suspend fun flushBuffer() = Unit

            override suspend fun readIqSamples(buffer: ByteArray, byteCount: Int): Int {
                buffer.fill(127.toByte(), 0, byteCount)
                return byteCount
            }
        }

        var completedCount = 0
        controller.runStream(
            source = mockSource,
            settingsProvider = { settings },
            onFrame = {},
            onScanPassComplete = { completedCount++ },
            onError = { throw it }
        )

        assertEquals(1, completedCount)
        assertTrue(tunedFreqs.first() >= 100_000L)
        assertTrue(directTransitions.any { it.first < 24_000_000L && it.second == DirectSamplingMode.Q_BRANCH })
        assertTrue(directTransitions.any { it.first >= 24_000_000L && it.second == DirectSamplingMode.DISABLED })
    }

    @Test
    fun `R820T2 mux selector maps VHF, FM, Airband, UHF, and L-band preselector parameters accurately`() {
        val vhfLow = RtlSdrUsbDriver.selectR82xxFreqRange(28_000_000L)
        assertEquals(0x08, vhfLow.openD)
        assertEquals(0x02, vhfLow.rfMuxPloy)
        assertEquals(0xDF, vhfLow.tfC)

        val fm = RtlSdrUsbDriver.selectR82xxFreqRange(98_500_000L)
        assertEquals(0x00, fm.openD)
        assertEquals(0x02, fm.rfMuxPloy)
        assertEquals(0x18, fm.tfC)

        val air = RtlSdrUsbDriver.selectR82xxFreqRange(127_500_000L)
        assertEquals(0x00, air.openD)
        assertEquals(0x24, air.tfC)

        val uhf433 = RtlSdrUsbDriver.selectR82xxFreqRange(433_920_000L)
        assertEquals(0x08, uhf433.openD)
        assertEquals(0x02, uhf433.rfMuxPloy)
        assertEquals(0x10, uhf433.tfC)

        val lband1090 = RtlSdrUsbDriver.selectR82xxFreqRange(1_090_000_000L)
        assertEquals(0x00, lband1090.openD)
        assertEquals(0x40, lband1090.rfMuxPloy)
        assertEquals(0x00, lband1090.tfC)
    }

    @Test
    fun `viewmodel supports 100 kHz Q-branch floor and scan bounds for Nooelec NESDR SMArt v5`() {
        val app = ApplicationProvider.getApplicationContext<Application>()
        val vm = SdrViewModel(app)

        vm.setCenterFrequency(100_000L)
        assertEquals(100_000L, vm.uiState.value.settings.centerFreqHz)
        assertEquals(DirectSamplingMode.Q_BRANCH, vm.uiState.value.settings.directSampling)

        vm.updateScanConfig(
            minFreqHz = 100_000L,
            maxFreqHz = 1_750_000_000L,
            minSnrDb = 12f,
            autoSaveFairSignals = true,
            onlySaveStrongest = false,
            continuousLoop = false
        )
        assertEquals(100_000L, vm.uiState.value.settings.scanConfig.minFreqHz)
        assertEquals(1_750_000_000L, vm.uiState.value.settings.scanConfig.maxFreqHz)
    }

    @Test
    fun `viewmodel mode switching, tuning, zoom, and bookmarking update state cleanly`() {
        val app = ApplicationProvider.getApplicationContext<Application>()
        val vm = SdrViewModel(app)

        // Switching to wideband sweep and then setting center freq switches back to LIVE_SPAN + suggested demod
        vm.updateSweepConfig(
            startFreqHz = 88_000_000L,
            stopFreqHz = 108_000_000L,
            overlapRatio = 0.25f,
            dwellBuffers = 2,
            displayBins = 1024
        )
        assertEquals(AnalyzerMode.WIDEBAND_SWEEP, vm.uiState.value.settings.analyzerMode)

        vm.setCenterFrequency(121_500_000L)
        assertEquals(AnalyzerMode.LIVE_SPAN, vm.uiState.value.settings.analyzerMode)
        assertEquals(121_500_000L, vm.uiState.value.settings.centerFreqHz)
        assertEquals(DirectSamplingMode.DISABLED, vm.uiState.value.settings.directSampling)
        assertEquals(com.example.sdr.model.DemodMode.AM, vm.uiState.value.settings.audioConfig.demodMode)

        // Zoom & pan clamping
        vm.adjustZoom(4f)
        assertEquals(4f, vm.uiState.value.zoomFactor, 0.01f)
        vm.panByFraction(0.5f)
        assertTrue(vm.uiState.value.panFraction in 0f..0.75f)
        vm.resetZoom()
        assertEquals(1f, vm.uiState.value.zoomFactor, 0.01f)
        assertEquals(0f, vm.uiState.value.panFraction, 0.01f)

        // Bookmark create and delete
        val initialBookmarks = vm.uiState.value.bookmarks.size
        vm.bookmarkMarkerOrPeak("Test Guard Bookmark")
        assertEquals(initialBookmarks + 1, vm.uiState.value.bookmarks.size)
        val created = vm.uiState.value.bookmarks.first()
        assertEquals("Test Guard Bookmark", created.label)
        vm.deleteBookmark(created.id)
        assertEquals(initialBookmarks, vm.uiState.value.bookmarks.size)

        // USB intent without attached device parcelable is handled safely without crashing
        vm.handleUsbIntent(null)
        vm.handleUsbIntent(Intent(UsbManager.ACTION_USB_DEVICE_ATTACHED))
    }

    @Test
    fun `custom audio preset persists as null and db range and scan config stay consistent`() = runBlocking {
        val app = ApplicationProvider.getApplicationContext<Application>()
        val repo = com.example.sdr.data.SdrPreferencesRepository(app)

        val customSettings = SdrSettings(
            audioConfig = com.example.sdr.model.AudioConfig(
                audioSampleRateHz = 24_000,
                audioOutputFilterHz = 4_500f,
                deemphasisUs = 0f,
                outputPreset = null
            )
        )
        val loaded = kotlinx.coroutines.withContext(kotlinx.coroutines.Dispatchers.IO) {
            repo.saveSettings(customSettings)
            repo.settingsFlow.first()
        }
        assertEquals(24_000, loaded.audioConfig.audioSampleRateHz)
        assertEquals(null, loaded.audioConfig.outputPreset)

        val vm = SdrViewModel(app)
        vm.setAudioSampleRate(24_000)
        assertEquals(null, vm.uiState.value.settings.audioConfig.outputPreset)

        // Dynamic range floor cannot climb above -55 dBFS, preserving >=20 dB gap below -35 dBFS ceiling
        vm.setDbRange(-30f, -35f)
        assertEquals(-55f, vm.uiState.value.settings.dbMin, 0.01f)
        assertEquals(-35f, vm.uiState.value.settings.dbMax, 0.01f)

        // Enabling onlySaveStrongest keeps autoSaveFairSignals true
        vm.updateScanConfig(
            minFreqHz = 88_000_000L,
            maxFreqHz = 108_000_000L,
            minSnrDb = 12f,
            autoSaveFairSignals = false,
            onlySaveStrongest = true,
            continuousLoop = false
        )
        assertTrue(vm.uiState.value.settings.scanConfig.onlySaveStrongest)
        assertTrue(vm.uiState.value.settings.scanConfig.autoSaveFairSignals)

        // Tuning a saved signal clears scanning progress flag
        vm.tuneToSavedSignal(
            com.example.sdr.model.SavedSignalEntry(
                id = "test_sig",
                freqHz = 98_500_000L,
                peakDbFs = -30f,
                noiseFloorDbFs = -90f,
                snrDb = 60f,
                quality = SignalQuality.STRONG,
                bandLabel = "FM Broadcast",
                sourceLabel = "USB",
                firstSeenMs = 0L,
                lastSeenMs = 0L
            )
        )
        assertEquals(false, vm.uiState.value.scanProgress.isScanning)
        assertEquals(AnalyzerMode.LIVE_SPAN, vm.uiState.value.settings.analyzerMode)
    }

    @Test
    fun `USB driver bitRev8, tuner detection, 16 KB bulk cap, and device filter match registry`() {
        assertEquals(16_384, RtlSdrUsbDriver.MAX_BULK_TRANSFER_BYTES)
        assertTrue(
            "Nooelec NESDR SMArt v5 requires >= 5 ms I2C repeater settle delay",
            RtlSdrUsbDriver.I2C_REPEATER_SETTLE_MS >= 5L
        )
        assertEquals(0x69, RtlSdrUsbDriver.bitRev8(0x96))
        assertEquals(0x96, RtlSdrUsbDriver.bitRev8(0x69))
        assertEquals(0x00, RtlSdrUsbDriver.bitRev8(0x00))

        // Bit 6 (0x40) after bit-reversal corresponds to raw bit 1 (0x02) on R820T2/R860 status reg 0x02
        assertTrue(RtlSdrUsbDriver.isR82xxPllLocked(0x02))
        assertTrue(RtlSdrUsbDriver.isR82xxPllLocked(0xFF))
        assertEquals(false, RtlSdrUsbDriver.isR82xxPllLocked(0x00))
        assertEquals(false, RtlSdrUsbDriver.isR82xxPllLocked(0x40))

        // R820T/R820T2 detected from both bit-reversed (0x96) and unreversed (0x69) reads
        assertEquals(TunerType.R820T, RtlSdrUsbDriver.detectTunerType(r820tRaw = 0x96, r828dRaw = -1))
        assertEquals(TunerType.R820T, RtlSdrUsbDriver.detectTunerType(r820tRaw = 0x69, r828dRaw = -1))
        // R828D detected when R820T fails to respond
        assertEquals(TunerType.R828D, RtlSdrUsbDriver.detectTunerType(r820tRaw = -1, r828dRaw = 0x96))
        assertEquals(TunerType.R828D, RtlSdrUsbDriver.detectTunerType(r820tRaw = 0x00, r828dRaw = 0x69))
        // Fallback when neither responds
        assertEquals(TunerType.R820T, RtlSdrUsbDriver.detectTunerType(r820tRaw = -1, r828dRaw = -1))

        // Verify device_filter.xml contains Genius TVGo DVB-T03 (0x0458:0x707F -> 1112:28799)
        // and every XML entry matches RtlSdrDeviceRegistry
        val app = ApplicationProvider.getApplicationContext<Application>()
        val parser = app.resources.getXml(R.xml.device_filter)
        val xmlPairs = mutableSetOf<Pair<Int, Int>>()
        var event = parser.eventType
        while (event != org.xmlpull.v1.XmlPullParser.END_DOCUMENT) {
            if (event == org.xmlpull.v1.XmlPullParser.START_TAG && parser.name == "usb-device") {
                val vid = parser.getAttributeIntValue(null, "vendor-id", -1)
                val pid = parser.getAttributeIntValue(null, "product-id", -1)
                assertTrue("Invalid VID/PID in device_filter.xml: $vid:$pid", vid > 0 && pid > 0)
                xmlPairs.add(vid to pid)
            }
            event = parser.next()
        }
        parser.close()
        assertTrue(
            "device_filter.xml must include Genius TVGo DVB-T03 (0x0458:0x707F = 1112:28799)",
            xmlPairs.contains(0x0458 to 0x707F)
        )
        assertTrue(
            "device_filter.xml must include Nooelec/RTL2838UHIDIR (0x0BDA:0x2838)",
            xmlPairs.contains(0x0BDA to 0x2838)
        )
        for ((vid, pid) in xmlPairs) {
            assertTrue(
                "device_filter.xml entry 0x${vid.toString(16)}:0x${pid.toString(16)} missing from RtlSdrDeviceRegistry",
                com.example.sdr.driver.RtlSdrDeviceRegistry.isKnownRtlDevice(vid, pid)
            )
        }
        for (known in com.example.sdr.driver.RtlSdrDeviceRegistry.knownDevices) {
            assertTrue(
                "RtlSdrDeviceRegistry entry ${known.label} (0x${known.vendorId.toString(16)}:0x${known.productId.toString(16)}) missing from device_filter.xml",
                xmlPairs.contains(known.vendorId to known.productId)
            )
        }
    }

    @Test
    fun `stream recovers from transient zero-byte and negative I-Q reads without aborting`() = runBlocking {
        assertTrue(RtlSdrUsbDriver.BULK_TIMEOUT_MS >= 2000)
        assertTrue(RtlSdrUsbDriver.MAX_BULK_RETRIES >= 2)
        assertTrue(RtlSdrUsbDriver.MAX_ZERO_READS >= 10)

        val controller = SpectrumSweepController()
        val settings = SdrSettings(
            analyzerMode = AnalyzerMode.BAND_SCAN,
            sampleRateHz = 2_400_000,
            fftSize = 1024,
            scanConfig = ScanConfig(
                minFreqHz = 98_000_000L,
                maxFreqHz = 100_000_000L,
                minSnrDb = 12f,
                autoSaveFairSignals = false,
                continuousLoop = false
            )
        )

        var callCount = 0
        val flakySource = object : SdrSource {
            override val sourceType = SdrSourceType.USB_OTG
            override val tunerType = TunerType.R820T
            override var isConnected = true

            override suspend fun open() = Result.success(Unit)
            override suspend fun close() { isConnected = false }
            override suspend fun setCenterFrequency(freqHz: Long) = Unit
            override suspend fun setSampleRate(sampleRateHz: Int) = Unit
            override suspend fun setGainMode(manual: Boolean) = Unit
            override suspend fun setGain(tenthsDb: Int) = Unit
            override suspend fun setRtlAgc(enabled: Boolean) = Unit
            override suspend fun setBiasTee(enabled: Boolean) = Unit
            override suspend fun setDirectSampling(mode: DirectSamplingMode) = Unit
            override suspend fun setPpmCorrection(ppm: Int) = Unit
            override suspend fun flushBuffer() = Unit

            override suspend fun readIqSamples(buffer: ByteArray, byteCount: Int): Int {
                callCount++
                return when (callCount) {
                    1 -> 0   // transient ZLP
                    2 -> -1  // transient USB timeout
                    else -> {
                        val toWrite = byteCount.coerceAtMost(1024)
                        buffer.fill(127.toByte(), 0, toWrite)
                        toWrite
                    }
                }
            }
        }

        var completedCount = 0
        controller.runStream(
            source = flakySource,
            settingsProvider = { settings },
            onFrame = {},
            onScanPassComplete = { completedCount++ },
            onError = { throw it }
        )

        assertEquals("Scan should recover from transient 0 and -1 reads", 1, completedCount)
        assertTrue("Expected retry attempts after transient errors", callCount >= 4)
    }
}
