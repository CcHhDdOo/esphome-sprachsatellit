/*
 * hw_test.ino – Hardwaretest Mikrofon + Lautsprecher (Sprachassistent)
 *
 * Board : ESP32-S3 N16R8 (16 MB Flash, 8 MB OPI-PSRAM)
 * Core  : esp32 Arduino Core 3.x, Bibliothek ESP_I2S.h
 * FQBN  : esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,PartitionScheme=app3M_fat9M_16MB
 *
 * Pinbelegung
 * -----------
 * INMP441 (Mikrofon, I2S RX)
 *   SCK  -> GPIO4
 *   WS   -> GPIO5
 *   SD   -> GPIO16
 *   L/R  -> GPIO6   (OUTPUT, LOW -> linker Kanal; wird vor i2s.setPins gesetzt)
 *   VDD  -> 3V3
 *   GND  -> GND
 *
 * MAX98357A (Verstärker, I2S TX)
 *   LRC  -> GPIO9
 *   BCLK -> GPIO10
 *   DIN  -> GPIO11
 *   GAIN -> GPIO12  (INPUT, hochohmig – NICHT treiben; offen = 9 dB)
 *   SD   -> GPIO13  (OUTPUT, HIGH – Modul hat keinen Pullup an SD; offen
 *                    zieht der interne Pulldown SD auf 0 V = Verstärker aus.
 *                    3,3 V > 1,4 V -> an, linker Kanal)
 *   VIN  -> 5V   (Elko 220 µF + Keramik 500 nF direkt an VIN/GND)
 *                 ACHTUNG: Der 5V-Pin des Boards liefert erst nach Schließen der
 *                 Lötbrücke "IN-OUT" USB-Spannung (vorher nur ~2,6 V -> Verstärker
 *                 begrenzt/verzerrt ab ~20 %). Mit Brücke kein externes 5 V an
 *                 diesen Pin, solange USB steckt.
 *   Lautsprecher: 4 Ohm / 3 W
 *   GND  -> GND
 *
 * Zwei getrennte I2S-Instanzen:
 *   Mikro      : RX, 16 kHz, 32 Bit, Mono, linker Slot
 *   Verstärker : TX, 16 kHz, 16 Bit, Mono
 *
 * Ablauf (Serial 115200):
 *   1. Lautsprecher: Sinus 440 Hz, 880 Hz, 1 kHz je 1 s
 *   2. Mikrofon: 10 s, alle 200 ms RMS, Min/Max, Null-Samples, Pegelbalken
 *   3. Loopback: 3 s aufnehmen (PSRAM), danach wiedergeben
 *   Danach: t = Töne, m = Mikrofon, l = Loopback, h = Hilfe
 */

#include <Arduino.h>
#include <ESP_I2S.h>
#include <math.h>
#include <FFat.h>
#include <Preferences.h>

// --- Pins Mikrofon (INMP441) ---
constexpr int PIN_MIC_SCK = 4;
constexpr int PIN_MIC_WS  = 5;
constexpr int PIN_MIC_SD  = 16;
constexpr int PIN_MIC_LR  = 6;

// --- Pins Verstärker (MAX98357A) ---
constexpr int PIN_AMP_LRC  = 9;
constexpr int PIN_AMP_BCLK = 10;
constexpr int PIN_AMP_DIN  = 11;
constexpr int PIN_AMP_GAIN = 12;
constexpr int PIN_AMP_SD   = 13;

constexpr uint32_t SAMPLE_RATE = 16000;

// Sinus-Amplitude (16 Bit): ~30 % Vollaussteuerung = moderate Lautstärke.
// Kennlinie ('k'/'1') mit 5 V an VIN: linear bis 90 %, bei 1 kHz THD < 3 % bis 75 %
constexpr int16_t TONE_AMPLITUDE = 9000;
// Zielspitze der Loopback-Wiedergabe (16 Bit), ~50 %
constexpr float LOOP_TARGET_PEAK = 16000.0f;

constexpr uint32_t MIC_TEST_MS      = 10000;
constexpr uint32_t MIC_INTERVAL_MS  = 200;
constexpr uint32_t LOOPBACK_SECONDS = 3;
constexpr float    LOOP_HP_HZ       = 300.0f;  // Hochpass: Mini-Lautsprecher verzerrt tiefe Töne

I2SClass i2sMic;
I2SClass i2sAmp;

int16_t *loopBuf = nullptr;
int32_t *rawBuf = nullptr;   // Rohdaten der letzten Loopback-Aufnahme (für 'd')
size_t rawCount = 0;
const size_t LOOP_SAMPLES = SAMPLE_RATE * LOOPBACK_SECONDS;

// ---------------------------------------------------------------------------
// Hilfsfunktionen
// ---------------------------------------------------------------------------

// Stille ausgeben (verhindert Knacken / leert DMA-Puffer)
void playSilence(uint32_t ms) {
  static int16_t zeros[256] = {0};
  uint32_t samples = SAMPLE_RATE * ms / 1000;
  while (samples > 0) {
    uint32_t n = samples > 256 ? 256 : samples;
    i2sAmp.write((uint8_t *)zeros, n * sizeof(int16_t));
    samples -= n;
  }
}

void playTone(float freq, uint32_t ms) {
  int16_t buf[256];
  uint32_t total = SAMPLE_RATE * ms / 1000;
  uint32_t fade = SAMPLE_RATE / 100;  // 10 ms Ein-/Ausblenden gegen Knacken
  double phase = 0.0;
  const double step = 2.0 * M_PI * freq / SAMPLE_RATE;

  for (uint32_t i = 0; i < total;) {
    uint32_t n = (total - i) > 256 ? 256 : (total - i);
    for (uint32_t k = 0; k < n; k++, i++) {
      float env = 1.0f;
      if (i < fade) env = (float)i / fade;
      else if (i > total - fade) env = (float)(total - i) / fade;
      buf[k] = (int16_t)(TONE_AMPLITUDE * env * sin(phase));
      phase += step;
      if (phase > 2.0 * M_PI) phase -= 2.0 * M_PI;
    }
    i2sAmp.write((uint8_t *)buf, n * sizeof(int16_t));
  }
}

bool beginMic(i2s_slot_mode_t mode, int8_t mask) {
  i2sMic.setPins(PIN_MIC_SCK, PIN_MIC_WS, -1, PIN_MIC_SD);
  return i2sMic.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_32BIT, mode, mask);
}

// Biquad-Hochpass (RBJ, Butterworth): entfernt Atem-/Plopp-Geräusche und
// Brummen, die der kleine Lautsprecher nur als Verzerrung wiedergibt
struct HighPass {
  float b0, b1, b2, a1, a2;
  float x1 = 0, x2 = 0, y1 = 0, y2 = 0;
  explicit HighPass(float fc) {
    float w = 2.0f * M_PI * fc / SAMPLE_RATE;
    float alpha = sinf(w) / (2.0f * 0.7071f), c = cosf(w), a0 = 1.0f + alpha;
    b0 = (1.0f + c) / 2.0f / a0;
    b1 = -(1.0f + c) / a0;
    b2 = b0;
    a1 = -2.0f * c / a0;
    a2 = (1.0f - alpha) / a0;
  }
  float process(float x) {
    float y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
    x2 = x1; x1 = x; y2 = y1; y1 = y;
    return y;
  }
};

// INMP441 liefert 24 Bit linksbündig in 32 Bit -> auf 24 Bit schieben
inline int32_t micSample(int32_t raw) { return raw >> 8; }

// Erste Samples nach dem Start verwerfen (INMP441 braucht ~250 ms)
void flushMic(uint32_t ms) {
  int32_t buf[256];
  uint32_t samples = SAMPLE_RATE * ms / 1000;
  while (samples > 0) {
    uint32_t n = samples > 256 ? 256 : samples;
    i2sMic.readBytes((char *)buf, n * sizeof(int32_t));
    samples -= n;
  }
}

void printBar(float dbfs) {
  // -90 dBFS .. 0 dBFS -> 0..40 Zeichen
  int len = (int)((dbfs + 90.0f) / 90.0f * 40.0f);
  if (len < 0) len = 0;
  if (len > 40) len = 40;
  Serial.print('|');
  for (int i = 0; i < 40; i++) Serial.print(i < len ? '#' : ' ');
  Serial.print('|');
}

// ---------------------------------------------------------------------------
// Test 1: Lautsprecher
// ---------------------------------------------------------------------------
void testSpeaker() {
  Serial.println();
  Serial.println("=== TEST 1: LAUTSPRECHER ===");
  const float freqs[] = {440.0f, 880.0f, 1000.0f};
  playSilence(50);
  for (float f : freqs) {
    Serial.printf("Spiele %.0f Hz fuer 1 s ...\n", f);
    playTone(f, 1000);
    playSilence(200);
  }
  Serial.println("Toene fertig. (Waren 3 Toene steigender Hoehe zu hoeren?)");
}

// ---------------------------------------------------------------------------
// Test 2: Mikrofon
// ---------------------------------------------------------------------------
void testMic() {
  Serial.println();
  Serial.println("=== TEST 2: MIKROFON (10 s) – jetzt klatschen! ===");
  Serial.println("  t[ms]   RMS      dBFS    Min        Max       Nullen  Pegel");
  flushMic(50);

  const uint32_t blockSamples = SAMPLE_RATE * MIC_INTERVAL_MS / 1000;  // 3200
  int32_t buf[256];
  uint32_t totalSamples = 0, totalZeros = 0;
  uint32_t t0 = millis();

  for (uint32_t t = 0; t < MIC_TEST_MS; t += MIC_INTERVAL_MS) {
    double sumSq = 0.0, sum = 0.0;
    int32_t mn = INT32_MAX, mx = INT32_MIN;
    uint32_t zeros = 0, got = 0;

    while (got < blockSamples) {
      uint32_t want = blockSamples - got > 256 ? 256 : blockSamples - got;
      size_t bytes = i2sMic.readBytes((char *)buf, want * sizeof(int32_t));
      uint32_t n = bytes / sizeof(int32_t);
      if (n == 0) break;
      for (uint32_t k = 0; k < n; k++) {
        if (buf[k] == 0) zeros++;
        int32_t s = micSample(buf[k]);
        sum += s;
        sumSq += (double)s * s;
        if (s < mn) mn = s;
        if (s > mx) mx = s;
      }
      got += n;
    }

    totalSamples += got;
    totalZeros += zeros;
    if (got == 0) {
      Serial.printf("%6lu  KEINE DATEN – Verdrahtung/Pins pruefen (readBytes liefert nichts)\n",
                    millis() - t0);
      continue;
    }

    // RMS ohne DC-Anteil (INMP441 hat leichten Offset)
    double mean = sum / got;
    double var = sumSq / got - mean * mean;
    float rms = var > 0 ? sqrt(var) : 0;
    float dbfs = rms > 0 ? 20.0f * log10f(rms / 8388608.0f) : -120.0f;

    Serial.printf("%6lu  %8.0f  %6.1f  %9ld  %9ld  %5lu  ",
                  millis() - t0, rms, dbfs, (long)mn, (long)mx, zeros);
    printBar(dbfs);
    if (zeros == got) Serial.print("  KEINE DATEN – Verdrahtung/Pins pruefen");
    Serial.println();
  }

  if (totalSamples > 0 && totalZeros == totalSamples)
    Serial.println("ERGEBNIS: KEINE DATEN – Verdrahtung/Pins pruefen");
  else
    Serial.printf("ERGEBNIS: %lu Samples, davon %lu Nullen\n", totalSamples, totalZeros);
}

// ---------------------------------------------------------------------------
// Test 3: Loopback
// ---------------------------------------------------------------------------
void testLoopback() {
  Serial.println();
  Serial.println("=== TEST 3: LOOPBACK ===");
  if (!loopBuf) {
    Serial.println("FEHLER: kein PSRAM-Puffer – PSRAM aktiviert (OPI)?");
    return;
  }

  Serial.println("Aufnahme 3 s – jetzt sprechen!");
  flushMic(50);
  if (!rawBuf) {
    Serial.println("FEHLER: kein PSRAM-Rohpuffer");
    return;
  }
  int32_t buf[256];
  size_t idx = 0;
  double sum = 0;
  while (idx < LOOP_SAMPLES) {
    size_t want = LOOP_SAMPLES - idx > 256 ? 256 : LOOP_SAMPLES - idx;
    size_t n = i2sMic.readBytes((char *)buf, want * sizeof(int32_t)) / sizeof(int32_t);
    if (n == 0) break;
    for (size_t k = 0; k < n; k++) {
      rawBuf[idx++] = buf[k];
      sum += micSample(buf[k]);
    }
  }
  rawCount = idx;
  Serial.printf("Aufnahme fertig: %u Samples\n", (unsigned)idx);
  if (idx == 0) {
    Serial.println("KEINE DATEN – Verdrahtung/Pins pruefen");
    return;
  }

  // 24 Bit, DC entfernen, Hochpass; erst Spitze suchen, dann mit frischem
  // Filter erneut rechnen und normiert in 16 Bit ablegen (keine Übersteuerung)
  float dc = sum / idx;
  float peak = 0;
  HighPass hp1(LOOP_HP_HZ);
  for (size_t i = 0; i < idx; i++) {
    float y = fabsf(hp1.process(micSample(rawBuf[i]) - dc));
    if (y > peak) peak = y;
  }

  // Spitze auf LOOP_TARGET_PEAK normieren, max. 32-fach
  float gain = peak > 0 ? LOOP_TARGET_PEAK / (peak / 256.0f) : 1.0f;
  if (gain > 32.0f) gain = 32.0f;
  HighPass hp2(LOOP_HP_HZ);
  for (size_t i = 0; i < idx; i++) {
    float y = hp2.process(micSample(rawBuf[i]) - dc) / 256.0f * gain;
    loopBuf[i] = (int16_t)constrain((int32_t)y, -32768, 32767);
  }
  Serial.printf("DC=%.0f  Spitze nach Hochpass=%.1f dBFS  Wiedergabe-Verstaerkung=%.1fx\n",
                dc, peak > 0 ? 20.0f * log10f(peak / 8388608.0f) : -120.0f, gain);

  Serial.println("Wiedergabe ...");
  playSilence(50);
  i2sAmp.write((uint8_t *)loopBuf, idx * sizeof(int16_t));
  playSilence(200);
  Serial.println("Wiedergabe fertig.");
}

// ---------------------------------------------------------------------------
// Diagnose: 440 Hz in drei Lautstärken abspielen und gleichzeitig aufnehmen
// (Rohdaten danach per 'd' auslesbar, Auswertung der Obertöne am PC)
// ---------------------------------------------------------------------------
void testAcoustic() {
  Serial.println();
  Serial.println("=== DIAGNOSE: AKUSTIK (440 Hz, je 1 s bei 10/30/60 %) – bitte leise sein ===");
  if (!rawBuf) {
    Serial.println("FEHLER: kein PSRAM-Rohpuffer");
    return;
  }
  const int16_t amps[] = {3277, 9830, 19661};
  const double step = 2.0 * M_PI * 440.0 / SAMPLE_RATE;
  int16_t out[256];
  int32_t in[256];
  double phase = 0.0;
  size_t idx = 0;
  playSilence(50);
  flushMic(50);
  for (int16_t a : amps) {
    Serial.printf("  Amplitude %d ...\n", a);
    for (uint32_t i = 0; i < SAMPLE_RATE && idx < LOOP_SAMPLES; i += 256) {
      for (int k = 0; k < 256; k++) {
        out[k] = (int16_t)(a * sin(phase));
        phase += step;
        if (phase > 2.0 * M_PI) phase -= 2.0 * M_PI;
      }
      i2sAmp.write((uint8_t *)out, sizeof(out));
      size_t want = LOOP_SAMPLES - idx > 256 ? 256 : LOOP_SAMPLES - idx;
      size_t n = i2sMic.readBytes((char *)in, want * sizeof(int32_t)) / sizeof(int32_t);
      memcpy(rawBuf + idx, in, n * sizeof(int32_t));
      idx += n;
    }
  }
  playSilence(200);
  rawCount = idx;
  Serial.printf("Fertig: %u Samples aufgenommen – mit 'd' auslesen\n", (unsigned)idx);
}

// ---------------------------------------------------------------------------
// Diagnose: Kennlinie – 440 Hz in 9 Stufen (5..90 %) je 1/3 s abspielen und
// gleichzeitig aufnehmen; zeigt, ab welchem Pegel die Wiedergabe begrenzt
// ---------------------------------------------------------------------------
void testCurve(float freq) {
  Serial.println();
  Serial.printf("=== DIAGNOSE: KENNLINIE (%.0f Hz, 5..90 %%, je 1/3 s) – bitte leise sein ===\n", freq);
  if (!rawBuf) {
    Serial.println("FEHLER: kein PSRAM-Rohpuffer");
    return;
  }
  const float levels[] = {0.05f, 0.10f, 0.20f, 0.30f, 0.40f, 0.50f, 0.60f, 0.75f, 0.90f};
  const size_t perLevel = LOOP_SAMPLES / 9;  // 5333 Samples
  const double step = 2.0 * M_PI * freq / SAMPLE_RATE;
  int16_t out[256];
  int32_t in[256];
  double phase = 0.0;
  size_t idx = 0, played = 0;
  playSilence(50);
  flushMic(50);
  while (idx < LOOP_SAMPLES) {
    for (int k = 0; k < 256; k++, played++) {
      size_t lv = played / perLevel;
      float a = lv < 9 ? levels[lv] * 32767.0f : 0.0f;
      out[k] = (int16_t)(a * sin(phase));
      phase += step;
      if (phase > 2.0 * M_PI) phase -= 2.0 * M_PI;
    }
    i2sAmp.write((uint8_t *)out, sizeof(out));
    size_t want = LOOP_SAMPLES - idx > 256 ? 256 : LOOP_SAMPLES - idx;
    size_t n = i2sMic.readBytes((char *)in, want * sizeof(int32_t)) / sizeof(int32_t);
    memcpy(rawBuf + idx, in, n * sizeof(int32_t));
    idx += n;
  }
  playSilence(200);
  rawCount = idx;
  Serial.printf("Fertig: %u Samples aufgenommen – mit 'd' auslesen\n", (unsigned)idx);
}

// ---------------------------------------------------------------------------
// Diagnose: linken und rechten Slot getrennt messen (Stereo-Empfang, 1 s)
// ---------------------------------------------------------------------------
void testSlots() {
  Serial.println();
  Serial.println("=== DIAGNOSE: SLOTS (1 s, bitte sprechen) ===");
  i2sMic.end();
  if (!beginMic(I2S_SLOT_MODE_STEREO, I2S_STD_SLOT_BOTH)) {
    Serial.println("FEHLER: Stereo-begin fehlgeschlagen");
  } else {
    flushMic(300);
    int32_t buf[256];
    double sum[2] = {0, 0}, sumSq[2] = {0, 0};
    uint32_t zeros[2] = {0, 0}, lowBits[2] = {0, 0}, cnt[2] = {0, 0};
    uint32_t total = 2 * SAMPLE_RATE;
    for (uint32_t got = 0; got < total;) {
      size_t n = i2sMic.readBytes((char *)buf, sizeof(buf)) / sizeof(int32_t);
      if (n == 0) break;
      for (size_t k = 0; k < n; k++) {
        int ch = (got + k) & 1;  // 0 = links (WS low), 1 = rechts
        int32_t s = micSample(buf[k]);
        if (buf[k] == 0) zeros[ch]++;
        if (buf[k] & 0xFF) lowBits[ch]++;  // INMP441: untere 8 Bit sollten 0 sein
        sum[ch] += s;
        sumSq[ch] += (double)s * s;
        cnt[ch]++;
      }
      got += n;
    }
    for (int ch = 0; ch < 2; ch++) {
      double mean = cnt[ch] ? sum[ch] / cnt[ch] : 0;
      double var = cnt[ch] ? sumSq[ch] / cnt[ch] - mean * mean : 0;
      float rms = var > 0 ? sqrt(var) : 0;
      Serial.printf("%s: RMS=%8.0f (%6.1f dBFS)  DC=%9.0f  Nullen=%lu  untere8Bit!=0: %lu von %lu\n",
                    ch ? "RECHTS" : "LINKS ", rms,
                    rms > 0 ? 20.0f * log10f(rms / 8388608.0f) : -120.0f,
                    mean, zeros[ch], lowBits[ch], cnt[ch]);
    }
  }
  i2sMic.end();
  if (!beginMic(I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT))
    Serial.println("FEHLER: Mono-begin fehlgeschlagen");
  flushMic(300);
}

// ---------------------------------------------------------------------------
// Diagnose: Rohdaten der letzten Loopback-Aufnahme als Base64 ausgeben
// ---------------------------------------------------------------------------
void dumpRecording() {
  static const char b64[] =
      "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  if (!rawBuf || rawCount == 0) {
    Serial.println("Keine Aufnahme vorhanden – erst 'l' ausfuehren");
    return;
  }
  const uint8_t *p = (const uint8_t *)rawBuf;
  size_t len = rawCount * sizeof(int32_t);  // durch 4 teilbar, Rest 0..2 Bytes behandelt
  Serial.printf("\nDUMP_BEGIN int32le %u Samples %lu Hz\n", (unsigned)rawCount, SAMPLE_RATE);
  char line[77];
  int pos = 0;
  for (size_t i = 0; i < len; i += 3) {
    uint32_t v = (uint32_t)p[i] << 16;
    if (i + 1 < len) v |= (uint32_t)p[i + 1] << 8;
    if (i + 2 < len) v |= p[i + 2];
    line[pos++] = b64[(v >> 18) & 63];
    line[pos++] = b64[(v >> 12) & 63];
    line[pos++] = i + 1 < len ? b64[(v >> 6) & 63] : '=';
    line[pos++] = i + 2 < len ? b64[v & 63] : '=';
    if (pos == 76) {
      line[pos] = 0;
      Serial.println(line);
      pos = 0;
    }
  }
  if (pos) {
    line[pos] = 0;
    Serial.println(line);
  }
  Serial.println("DUMP_END");
}

// ---------------------------------------------------------------------------
// Akustiktest ohne PC (z. B. am USB-Netzteil):
//   'n' am PC  -> nächster Start führt den Akustiktest automatisch aus
//   Netzteil   -> Test läuft nach 5 s, Rohdaten landen im Flash (FFat)
//   zurück am PC: 'r' lädt die gespeicherte Aufnahme, 'd' gibt sie aus
// ---------------------------------------------------------------------------
const char *ACOUSTIC_FILE = "/akustik.raw";

void armAcoustic() {
  Preferences prefs;
  prefs.begin("hwtest", false);
  prefs.putBool("armed", true);
  prefs.end();
  Serial.println();
  Serial.println("Akustiktest scharf geschaltet: beim naechsten Start (z. B. am Netzteil)");
  Serial.println("laeuft er nach 5 s automatisch. Danach am PC 'r' und 'd'.");
}

bool saveRecording() {
  File f = FFat.open(ACOUSTIC_FILE, FILE_WRITE);
  if (!f) return false;
  size_t len = rawCount * sizeof(int32_t);
  bool ok = f.write((const uint8_t *)rawBuf, len) == len;
  f.close();
  return ok;
}

void loadRecording() {
  File f = FFat.open(ACOUSTIC_FILE, FILE_READ);
  if (!f || !rawBuf) {
    Serial.println("Keine gespeicherte Aufnahme gefunden");
    return;
  }
  size_t n = f.read((uint8_t *)rawBuf, LOOP_SAMPLES * sizeof(int32_t)) / sizeof(int32_t);
  f.close();
  rawCount = n;
  Serial.printf("Gespeicherte Aufnahme geladen: %u Samples – mit 'd' ausgeben\n", (unsigned)n);
}

// true, wenn der automatische Akustiktest gelaufen ist
bool runArmedAcoustic() {
  Preferences prefs;
  prefs.begin("hwtest", false);
  bool armed = prefs.getBool("armed", false);
  if (armed) prefs.putBool("armed", false);  // nur einmal ausführen
  prefs.end();
  if (!armed) return false;

  Serial.println("Automatischer Akustiktest in 5 s – bitte ruhig sein");
  delay(5000);
  testAcoustic();
  Serial.println(saveRecording() ? "Aufnahme im Flash gespeichert" : "FEHLER: Speichern fehlgeschlagen");
  playSilence(300);
  playTone(1000, 150);  // kurzer Quittungston: Test fertig
  return true;
}

void printHelp() {
  Serial.println();
  Serial.println("Befehle: t = Toene, m = Mikrofon, l = Loopback, s = Slot-Diagnose,");
  Serial.println("         a = Akustik-Diagnose, d = letzte Aufnahme roh ausgeben,");
  Serial.println("         n = Akustiktest beim naechsten Start (Netzteil), r = gespeicherte");
  Serial.println("         Aufnahme laden, k/1/2 = Kennlinie 440 Hz/1 kHz/2 kHz,");
  Serial.println("         g = Kennlinie mit 12 dB, v = Messton 10 s, h = Hilfe");
}

// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("##### Sprachassistent HW-Test (ESP32-S3) #####");

  // MAX98357A: GAIN hochohmig lassen (offen = 9 dB), SD aktiv einschalten
  pinMode(PIN_AMP_GAIN, INPUT);
  pinMode(PIN_AMP_SD, OUTPUT);
  digitalWrite(PIN_AMP_SD, HIGH);

  // INMP441: L/R auf LOW -> linker Kanal; vor setPins
  pinMode(PIN_MIC_LR, OUTPUT);
  digitalWrite(PIN_MIC_LR, LOW);

  Serial.printf("PSRAM: %u Bytes gesamt, %u frei\n", ESP.getPsramSize(), ESP.getFreePsram());
  loopBuf = (int16_t *)ps_malloc(LOOP_SAMPLES * sizeof(int16_t));
  rawBuf = (int32_t *)ps_malloc(LOOP_SAMPLES * sizeof(int32_t));
  Serial.printf("Loopback-Puffer (%u Bytes) im PSRAM: %s\n",
                (unsigned)(LOOP_SAMPLES * sizeof(int16_t)), loopBuf ? "OK" : "FEHLER");

  // Mikrofon: RX, 16 kHz, 32 Bit, Mono, links
  if (!beginMic(I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT)) {
    Serial.println("FEHLER: i2sMic.begin() fehlgeschlagen");
  } else {
    Serial.println("Mikrofon-I2S OK");
  }

  // Verstärker: TX, 16 kHz, 16 Bit, Mono (auf beide Slots; SD=HIGH -> Verstärker spielt links)
  i2sAmp.setPins(PIN_AMP_BCLK, PIN_AMP_LRC, PIN_AMP_DIN);
  if (!i2sAmp.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT,
                    I2S_SLOT_MODE_MONO, I2S_STD_SLOT_BOTH)) {
    Serial.println("FEHLER: i2sAmp.begin() fehlgeschlagen");
  } else {
    Serial.println("Verstaerker-I2S OK");
  }

  flushMic(300);  // Mikrofon einschwingen lassen

  if (!FFat.begin(true)) Serial.println("FEHLER: FFat nicht verfuegbar");
  if (runArmedAcoustic()) {
    printHelp();
    return;
  }

  testSpeaker();
  testMic();
  testLoopback();
  printHelp();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 't': case 'T': testSpeaker(); printHelp(); break;
      case 'm': case 'M': testMic(); printHelp(); break;
      case 'l': case 'L': testLoopback(); printHelp(); break;
      case 's': case 'S': testSlots(); printHelp(); break;
      case 'd': case 'D': dumpRecording(); break;
      case 'a': case 'A': testAcoustic(); printHelp(); break;
      case 'n': case 'N': armAcoustic(); break;
      case 'k': case 'K': testCurve(440.0f); printHelp(); break;
      case '1': testCurve(1000.0f); printHelp(); break;
      case 'v': case 'V':
        // Messton für Multimeter: VIN/GND am Verstärker unter Last messen
        Serial.println("\nMesston 1 kHz, 60 %, 10 s – jetzt VIN gegen GND am Verstaerker messen");
        {
          int16_t buf[256];
          double ph = 0.0, st = 2.0 * M_PI * 1000.0 / SAMPLE_RATE;
          for (uint32_t i = 0; i < SAMPLE_RATE * 10; i += 256) {
            for (int k = 0; k < 256; k++) {
              buf[k] = (int16_t)(19661 * sin(ph));
              ph += st;
              if (ph > 2.0 * M_PI) ph -= 2.0 * M_PI;
            }
            i2sAmp.write((uint8_t *)buf, sizeof(buf));
          }
          playSilence(200);
        }
        Serial.println("Messton fertig");
        printHelp();
        break;
      case '2': testCurve(2000.0f); printHelp(); break;
      case 'g': case 'G':
        // Diagnose: GAIN kurzzeitig auf GND (12 dB statt 9 dB), danach wieder hochohmig
        pinMode(PIN_AMP_GAIN, OUTPUT);
        digitalWrite(PIN_AMP_GAIN, LOW);
        Serial.println("\nGAIN(GPIO12) = GND -> 12 dB");
        testCurve(440.0f);
        pinMode(PIN_AMP_GAIN, INPUT);
        Serial.println("GAIN(GPIO12) wieder hochohmig -> 9 dB");
        printHelp();
        break;
      case 'r': case 'R': loadRecording(); break;
      case 'h': case 'H': case '?': printHelp(); break;
      default: break;
    }
  }
  delay(10);
}
