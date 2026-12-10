// INMP441 Mikrofon-Test für ESP32-S3 (ESP32-Core 3.x, ESP_I2S.h)
// Gibt alle 200 ms RMS, Min/Max der Rohwerte, Anzahl Null-Samples und einen Pegelbalken aus.

#include <ESP_I2S.h>
#include <math.h>

#define I2S_SCK 4
#define I2S_WS 5
#define I2S_SD 16
#define MIC_LR 6

#define SAMPLE_RATE 16000
#define REPORT_MS 200
#define BUF_SAMPLES 256
#define BAR_WIDTH 40

I2SClass i2s;
int32_t buf[BUF_SAMPLES];

// Statistik des aktuellen 200-ms-Fensters
uint32_t nSamples = 0;
uint32_t nZero = 0;
int32_t rawMin = INT32_MAX;
int32_t rawMax = INT32_MIN;
double sum = 0;    // Summe der 24-Bit-Werte (für DC-Offset)
double sumSq = 0;  // Quadratsumme der 24-Bit-Werte
uint32_t lastReport = 0;

void resetStats() {
  nSamples = 0;
  nZero = 0;
  rawMin = INT32_MAX;
  rawMax = INT32_MIN;
  sum = 0;
  sumSq = 0;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("INMP441 Mikrofon-Test");

  // L/R auf LOW -> Mikrofon sendet im linken Kanal
  pinMode(MIC_LR, OUTPUT);
  digitalWrite(MIC_LR, LOW);

  i2s.setPins(I2S_SCK, I2S_WS, -1, I2S_SD);
  if (!i2s.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT)) {
    Serial.println("FEHLER: i2s.begin() fehlgeschlagen");
    while (true) delay(1000);
  }
  Serial.println("I2S gestartet: 16 kHz, 32 Bit, Mono, links");

  resetStats();
  lastReport = millis();
}

void report() {
  if (nSamples == 0) {
    Serial.println("KEINE DATEN – I2S liefert keine Samples");
    return;
  }
  if (nZero == nSamples) {
    Serial.printf("n=%5u  zero=%5u  KEINE DATEN – Verdrahtung/Pins prüfen\n", nSamples, nZero);
    return;
  }

  // RMS ohne DC-Anteil, auf 24-Bit-Skala (INMP441 liefert 24 Bit linksbündig)
  double mean = sum / nSamples;
  double var = sumSq / nSamples - mean * mean;
  double rms = var > 0 ? sqrt(var) : 0;
  double dbfs = rms > 0 ? 20.0 * log10(rms / 8388608.0) : -120.0;

  // Balken: -90 dBFS .. 0 dBFS auf BAR_WIDTH Zeichen
  int len = (int)((dbfs + 90.0) / 90.0 * BAR_WIDTH);
  len = constrain(len, 0, BAR_WIDTH);
  char bar[BAR_WIDTH + 1];
  for (int i = 0; i < BAR_WIDTH; i++) bar[i] = i < len ? '#' : '.';
  bar[BAR_WIDTH] = '\0';

  Serial.printf("RMS=%8.0f (%6.1f dBFS)  min=%11ld  max=%11ld  n=%5u  zero=%5u  |%s|\n",
                rms, dbfs, (long)rawMin, (long)rawMax, nSamples, nZero, bar);
}

void loop() {
  size_t bytes = i2s.readBytes((char *)buf, sizeof(buf));
  size_t count = bytes / sizeof(int32_t);

  for (size_t i = 0; i < count; i++) {
    int32_t raw = buf[i];
    if (raw == 0) nZero++;
    if (raw < rawMin) rawMin = raw;
    if (raw > rawMax) rawMax = raw;
    double s = (double)(raw >> 8);
    sum += s;
    sumSq += s * s;
  }
  nSamples += count;

  if (millis() - lastReport >= REPORT_MS) {
    report();
    resetStats();
    lastReport = millis();
  }
}
