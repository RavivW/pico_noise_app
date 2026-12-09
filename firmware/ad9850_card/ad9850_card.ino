/*
  ad9850_card.ino  -  USB-serial bridge for an AD9850 DDS module (125 MHz clock)
  Boards: ESP32 / ESP32-C3 (Arduino-ESP32) or RP2040 (arduino-pico).  Serial 115200, text lines ending with \n.

  Commands (one reply line each):
    *IDN?          -> AD9850_MODULE,1.0,<mclk>
    SET <Hz>       -> OK <actual_Hz>      output ON at this frequency (amplitude is fixed by the hardware)
    FREQ <Hz>      -> OK <actual_Hz>      same as SET
    OFF            -> OK                  DAC power-down; module supply cut when PIN_PWR is used
    ON             -> OK                  restore the last frequency
    MCLK <Hz>      -> OK <mclk>           if the module crystal is not 125 MHz

  Serial load of the AD9850 (40 bits, LSB first): 32-bit tuning word, then one byte
  (bits 0-1 = 0, bit 2 = power-down, bits 3-7 = phase), then a pulse on FQ_UD.
  The module must be strapped for SERIAL load (check the datasheet / module sheet; D7 = data input).
  Actual frequency = word * MCLK / 2^32  (resolution about 0.029 Hz at 125 MHz).

  PIN_PWR (optional, -1 = not used): drives a high-side load switch (e.g. P-MOSFET or load-switch IC) on the module's
  supply.  The 125 MHz oscillator keeps running even in power-down, so for NOISE MEASUREMENTS cut the supply (OFF)
  and keep the box shielded / physically disconnected from the amplifier input.
  While the supply is cut the control pins are driven LOW so that the module is not back-powered through them.
  Adjust the pin numbers to your wiring.
*/

#if defined(CONFIG_IDF_TARGET_ESP32C3) || defined(ARDUINO_ESP32C3_DEV)
// ESP32-C3 (e.g. ESP32-C3 Zero / Super Mini): GPIO18/19 are the USB pins and GPIO2/8/9 are strapping pins -> not used.
// Arduino IDE: Tools -> "USB CDC On Boot: Enabled" (otherwise Serial is the UART on GPIO20/21, not the USB port).
const int PIN_WCLK = 4, PIN_FQUD = 5, PIN_DATA = 6, PIN_RESET = 7, PIN_PWR = 3;
#elif defined(ARDUINO_ARCH_ESP32)
const int PIN_WCLK = 18, PIN_FQUD = 5, PIN_DATA = 23, PIN_RESET = 4, PIN_PWR = 19;
#else  // RP2040
const int PIN_WCLK = 18, PIN_FQUD = 19, PIN_DATA = 20, PIN_RESET = 21, PIN_PWR = 22;
#endif
const bool PWR_ACTIVE_HIGH = true;

double MCLK = 125000000.0;
uint32_t g_word = 0;
bool g_on = false;

inline void pulse(int pin) {
  digitalWrite(pin, HIGH);
  delayMicroseconds(2);
  digitalWrite(pin, LOW);
  delayMicroseconds(2);
}

void sendWord(uint32_t w, bool powerDown) {
  for (int i = 0; i < 32; i++) {
    digitalWrite(PIN_DATA, (w >> i) & 1);
    pulse(PIN_WCLK);
  }
  uint8_t c = powerDown ? 0x04 : 0x00;  // control bits, phase = 0
  for (int i = 0; i < 8; i++) {
    digitalWrite(PIN_DATA, (c >> i) & 1);
    pulse(PIN_WCLK);
  }
  pulse(PIN_FQUD);
}

void enterSerialMode() {
  digitalWrite(PIN_WCLK, LOW);
  digitalWrite(PIN_FQUD, LOW);
  pulse(PIN_RESET);
  pulse(PIN_WCLK);
  pulse(PIN_FQUD);
}

double actualFreq() { return (double)g_word * MCLK / 4294967296.0; }  // 2^32

void setFreq(double f) {
  if (f < 0) f = 0;
  double w = f * 4294967296.0 / MCLK + 0.5;
  if (w > 2147483647.0) w = 2147483647.0;  // below MCLK/2
  g_word = (uint32_t)w;
}

void pinsLow() {
  digitalWrite(PIN_WCLK, LOW);
  digitalWrite(PIN_FQUD, LOW);
  digitalWrite(PIN_DATA, LOW);
  digitalWrite(PIN_RESET, LOW);
}

void powerModule(bool on) {
  if (PIN_PWR < 0) return;
  digitalWrite(PIN_PWR, (on == PWR_ACTIVE_HIGH) ? HIGH : LOW);
}

void outputOn() {
  if (!g_on) {
    powerModule(true);
    delay(150);  // supply and oscillator start-up
    enterSerialMode();
  }
  sendWord(g_word, false);
  g_on = true;
}

void outputOff() {
  if (g_on) sendWord(g_word, true);  // DAC power-down first
  pinsLow();
  powerModule(false);
  g_on = false;
}

void handleLine(String line) {
  line.trim();
  if (line.length() == 0) return;
  if (line == "*IDN?") {
    Serial.print("AD9850_MODULE,1.0,");
    Serial.println((long)MCLK);
  } else if (line.startsWith("SET ") || line.startsWith("FREQ ")) {
    int sp = line.indexOf(' ');
    setFreq(line.substring(sp + 1).toDouble());
    outputOn();
    Serial.print("OK ");
    Serial.println(actualFreq(), 9);
  } else if (line == "OFF") {
    outputOff();
    Serial.println("OK");
  } else if (line == "ON") {
    outputOn();
    Serial.println("OK");
  } else if (line.startsWith("MCLK ")) {
    double m = line.substring(5).toDouble();
    if (m < 1e6 || m > 130e6) { Serial.println("ERR mclk"); return; }
    MCLK = m;
    Serial.print("OK ");
    Serial.println((long)MCLK);
  } else {
    Serial.println("ERR unknown command");
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_WCLK, OUTPUT);
  pinMode(PIN_FQUD, OUTPUT);
  pinMode(PIN_DATA, OUTPUT);
  pinMode(PIN_RESET, OUTPUT);
  if (PIN_PWR >= 0) pinMode(PIN_PWR, OUTPUT);
  outputOff();
}

void loop() {
  static String buf;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      handleLine(buf);
      buf = "";
    } else if (c != '\r') {
      if (buf.length() < 80) buf += c;
    }
  }
}
