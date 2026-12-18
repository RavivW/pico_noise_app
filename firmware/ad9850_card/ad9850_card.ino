/*
  ad9850_card.ino  -  USB-serial bridge for an AD9850 DDS module (125 MHz clock)
  Boards: ESP32 / ESP32-C3 (Arduino-ESP32) or RP2040 (arduino-pico).  Serial 115200, text lines ending with \n.

  Commands (one reply line each):
    *IDN?          -> AD9850_MODULE,1.4,<mclk>
    SET <f>        -> OK <actual_Hz>      output ON at this frequency (amplitude is fixed by the hardware)
    FREQ <f>       -> OK <actual_Hz>      same as SET
                      <f> in Hz; may carry a suffix: 1k, 2.5M, 100Hz, 10kHz, 1e3, 0.1
    OFF            -> OK                  DAC power-down; module supply cut when PIN_PWR is used
    ON             -> OK                  restore the last frequency
    INIT           -> OK                  repeat RESET + enable-serial-mode and reload the last frequency (recovery)
    STATUS  or ?   -> STATUS out=ON|OFF f=<Hz> word=<n> mclk=<Hz> pwr=<0|1>
    HELP           -> command list
    MCLK <Hz>      -> OK <mclk>           if the module crystal is not 125 MHz
  Commands are case-insensitive.  Lines may end with LF, CR or CRLF.  A line without any ending is executed
  after 0.5 s of silence (Arduino Serial Monitor "No line ending").  Errors are reported as "ERR <reason>".
  Used by pico_noise_app.py (AD9850 module): it only needs *IDN?, SET and OFF, and the reply formats are unchanged.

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

#if defined(CONFIG_IDF_TARGET_ESP32S3)
// ESP32-S3 Zero: no PWR control (module supply always on).  GPIO3 is a strapping pin (read only at reset) - fine as an output.
// Arduino IDE: board "ESP32S3 Dev Module", Tools -> "USB CDC On Boot: Enabled", USB Mode "Hardware CDC and JTAG".
const int PIN_WCLK = 13, PIN_FQUD = 2, PIN_DATA = 1, PIN_RESET = 3, PIN_PWR = -1;
#elif defined(CONFIG_IDF_TARGET_ESP32C3) || defined(ARDUINO_ESP32C3_DEV)
// ESP32-C3 (e.g. ESP32-C3 Zero / Super Mini): GPIO18/19 are the USB pins and GPIO2/8/9 are strapping pins -> not used.
// Arduino IDE: Tools -> "USB CDC On Boot: Enabled" (otherwise Serial is the UART on GPIO20/21, not the USB port).
const int PIN_WCLK = 4, PIN_FQUD = 5, PIN_DATA = 6, PIN_RESET = 7, PIN_PWR = 3;
#elif defined(ARDUINO_ARCH_ESP32)
const int PIN_WCLK = 18, PIN_FQUD = 5, PIN_DATA = 23, PIN_RESET = 4, PIN_PWR = 19;
#else  // RP2040
const int PIN_WCLK = 18, PIN_FQUD = 19, PIN_DATA = 20, PIN_RESET = 21, PIN_PWR = 22;
#endif
const bool PWR_ACTIVE_HIGH = true;

// OUT_INVERT = true : each of the 4 control lines (W_CLK, FQ_UD, D7, RESET) goes through one N-FET inverter
//   (gate = GPIO through ~100 kohm pull-down at the gate, source = GND, drain = pull-up 1k..2.2k to +5 V = module input).
//   The firmware then drives the opposite level so that the module sees the correct signal.
// OUT_INVERT = false: direct connection or a non-inverting buffer (74AHCT125).
const bool OUT_INVERT = true;

// CPU frequency for ESP32 targets (saves current and digital noise next to a low-noise amplifier).
// 0 = leave the default (240 MHz on the S3).  Try 80 (or 160).  If the USB port stops answering, set it back to 0
// and re-flash (hold BOOT while pressing RESET to enter the boot loader).
const int CPU_MHZ = 80;

inline void wr(int pin, int level) {
  digitalWrite(pin, OUT_INVERT ? !level : level);
}

double MCLK = 125000000.0;
uint32_t g_word = 0;
bool g_on = false;

inline void pulse(int pin) {
  wr(pin, HIGH);
  delayMicroseconds(2);
  wr(pin, LOW);
  delayMicroseconds(2);
}

void sendWord(uint32_t w, bool powerDown) {
  for (int i = 0; i < 32; i++) {
    wr(PIN_DATA, (w >> i) & 1);
    pulse(PIN_WCLK);
  }
  uint8_t c = powerDown ? 0x04 : 0x00;  // control bits, phase = 0
  for (int i = 0; i < 8; i++) {
    wr(PIN_DATA, (c >> i) & 1);
    pulse(PIN_WCLK);
  }
  pulse(PIN_FQUD);
}

void enterSerialMode() {
  wr(PIN_WCLK, LOW);
  wr(PIN_FQUD, LOW);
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
  wr(PIN_WCLK, LOW);
  wr(PIN_FQUD, LOW);
  wr(PIN_DATA, LOW);
  wr(PIN_RESET, LOW);
}

void powerModule(bool on) {
  if (PIN_PWR < 0) return;
  digitalWrite(PIN_PWR, (on == PWR_ACTIVE_HIGH) ? HIGH : LOW);
}

// REINIT_EVERY_SET = true: every SET/ON repeats RESET + "enable serial mode" before loading the word, so a module
// that was disturbed (loose wire, ESD, touching the board) is back in serial mode with the next command.
const bool REINIT_EVERY_SET = true;

void outputOn() {
  if (!g_on) {
    powerModule(true);
    delay(150);  // supply and oscillator start-up
    enterSerialMode();
  } else if (REINIT_EVERY_SET) {
    enterSerialMode();
  }
  sendWord(g_word, false);
  g_on = true;
}

void outputOff() {
  // DAC power-down.  Done even if g_on is false (a disturbed module is then forced into a known state).
  // With a switched supply the module is only addressed while it is powered.
  if (PIN_PWR < 0 || g_on) {
    enterSerialMode();
    sendWord(g_word, true);
  }
  pinsLow();
  powerModule(false);
  g_on = false;
}

// Power-up state: the AD9850 has undefined registers until it gets RESET -> without this it can run at a random
// frequency (e.g. a spurious sine at tens of MHz) with the DAC on.  Reset it, load 0 Hz and power the DAC down.
void initModule() {
  pinsLow();
  powerModule(true);
  delay(150);                // supply and 125 MHz oscillator start-up
  enterSerialMode();
  sendWord(0, true);
  pinsLow();
  powerModule(false);
  g_on = false;
}

// Parse "1k", "2.5M", "100", "1e3", "10kHz" ... into Hz.  Returns false on garbage.
bool parseFreq(String s, double &out) {
  s.trim();
  s.toUpperCase();
  if (s.endsWith("HZ")) s.remove(s.length() - 2);
  s.trim();
  if (s.length() == 0) return false;
  double mult = 1.0;
  char last = s.charAt(s.length() - 1);
  if (last == 'K') { mult = 1e3; s.remove(s.length() - 1); }
  else if (last == 'M') { mult = 1e6; s.remove(s.length() - 1); }
  s.trim();
  if (s.length() == 0) return false;
  bool digit = false;
  for (unsigned i = 0; i < s.length(); i++) {
    char c = s.charAt(i);
    if (c >= '0' && c <= '9') digit = true;
    else if (c != '.' && c != '+' && c != '-' && c != 'E') return false;
  }
  if (!digit) return false;
  out = s.toDouble() * mult;
  return true;
}

void printStatus() {
  Serial.print("STATUS out=");
  Serial.print(g_on ? "ON" : "OFF");
  Serial.print(" f=");
  Serial.print(actualFreq(), 6);
  Serial.print(" word=");
  Serial.print((unsigned long)g_word);
  Serial.print(" mclk=");
  Serial.print((long)MCLK);
  Serial.print(" pwr=");
  Serial.println(g_on ? 1 : 0);
}

void printHelp() {
  Serial.println("AD9850 module commands (case-insensitive):");
  Serial.println("  SET <f> | FREQ <f>  output on at f Hz (1k, 2.5M, 100Hz, 1e3 allowed)");
  Serial.println("  OFF | ON            output off (power-down) / restore last frequency");
  Serial.println("  INIT                repeat the serial-mode start-up and reload the frequency");
  Serial.println("  STATUS | ?          state");
  Serial.println("  MCLK <Hz>           module crystal frequency (default 125000000)");
  Serial.println("  *IDN?               identification");
}

void handleLine(String line) {
  line.trim();
  if (line.length() == 0) return;
  int sp = line.indexOf(' ');
  String cmd = (sp < 0) ? line : line.substring(0, sp);
  String arg = (sp < 0) ? String("") : line.substring(sp + 1);
  cmd.toUpperCase();
  arg.trim();
  if (cmd == "*IDN?") {
    Serial.print("AD9850_MODULE,1.4,");
    Serial.println((long)MCLK);
  } else if (cmd == "SET" || cmd == "FREQ") {
    double f;
    if (!parseFreq(arg, f)) { Serial.println("ERR bad frequency"); return; }
    if (f <= 0 || f > 0.4 * MCLK) { Serial.println("ERR range (0 < f <= 0.4*MCLK)"); return; }
    setFreq(f);
    outputOn();
    Serial.print("OK ");
    Serial.println(actualFreq(), 9);
  } else if (cmd == "OFF") {
    outputOff();
    Serial.println("OK");
  } else if (cmd == "ON") {
    if (g_word == 0) { Serial.println("ERR no frequency set"); return; }
    outputOn();
    Serial.println("OK");
  } else if (cmd == "INIT") {
    if (g_word == 0) { Serial.println("ERR no frequency set"); return; }
    g_on = false;                 // forces the full start-up sequence
    outputOn();
    Serial.println("OK");
  } else if (cmd == "STATUS" || cmd == "?") {
    printStatus();
  } else if (cmd == "HELP" || cmd == "H") {
    printHelp();
  } else if (cmd == "MCLK") {
    double m = arg.toDouble();
    if (m < 1e6 || m > 130e6) { Serial.println("ERR mclk"); return; }
    MCLK = m;
    if (g_on) sendWord(g_word, false);
    Serial.print("OK ");
    Serial.println((long)MCLK);
  } else {
    Serial.println("ERR unknown command (HELP)");
  }
}

void setup() {
#if defined(ARDUINO_ARCH_ESP32)
  if (CPU_MHZ > 0) setCpuFrequencyMhz(CPU_MHZ);
#endif
  Serial.begin(115200);
  pinMode(PIN_WCLK, OUTPUT);
  pinMode(PIN_FQUD, OUTPUT);
  pinMode(PIN_DATA, OUTPUT);
  pinMode(PIN_RESET, OUTPUT);
  if (PIN_PWR >= 0) pinMode(PIN_PWR, OUTPUT);
  initModule();
}

void loop() {
  static String buf;
  static unsigned long lastRx = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    lastRx = millis();
    if (c == '\n' || c == '\r') {
      handleLine(buf);
      buf = "";
    } else if (buf.length() < 80) {
      buf += c;
    }
  }
  // "No line ending" in a serial monitor: run the pending text after 0.5 s of silence
  if (buf.length() > 0 && millis() - lastRx > 500) {
    handleLine(buf);
    buf = "";
  }
}
