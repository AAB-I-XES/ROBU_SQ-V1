// ESP32-S3 brain for the MuJoCo wheeled biped (hardware-in-the-loop).
//
// The PC streams simulated IMU / encoder data in; this firmware runs the balance controller and
// streams motor commands back.  No motors or sensors are wired to the ESP32 - only its USB/UART link.
//
// Arduino IDE : Board "ESP32S3 Dev Module", Tools > USB CDC On Boot = Enabled
//               (use the port labelled "USB").  If you use the "UART" port instead, leave it Disabled.
// PlatformIO  : pio run -e usb -t upload      (or -e uart)
#include <Arduino.h>
#include "protocol.h"
#include "brain.h"
#include "display.h"

static Brain brain;

static uint8_t  rxbuf[SENSOR_FRAME_LEN];
static unsigned rxn = 0;

static void handleSensor(const SensorPkt& s) {
  ActuatorPkt a{};
  const uint32_t t0 = micros();
  brain.step(s, a);
  const uint32_t us = micros() - t0;
  a.compute_us = us > 65535 ? 65535 : (uint16_t)us;

  uint8_t out[ACT_FRAME_LEN];
  out[0] = SYNC0; out[1] = SYNC1;
  memcpy(out + 2, &a, sizeof(a));
  out[2 + sizeof(a)] = crc8(out + 2, sizeof(a));
  Serial.write(out, sizeof(out));

  FaceInput f{};
  f.last_packet_ms = millis();
  f.got_packet = true;
  f.fallen = a.flags & ACT_FLAG_FALLEN;
  f.pitch = a.dbg_pitch; f.pitch_ref = a.dbg_pitch_ref;
  f.cmd_v = s.cmd_v; f.cmd_w = s.cmd_w; f.cmd_h = s.cmd_h;
  facePublish(f);
}

void setup() {
  faceBegin();
  Serial.setRxBufferSize(2048);   // must come before begin()
  Serial.begin(921600);           // baud is ignored on native USB; used if you go through the UART port
#ifdef LED_BUILTIN
  pinMode(LED_BUILTIN, OUTPUT);
#endif
}

void loop() {
  // byte-wise frame parser:  AA 55 <51 B payload> <crc8>
  while (Serial.available()) {
    const uint8_t b = (uint8_t)Serial.read();
    if (rxn == 0) { if (b == SYNC0) rxbuf[rxn++] = b; continue; }
    if (rxn == 1) { if (b == SYNC1) rxbuf[rxn++] = b; else rxn = (b == SYNC0) ? 1 : 0; continue; }
    rxbuf[rxn++] = b;
    if (rxn == SENSOR_FRAME_LEN) {
      rxn = 0;
      if (crc8(rxbuf + 2, sizeof(SensorPkt)) == rxbuf[SENSOR_FRAME_LEN - 1]) {
        SensorPkt s;
        memcpy(&s, rxbuf + 2, sizeof(s));
        handleSensor(s);
      }
    }
  }
}
