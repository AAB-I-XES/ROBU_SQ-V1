// CubeMars AK-style motor in classic MIT CAN mode, and the CAN bus that feeds them.
#pragma once
#include <Arduino.h>
#include "driver/twai.h"
#include "config.h"
#include "hal.h"

class MitMotor : public IMotor {
 public:
  explicit MitMotor(const Motor& cfg) : cfg_(cfg) {}
  uint8_t id() const { return cfg_.id; }

  void enable() override {
    const uint8_t d[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
    send(d);
  }
  void command(float q, float kp, float kd, float tau) override {
#if !ENABLE_TORQUE
    q = 0; kp = kd = tau = 0;
#endif
    const uint32_t p = toUint(cfg_.sign * q + cfg_.zero, -P_MAX, P_MAX, 16), v = toUint(0, -V_MAX_M, V_MAX_M, 12),
                   k = toUint(kp, 0, KP_MAX, 12), dd = toUint(kd, 0, KD_MAX, 12),
                   t = toUint(cfg_.sign * tau, -T_MAX, T_MAX, 12);
    const uint8_t d[8] = {uint8_t(p >> 8), uint8_t(p), uint8_t(v >> 4), uint8_t(((v & 15) << 4) | (k >> 8)),
                          uint8_t(k), uint8_t(dd >> 4), uint8_t(((dd & 15) << 4) | (t >> 8)), uint8_t(t)};
    send(d);
  }
  void onReply(const uint8_t* d) {
    const uint32_t p = (d[1] << 8) | d[2], v = (d[3] << 4) | (d[4] >> 4), t = ((d[4] & 15) << 8) | d[5];
    state_.pos = cfg_.sign * (toFloat(p, -P_MAX, P_MAX, 16) - cfg_.zero);
    state_.vel = cfg_.sign * toFloat(v, -V_MAX_M, V_MAX_M, 12);
    state_.tau = cfg_.sign * toFloat(t, -T_MAX, T_MAX, 12);
    state_.seen = millis();
    state_.ok = true;
  }
  const MotorState& state() const override { return state_; }

 private:
  static uint32_t toUint(float x, float lo, float hi, int bits) {
    x = x < lo ? lo : (x > hi ? hi : x);
    return (uint32_t)((x - lo) * ((1u << bits) - 1) / (hi - lo));
  }
  static float toFloat(uint32_t v, float lo, float hi, int bits) { return lo + v * (hi - lo) / ((1u << bits) - 1); }
  void send(const uint8_t* d) const {
    twai_message_t m = {};
    m.identifier = cfg_.id; m.data_length_code = 8;
    memcpy(m.data, d, 8);
    twai_transmit(&m, pdMS_TO_TICKS(1));
  }
  const Motor cfg_;
  MotorState state_;
};

class CanBus {
 public:
  bool begin() {
    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, TWAI_MODE_NORMAL);
    g.rx_queue_len = 32; g.tx_queue_len = 16;
    twai_timing_config_t t = TWAI_TIMING_CONFIG_1MBITS();
    twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    return twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK;
  }
  void poll(MitMotor* motors, int count) {
    twai_message_t m;
    while (twai_receive(&m, 0) == ESP_OK) {
      if (m.data_length_code < 6) continue;
      for (int i = 0; i < count; i++)
        if (m.data[0] == motors[i].id()) motors[i].onReply(m.data);
    }
  }
};
