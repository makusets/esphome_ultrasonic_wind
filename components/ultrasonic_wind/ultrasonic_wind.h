#pragma once

#include "esphome/components/esp32/gpio.h"
#include "esphome/components/spi/spi.h"
#include "esphome/core/component.h"

namespace esphome {
namespace ultrasonic_wind {

class UltrasonicWind : public PollingComponent {
 public:
  void setup() override;
  void update() override;
  void loop() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  void set_spi_parent(spi::SPIComponent *parent) { spi_parent_ = parent; }
  void set_south_to_north_only(bool enabled) { south_to_north_only_ = enabled; }
  void set_measure_east_west(bool enabled) { measure_east_west_ = enabled; }
  void set_burst_pulses(uint8_t pulses) { burst_pulses_ = pulses; }
  void set_receiver_config(uint8_t gain, uint8_t bandpass, uint8_t logamp, uint8_t threshold, uint8_t zero_cross) {
    gain_ = gain;
    bandpass_ = bandpass;
    logamp_ = logamp;
    threshold_ = threshold;
    zero_cross_ = zero_cross;
  }
  void set_timing(uint32_t blanking_us, uint32_t timeout_us, uint32_t quiet_ms) {
    blanking_us_ = blanking_us;
    timeout_us_ = timeout_us;
    quiet_ms_ = quiet_ms;
  }

 protected:
  static constexpr uint8_t CHANNEL_COUNT = 4;

  struct Channel : spi::SPIDevice<spi::BIT_ORDER_MSB_FIRST, spi::CLOCK_POLARITY_LOW,
                                  spi::CLOCK_PHASE_TRAILING, spi::DATA_RATE_200KHZ> {
    esp32::ESP32InternalGPIOPin cs;
    esp32::ESP32InternalGPIOPin out3;
    UltrasonicWind *owner{nullptr};
    bool online{false};

    void write_reg(uint8_t reg, uint8_t value);
    uint8_t read_reg(uint8_t reg);
    uint16_t read_frame(uint8_t reg);
    uint16_t transfer_frame(uint16_t frame);
  };

  static void IRAM_ATTR on_zero_cross(Channel *channel);
  void probe_channel_(uint8_t index);
  void start_path_();
  void poll_charge_();
  void begin_quiet_();
  void send_burst_(Channel &tx, Channel &rx);
  void finish_path_();

  spi::SPIComponent *spi_parent_{nullptr};
  Channel channels_[CHANNEL_COUNT];
  esp32::ESP32InternalGPIOPin io2_;

  bool south_to_north_only_{false};
  bool measure_east_west_{true};
  uint8_t burst_pulses_{8};
  uint8_t gain_{2};
  uint8_t bandpass_{0x06};
  uint8_t logamp_{0x30};
  uint8_t threshold_{7};
  uint8_t zero_cross_{0};
  uint32_t blanking_us_{100};
  uint32_t timeout_us_{5000};
  uint32_t quiet_ms_{10};

  enum class State : uint8_t { IDLE, CHARGING, WAITING, QUIET };
  State state_{State::IDLE};
  uint8_t path_{0};
  int64_t charge_started_us_{0};
  uint32_t quiet_started_ms_{0};

  Channel *volatile listening_{nullptr};
  volatile uint32_t burst_started_us_{0};
  volatile uint32_t tof_us_{0};
  volatile bool captured_{false};
};

}  // namespace ultrasonic_wind
}  // namespace esphome
