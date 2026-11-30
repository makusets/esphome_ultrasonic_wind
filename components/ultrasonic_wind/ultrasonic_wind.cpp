#include "ultrasonic_wind.h"

#include <cinttypes>
#include "esp_timer.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome {
namespace ultrasonic_wind {

static const char *const TAG = "ultrasonic_wind";

namespace {
struct ChannelWiring {
  const char *name;
  gpio_num_t cs;
  gpio_num_t out3;
};

constexpr ChannelWiring WIRING[] = {
    {"N", GPIO_NUM_4, GPIO_NUM_2},
    {"S", GPIO_NUM_18, GPIO_NUM_8},
    {"E", GPIO_NUM_1, GPIO_NUM_23},
    {"W", GPIO_NUM_14, GPIO_NUM_20},
};
constexpr uint8_t SOUTH_PATH = 1;
constexpr uint8_t NORTH_SOUTH_PATH_COUNT = 2;
constexpr uint8_t OPPOSITE[] = {1, 0, 3, 2};

constexpr uint8_t BPF_CONFIG = 0x10;
constexpr uint8_t LOGAMP_CONFIG = 0x12;
constexpr uint8_t DEV_CTRL_2 = 0x13;
constexpr uint8_t DEV_CTRL_3 = 0x14;
constexpr uint8_t VDRV_CTRL = 0x16;
constexpr uint8_t ECHO_INT_CONFIG = 0x17;
constexpr uint8_t ZERO_CROSS_CONFIG = 0x18;
constexpr uint8_t BURST_PULSE = 0x1A;
constexpr uint8_t TOF_CONFIG = 0x1B;
constexpr uint8_t DEV_STATUS = 0x1C;
constexpr uint8_t DEVICE_ID = 0x1D;
constexpr uint8_t REV_ID = 0x1E;
constexpr uint8_t TUSS4470_DEVICE_ID = 0xB9;
// 5 V, 10 mA; disable automatic recharge after the burst.
constexpr uint8_t VDRV_MANUAL_CHARGE = 0x40;
constexpr uint8_t VDRV_TRIGGER = 0x02;
// Allow time for the datasheet's power-up/wake transition before giving up.
constexpr int64_t VDRV_READY_TIMEOUT_US = 64000;
constexpr uint16_t PREVIOUS_FRAME_PARITY_ERROR = 0x8000;
constexpr uint16_t DEVICE_STATE_MASK = 0x0600;
constexpr uint16_t DEVICE_STATE_LISTEN = 0x0000;
constexpr uint8_t VDRV_READY = 0x08;
constexpr uint8_t CMD_TRIGGER = 0x01;
constexpr uint8_t MODE_0_CONFIG = 0x1C;
constexpr uint8_t ECHO_COMPARATOR_ENABLE = 0x10;
constexpr uint8_t ZERO_CROSS_ENABLE_AND_GATE = 0xC0;
constexpr int64_t BURST_PERIOD_US = 25;  // 40 kHz
constexpr int64_t BURST_LOW_US = 12;

void wait_until_us(int64_t deadline_us) {
  while (esp_timer_get_time() < deadline_us) {
    // Wait for the edge deadline without adding a fixed delay after the GPIO write.
  }
}

void configure_pin(esp32::ESP32InternalGPIOPin &pin, gpio_num_t number, gpio::Flags flags) {
  pin.set_pin(number);
  pin.set_flags(flags);
  pin.set_inverted(false);
  pin.set_drive_strength(GPIO_DRIVE_CAP_2);
  if (flags == gpio::FLAG_OUTPUT)
    gpio_set_level(number, 1);
  pin.setup();
}
}  // namespace

uint16_t UltrasonicWind::Channel::transfer_frame(uint16_t frame) {
  if (__builtin_parity(static_cast<unsigned>(frame)) == 0)
    frame |= 0x0100;
  uint8_t bytes[] = {static_cast<uint8_t>(frame >> 8), static_cast<uint8_t>(frame)};
  this->enable();
  this->transfer_array(bytes, sizeof(bytes));
  this->disable();
  return (uint16_t(bytes[0]) << 8) | bytes[1];
}

void UltrasonicWind::Channel::write_reg(uint8_t reg, uint8_t value) {
  this->transfer_frame((uint16_t(reg) << 9) | value);
}

uint8_t UltrasonicWind::Channel::read_reg(uint8_t reg) {
  return static_cast<uint8_t>(this->read_frame(reg));
}

uint16_t UltrasonicWind::Channel::read_frame(uint8_t reg) {
  return this->transfer_frame(0x8000 | (uint16_t(reg) << 9));
}

void UltrasonicWind::setup() {
  configure_pin(this->io2_, GPIO_NUM_0, gpio::FLAG_OUTPUT);
  // Deselect every chip before the first transaction on the shared bus.
  for (uint8_t index = 0; index < CHANNEL_COUNT; index++) {
    auto &channel = this->channels_[index];
    channel.owner = this;
    configure_pin(channel.cs, WIRING[index].cs, gpio::FLAG_OUTPUT);
    channel.cs.digital_write(true);
  }
  for (uint8_t index = 0; index < CHANNEL_COUNT; index++) {
    auto &channel = this->channels_[index];
    channel.set_spi_parent(this->spi_parent_);
    channel.set_cs_pin(&channel.cs);
    channel.spi_setup();
    this->probe_channel_(index);
    if (channel.online) {
      configure_pin(channel.out3, WIRING[index].out3, gpio::FLAG_INPUT);
      InternalGPIOPin &out3 = channel.out3;
      out3.attach_interrupt(on_zero_cross, &channel, gpio::INTERRUPT_RISING_EDGE);
    }
  }
}

void UltrasonicWind::probe_channel_(uint8_t index) {
  auto &channel = this->channels_[index];
  if (!channel.spi_is_ready()) {
    ESP_LOGE(TAG, "%s TUSS4470: failed to register SPI device", WIRING[index].name);
    return;
  }

  const uint8_t id = channel.read_reg(DEVICE_ID);
  const uint8_t revision = channel.read_reg(REV_ID);
  if (id != TUSS4470_DEVICE_ID) {
    ESP_LOGE(TAG, "%s TUSS4470 on CS GPIO%u: device ID 0x%02X, expected 0x%02X (revision=0x%02X)",
             WIRING[index].name, static_cast<unsigned>(WIRING[index].cs), id, TUSS4470_DEVICE_ID, revision);
    return;
  }
  // Verify two distinct values in a writable register. A floating MISO or
  // a stuck value cannot pass both checks. Both values retain IO_MODE = 0.
  channel.write_reg(TOF_CONFIG, 0);
  channel.write_reg(DEV_CTRL_3, 0);
  const uint8_t first = channel.read_reg(DEV_CTRL_3) & 0x1F;
  channel.write_reg(DEV_CTRL_3, MODE_0_CONFIG);
  const uint8_t second = channel.read_reg(DEV_CTRL_3) & 0x1F;
  const uint8_t status = channel.read_reg(DEV_STATUS);
  channel.online = first == 0 && second == MODE_0_CONFIG;
  if (!channel.online) {
    ESP_LOGE(TAG, "%s TUSS4470: SPI readback failed (ID=0x%02X, rev=0x%02X, status=0x%02X, readback=0x%02X/0x%02X)",
             WIRING[index].name, id, revision, status, first, second);
    return;
  }
  ESP_LOGI(TAG, "%s TUSS4470: SPI OK (ID=0x%02X, rev=0x%02X, status=0x%02X)", WIRING[index].name, id, revision,
           status);
  if ((status & 0x07) != 0)
    ESP_LOGW(TAG, "%s TUSS4470: startup fault bits 0x%02X", WIRING[index].name, status & 0x07);

  channel.write_reg(BPF_CONFIG, this->bandpass_);
  channel.write_reg(LOGAMP_CONFIG, this->logamp_);
  channel.write_reg(DEV_CTRL_2, this->gain_);
  channel.write_reg(VDRV_CTRL, VDRV_MANUAL_CHARGE);
  const uint16_t vdrv_response = channel.read_frame(VDRV_CTRL);
  if ((vdrv_response & PREVIOUS_FRAME_PARITY_ERROR) != 0 ||
      static_cast<uint8_t>(vdrv_response) != VDRV_MANUAL_CHARGE) {
    ESP_LOGE(TAG, "%s TUSS4470: VDRV_CTRL write failed (expected 0x%02X, SPI response=0x%04X)",
             WIRING[index].name, VDRV_MANUAL_CHARGE, vdrv_response);
    channel.online = false;
    return;
  }
  const uint8_t echo_config = ECHO_COMPARATOR_ENABLE | this->threshold_;
  channel.write_reg(ECHO_INT_CONFIG, echo_config);
  const uint16_t echo_response = channel.read_frame(ECHO_INT_CONFIG);
  if ((echo_response & PREVIOUS_FRAME_PARITY_ERROR) != 0 ||
      static_cast<uint8_t>(echo_response) != echo_config) {
    ESP_LOGE(TAG, "%s TUSS4470: ECHO_INT_CONFIG write failed (expected 0x%02X, SPI response=0x%04X)",
             WIRING[index].name, echo_config, echo_response);
    channel.online = false;
    return;
  }
  ESP_LOGI(TAG, "%s TUSS4470: OUT4 threshold %u mV (ECHO_INT_CONFIG=0x%02X)", WIRING[index].name,
           400U + 40U * this->threshold_, echo_config);
  channel.write_reg(ZERO_CROSS_CONFIG, ZERO_CROSS_ENABLE_AND_GATE | this->zero_cross_);
  // The MCU sets the burst length with IO2 and ends it by clearing CMD_TRIGGER.
  channel.write_reg(BURST_PULSE, 0);
}

void IRAM_ATTR UltrasonicWind::on_zero_cross(Channel *channel) {
  auto *self = channel->owner;
  if (self->listening_ != channel || self->captured_)
    return;
  const uint32_t elapsed = static_cast<uint32_t>(esp_timer_get_time()) - self->burst_started_us_;
  if (elapsed >= self->blanking_us_ && elapsed < self->timeout_us_) {
    self->tof_us_ = elapsed;
    self->captured_ = true;
  }
}

void UltrasonicWind::update() {
  if (this->state_ == State::IDLE) {
    this->path_ = this->south_to_north_only_ ? SOUTH_PATH : 0;
    this->start_path_();
  }
}

void UltrasonicWind::loop() {
  if (this->state_ == State::CHARGING) {
    this->poll_charge_();
  }
  if (this->state_ == State::WAITING && (this->captured_ ||
      static_cast<uint32_t>(esp_timer_get_time()) - this->burst_started_us_ >= this->timeout_us_)) {
    this->finish_path_();
  }
  if (this->state_ == State::QUIET && millis() - this->quiet_started_ms_ >= this->quiet_ms_) {
    const uint8_t path_count = this->measure_east_west_ ? CHANNEL_COUNT : NORTH_SOUTH_PATH_COUNT;
    if (!this->south_to_north_only_ && ++this->path_ < path_count)
      this->start_path_();
    else
      this->state_ = State::IDLE;
  }
}

void UltrasonicWind::start_path_() {
  auto &tx = this->channels_[this->path_];
  const uint8_t receiver = OPPOSITE[this->path_];
  auto &rx = this->channels_[receiver];
  const char *tx_name = WIRING[this->path_].name;
  const char *rx_name = WIRING[receiver].name;
  if (!tx.online || !rx.online) {
    ESP_LOGW(TAG, "%s->%s skipped: SPI check failed (TX %s, RX %s)", tx_name, rx_name,
             tx.online ? "OK" : "failed", rx.online ? "OK" : "failed");
    this->begin_quiet_();
    return;
  }

  // TOF_CONFIG=0x02 clears sleep, standby and burst enable, and asserts
  // VDRV_TRIGGER. Readback also reports parity errors on the preceding write.
  tx.write_reg(TOF_CONFIG, VDRV_TRIGGER);
  const uint16_t response = tx.read_frame(TOF_CONFIG);
  if ((response & PREVIOUS_FRAME_PARITY_ERROR) != 0 || static_cast<uint8_t>(response) != VDRV_TRIGGER) {
    tx.write_reg(TOF_CONFIG, 0);
    ESP_LOGW(TAG, "%s->%s skipped: charge command rejected (TOF_CONFIG expected 0x%02X, SPI response=0x%04X)",
             tx_name, rx_name, VDRV_TRIGGER, response);
    this->begin_quiet_();
    return;
  }
  this->charge_started_us_ = esp_timer_get_time();
  this->state_ = State::CHARGING;
  this->poll_charge_();
}

void UltrasonicWind::poll_charge_() {
  auto &tx = this->channels_[this->path_];
  const uint8_t receiver = OPPOSITE[this->path_];
  const uint16_t response = tx.read_frame(DEV_STATUS);
  const uint8_t status = static_cast<uint8_t>(response);
  const uint16_t device_state = response & DEVICE_STATE_MASK;
  if ((status & VDRV_READY) != 0 && device_state == DEVICE_STATE_LISTEN) {
    this->send_burst_(tx, this->channels_[receiver]);
    return;
  }
  if (esp_timer_get_time() - this->charge_started_us_ < VDRV_READY_TIMEOUT_US)
    return;

  const uint8_t tof_config = tx.read_reg(TOF_CONFIG);
  const uint8_t vdrv_control = tx.read_reg(VDRV_CTRL);
  tx.write_reg(TOF_CONFIG, 0);
  ESP_LOGW(TAG, "%s->%s skipped: charge timeout (DEV_STAT=0x%02X, DEV_STATE=%u, TOF_CONFIG=0x%02X, VDRV_CTRL=0x%02X)",
           WIRING[this->path_].name, WIRING[receiver].name, status, static_cast<unsigned>(device_state >> 9),
           tof_config, vdrv_control);
  this->begin_quiet_();
}

void UltrasonicWind::begin_quiet_() {
  this->quiet_started_ms_ = millis();
  this->state_ = State::QUIET;
}

void UltrasonicWind::send_burst_(Channel &tx, Channel &rx) {
  // This write clears the charge trigger and enables only the transmitter.
  // The receiver and the two unused chips stay untriggered. All four IO2
  // inputs see the same clock, but only the chip with CMD_TRIGGER set drives.
  tx.write_reg(TOF_CONFIG, CMD_TRIGGER);
  int64_t pulse_start_us;
  {
    InterruptLock lock;
    this->captured_ = false;
    this->listening_ = &rx;
    pulse_start_us = esp_timer_get_time();
    this->io2_.digital_write(false);
    this->burst_started_us_ = static_cast<uint32_t>(pulse_start_us);
  }
  // Schedule each edge from the first falling edge so GPIO and loop overhead
  // consume part of the period instead of lengthening every cycle.
  for (uint8_t pulse = 0; pulse < this->burst_pulses_; pulse++) {
    if (pulse != 0)
      this->io2_.digital_write(false);
    wait_until_us(pulse_start_us + BURST_LOW_US);
    this->io2_.digital_write(true);
    pulse_start_us += BURST_PERIOD_US;
    wait_until_us(pulse_start_us);
  }
  tx.write_reg(TOF_CONFIG, 0);
  this->state_ = State::WAITING;
}

void UltrasonicWind::finish_path_() {
  bool captured;
  uint32_t tof;
  {
    InterruptLock lock;
    this->listening_ = nullptr;
    captured = this->captured_;
    tof = this->tof_us_;
  }
  const char *tx = WIRING[this->path_].name;
  const char *rx = WIRING[OPPOSITE[this->path_]].name;
  if (captured)
    ESP_LOGI(TAG, "%s->%s TOF: %" PRIu32 " us", tx, rx, tof);
  else
    ESP_LOGW(TAG, "%s->%s: no OUT3 edge within %" PRIu32 " us", tx, rx, this->timeout_us_);
  this->begin_quiet_();
}

}  // namespace ultrasonic_wind
}  // namespace esphome
