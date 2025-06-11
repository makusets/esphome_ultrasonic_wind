#include "ultrasonic_wind.h"
#include "esphome/core/log.h"
#include <bitset>
#include "esp_cpu.h"

namespace esphome {
namespace ultrasonic_wind {

static const char *const TAG = "ultrasonic_wind";



void UltrasonicWindSensor::setup() {
  ESP_LOGI(TAG, "Setting up ultrasonic wind sensor...");
  this->spi_setup();
  delay(10);
  // Configure burst pin for IO2 output (used to generate 40kHz falling edges)
  this->burst_pin_->setup();
  this->burst_pin_->digital_write(true);  // Set HIGH before CMD_TRIGGER (per datasheet)
  // Set up GPIO interrupt for OUT4 (used to capture echo time)
  this->interrupt_pin_->setup();
  this->interrupt_pin_->attach_interrupt(UltrasonicWindSensor::gpio_interrupt_handler, this, gpio::INTERRUPT_RISING_EDGE);

  // Set IO_MODE = 0 on TUSS4470: external burst control via clock on IO2 (burst_pin), done using SPI comms
  write_register(0x14, 0x00, 0, 0);  // REG_DEV_CTRL_3

  // Enable echo interrupt (OUT4) output on TUSS4470 and set threshold level, done using SPI comms
  write_register(0x17, 0x10, 0, 0);  // 

  // Enable regulator
  write_register(0x16, 0x00, 0, 0);  // VDRV_HI_Z = 0, level = 0x00 → 5V
}

void IRAM_ATTR UltrasonicWindSensor::gpio_interrupt_handler(UltrasonicWindSensor *arg) {
  arg->tof_capture_cycle_ = esp_cpu_get_cycle_count(); // Capture the cycle count at the moment of the interrupt
  arg->tof_available_ = true;
}

/***************************************************************
 Main loop function to trigger the ultrasonic burst and capture the echo time
 This function is called periodically by the ESPHome framework
 The component is a sensor, so it gets called depending on update_interval set in the YAML config
****************************************************************/
void UltrasonicWindSensor::update() {


    // Set IO_MODE = 0 on TUSS4470: external burst control via clock on IO2 (burst_pin), done using SPI comms
    // Disable driver pulse fault deglith time
  write_register(0x14, 0x1C, 0, 0);  // REG_DEV_CTRL_3, disable deglth time, IO_MODE = 0
  write_register(0x13, 0x02, 0, 0);  // REG_DEV_CTRL_2, set LNA gain 0:15, 1:10, 2:20, 3:12.5
  write_register(0x10, 0x06, 0, 0);  // Bandpass filter center frequency to 00: 40 - 04: 50KHz
  write_register(0x12, 0x30, 0, 0);  // LOGAMP SLOPE 30: 3.3x 

  // Enable echo interrupt (OUT4) output on TUSS4470 and set threshold level, done using SPI comms
  write_register(0x17, 0x10, 0, 0);  // 

  // Enable charging regulator to drive transducer
  write_register(0x16, 0x40, 0, 0);  // Disable automatic charhing after burst, VDRV_HI_Z = 0, level = 0x00 → 5V
  write_register(0x1B, 0x02, 0, 0); // REG_TOF_CONFIG, charge, VDRV_TRIGGER = 1
  delay(1);   // Small delay to allow VDRV regulator to charge
  read_register(0x1B, 1, 1);
  // Check if VDRV is ready
  if (!this->vdrv_ready_) {
    ESP_LOGW(TAG, "VDRV not ready");
    //return;  // Skip triggering if not ready
  }
  
  //ESP_LOGI(TAG, "Starting clock");
  this->tof_available_ = false;
  // Put the TUSS4470 ready for burst, it will trigger when clock is received in IO2
  write_register(0x1B, 0x01, 0, 0);  // REG_TOF_CONFIG, CMD_TRIGGER = 1, VDRV_TRIGGER = 0 (disable charge)
 


  //Start the timer
  this->burst_start_cycle_= esp_cpu_get_cycle_count(); // Capture the cycle count at the moment of the burst start
  // Trigger the burst by toggling the burst pin (IO2) 1 times, each time with a 12us low and 11us high pulse
  // This generates a 40kHz signal on the burst pin (IO2) for the TUSS4470 and will start the ultrasonic burst in OUTA and OUTB
  // chosen values account for delay in the pin write operations and chosen experimentally
  for (int i = 0; i < 1; i++) {
    this->burst_pin_->digital_write(false);
    delayMicroseconds(12);
    this->burst_pin_->digital_write(true);
    delayMicroseconds(11);
  }
  // Wait for the echo to be captured
  // The interrupt handler will set tof_available_ to true when the echo is received
  for (int i = 0; i < 50; i++) {
    if (this->tof_available_) break;
    delayMicroseconds(100);
  }
  // If the echo is not received within 5ms, assume no echo was received and quit the update function
  if (!this->tof_available_) {
    ESP_LOGW(TAG, "No echo received");
    read_register(0x1B, 1, 1);
      //Reset the TUSS4470 as per datasheet
    write_register(0x1B, 0x00, 0, 0);  // REG_TOF_CONFIG, CMD_TRIGGER_OFF
    return;
  }
  // If the echo is received, start the calculations

  // Calculate the time of flight (TOF) in microseconds
  uint32_t tof_us = (this->tof_capture_cycle_ - this->burst_start_cycle_)/ (esp_cpu_get_apb_freq() / 1000000); // Convert cycles to microseconds
  ESP_LOGD(TAG, "TOF captured: %u us", tof_us);
  
  // Calculate the wind speed and direction using the TOF and the distance to the sensor
  float wind_speed = calculate_wind_speed_from_tof(tof_us);
  float wind_direction = 90.0f;  // Placeholder for wind direction calculation, currently set to 90 degrees (east)

  ESP_LOGI(TAG, "Wind speed: %.2f km/h, Wind direction: %.2f degrees", wind_speed, wind_direction);
  ESP_LOGI(TAG, "Temperature: %.2f °C, Humidity: %.2f %%", temp_sensor_ ? temp_sensor_->state : 0.0f, hum_sensor_ ? hum_sensor_->state : 0.0f);
 


  if (this->wind_speed_sensor_ != nullptr)
    this->wind_speed_sensor_->publish_state(wind_speed);
  

  if (this->wind_direction_sensor_ != nullptr)
    this->wind_direction_sensor_->publish_state(wind_direction);

  //Reset the TUSS4470 as per datasheet
  write_register(0x1B, 0x00, 0, 0);  // REG_TOF_CONFIG, CMD_TRIGGER_OFF

}



float UltrasonicWindSensor::calculate_speed_of_sound() {
  float T = (temp_sensor_ && temp_sensor_->has_state()) ? temp_sensor_->state : 20.0f;

  float RH = (hum_sensor_ && hum_sensor_->has_state()) ? hum_sensor_->state : 50.0f;
  return 331.3f + 0.606f * T + 0.0124f * RH;
}

float UltrasonicWindSensor::calculate_wind_speed_from_tof(uint32_t tof) {
  float t = tof / 1000000.0f;  // Convert microseconds to seconds
  float d = sensor_distance_mm_ / 1000.0f;
  float measured_speed = (d / t);  
  float sos = calculate_speed_of_sound();
  ESP_LOGD(TAG, "TOF: %u us, Distance: %.2f m", tof, d);
  ESP_LOGD(TAG, "Time of flight: %.6f s", t);
  ESP_LOGI(TAG, "Measured speed: %.2f m/s", measured_speed);
  ESP_LOGI(TAG, "speed of sound: %.2f m/s", sos);

  return clamp((d / t) - sos, -20.0f, 20.0f) * 3.6f;
}

//calculate the odd parity bit for a 16-bit word before sending it to the TUSS4470 through SPI
// The odd parity bit is set to 1 if the number of 1 bits in the word is even, and 0 if it is odd
static uint8_t calculate_odd_parity(uint16_t frame_without_parity) {
  uint16_t masked = frame_without_parity & ~(1 << 8);  // Mask out bit 8
  uint8_t count = 0;
  for (uint8_t i = 0; i < 16; i++) {
    count += (masked >> i) & 0x1;
  }
  return (count % 2 == 0) ? 1 : 0;  // Set parity to 1 if even (to force odd)
}

// write register to TUSS4470 using SPI
void UltrasonicWindSensor::write_register(uint8_t reg, uint8_t value, bool update_status, bool log_output) {
  // Construct 16-bit frame: [15:R/W=0][14–9:addr][8:parity][7–0:data]
  uint16_t frame = ((reg & 0x3F) << 9) | value;

  if (calculate_odd_parity(frame)) {
    frame |= (1 << 8);  // Set parity bit to ensure total odd parity
  }

  uint8_t high = frame >> 8;
  uint8_t low  = frame & 0xFF;

  this->enable();
  uint8_t resp_hi = this->transfer_byte(high);
  uint8_t resp_lo = this->transfer_byte(low);
  this->disable();

  uint16_t response = (resp_hi << 8) | resp_lo;

  // Optional update status and logs
  if (update_status) {
  this->update_status_from_response(response, log_output);
  }


}

//Read register through SPI
uint8_t UltrasonicWindSensor::read_register(uint8_t reg, bool update_status, bool log_output) {
  uint8_t cmd[2];
  cmd[0] = ((reg & 0x3F) << 2) | 0x01;  // R/W = 1
  cmd[1] = 0x00;

  uint16_t parity_frame = ((uint16_t)cmd[0] << 8) | cmd[1];
  if (calculate_odd_parity(parity_frame)) {
  cmd[0] |= (1 << 1);  // set parity bit
  }

  this->enable();
  uint8_t resp_hi = this->transfer_byte(cmd[0]);
  uint8_t resp_lo = this->transfer_byte(cmd[1]);
  this->disable();

  uint16_t response = (resp_hi << 8) | resp_lo;
  uint8_t value = response & 0xFF;

  // Optional update status and logs
  if (update_status) {
  this->update_status_from_response(response, log_output);
  }
  return value;
}
//update status from the first 7 bits of any response, either in read or write
void UltrasonicWindSensor::update_status_from_response(uint16_t response, bool log_output = true) {
  this->tuss4470_spi_error_     = (response >> 15) & 0x01;
  this->vdrv_ready_             = (response >> 14) & 0x01;
  this->pulse_num_fault_        = (response >> 13) & 0x01;
  this->driver_fault_           = (response >> 12) & 0x01;
  this->eeprom_crc_fault_       = (response >> 11) & 0x01;
  this->dev_state_              = (response >> 9)  & 0x03;

  if (!log_output) return;

  // Optional logging

  if (this->tuss4470_spi_error_)      ESP_LOGW(TAG, "TUSS4470: Previous SPI parity error detected");
  if (this->pulse_num_fault_)         ESP_LOGW(TAG, "TUSS4470: Pulse number fault (burst ended early)");
  if (this->driver_fault_)            ESP_LOGW(TAG, "TUSS4470: Driver fault detected");
  if (this->eeprom_crc_fault_)        ESP_LOGW(TAG, "TUSS4470: EEPROM CRC fault");
  if (this->vdrv_ready_)              ESP_LOGD(TAG, "TUSS4470: VDRV regulator is ready");

  switch (this->dev_state_) {
    case 0x00: ESP_LOGD(TAG, "TUSS4470: DEV_STATE = LISTEN"); break;
    case 0x01: ESP_LOGD(TAG, "TUSS4470: DEV_STATE = BURST"); break;
    case 0x02: ESP_LOGD(TAG, "TUSS4470: DEV_STATE = STANDBY"); break;
    case 0x03: ESP_LOGD(TAG, "TUSS4470: DEV_STATE = SLEEP"); break;
  }
}





}  // namespace ultrasonic_wind
}  // namespace esphome
