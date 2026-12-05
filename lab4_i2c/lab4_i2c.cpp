#include <ti/devices/msp432p4xx/driverlib/driverlib.h>

#include <cstdint>
#include <cstdio>

#include "../hal/accelerometer.hpp"
#include "../hal/i2c.hpp"

// Routes std::printf output to the CCS Console over JTAG semihosting.
// Requires the debugger to stay connected and running - output is lost if
// you disconnect or power-cycle the board instead of debugging it live.
extern "C" void initialise_monitor_handles(void);

constexpr std::uint32_t milliseconds_per_second = 1'000;

void delay_milliseconds(std::uint32_t p_milliseconds)
{
  const std::uint32_t timer_count =
    (MAP_CS_getMCLK() / milliseconds_per_second) * p_milliseconds;

  MAP_Timer32_initModule(TIMER32_0_BASE,
                         TIMER32_PRESCALER_1,
                         TIMER32_32BIT,
                         TIMER32_PERIODIC_MODE);
  MAP_Timer32_setCount(TIMER32_0_BASE, timer_count);
  MAP_Timer32_startTimer(TIMER32_0_BASE, true);

  while (MAP_Timer32_getValue(TIMER32_0_BASE) != 0U) {
  }
}

/** Simple blocking I2C master using eUSCI_B0 on P1.6/P1.7. */
class msp432_I2C : public lab4::i2c
{
public:
  static constexpr std::uint32_t module = EUSCI_B0_BASE;
  static constexpr std::uint32_t smclk_hz = 3'000'000;
  static constexpr std::uint32_t timeout = 1'000'000;

  msp432_I2C(){
    settings s;
    driver_configure(s);
  }

private:
  bool driver_configure(settings const& p_settings) override
  {
    // P1.6 = SDA, P1.7 = SCL. External pull-up resistors are required.
    MAP_GPIO_setAsPeripheralModuleFunctionInputPin(
      GPIO_PORT_P1, GPIO_PIN6 | GPIO_PIN7, GPIO_PRIMARY_MODULE_FUNCTION);

    eUSCI_I2C_MasterConfig const config = {
      EUSCI_B_I2C_CLOCKSOURCE_SMCLK,     smclk_hz,
      p_settings.clock_rate, 0,
      EUSCI_B_I2C_NO_AUTO_STOP,
    };

    MAP_I2C_initMaster(module, &config);
    MAP_I2C_enableModule(module);
    return true;
  }

  bool driver_transaction(std::uint8_t p_address,
                          std::span<std::uint8_t const> p_data_out,
                          std::span<std::uint8_t> p_data_in) override
  {
    if (p_address > 0x7FU || (p_data_out.empty() && p_data_in.empty())) {
      return false;
    }

    if (!wait_for_bus_idle()) {
      return false;
    }

    MAP_I2C_setSlaveAddress(module, p_address);

    // Write phase
    if (!p_data_out.empty()) {
      if (!write_start(p_data_out[0])) {
        abort_transaction();
        return false;
      }

      for (std::size_t i = 1U; i < p_data_out.size(); ++i) {
        bool const last_byte = (i + 1U == p_data_out.size());

        if (p_data_in.empty() && last_byte) {
          if (!write_last(p_data_out[i])) {
            abort_transaction();
            return false;
          }
        } else {
          if (!write_ack(p_data_out[i])) {
            abort_transaction();
            return false;
          }
        }
      }

      if (p_data_in.empty() && p_data_out.size() == 1U) {
        if (!write_stop()) {
          abort_transaction();
          return false;
        }
      }
    }
    if (p_data_in.empty()) {
      return wait_for_bus_idle();
    }

    // Read phase
    read_start();

    for (std::size_t i = 0U; i + 1U < p_data_in.size(); ++i) {
      if (!read_ack(p_data_in[i])) {
        abort_transaction();
        return false;
      }
    }

    if (!read_nack(p_data_in.back())) {
      abort_transaction();
      return false;
    }

    // for (std::size_t i = 0U; i < p_data_in.size(); ++i) {
    //   std::printf("%02X ", p_data_in[i]);
    // }
    // std::printf("\n");

    return true;
  }

  bool write_start(std::uint8_t data)
  {
    MAP_I2C_setMode(module, EUSCI_B_I2C_TRANSMIT_MODE);

    return MAP_I2C_masterSendMultiByteStartWithTimeout(module, data, timeout);
  }

  bool write_ack(std::uint8_t data)
  {
    // Sends one byte and waits for the slave ACK.
    return MAP_I2C_masterSendMultiByteNextWithTimeout(module, data, timeout);
  }

  bool write_last(std::uint8_t data)
  {
    // Sends the final byte and generates STOP.
    return MAP_I2C_masterSendMultiByteFinishWithTimeout(module, data, timeout);
  }

  bool write_stop()
  {
    return MAP_I2C_masterSendMultiByteStopWithTimeout(module, timeout);
  }

  void read_start()
  {
    MAP_I2C_setMode(module, EUSCI_B_I2C_RECEIVE_MODE);

    // Generates START or repeated START.
    MAP_I2C_masterReceiveStart(module);
  }

  bool read_ack(std::uint8_t& data)
  {
    if (!wait_for_flag(EUSCI_B_I2C_RECEIVE_INTERRUPT0)) {
      return false;
    }

    data = MAP_I2C_masterReceiveMultiByteNext(module);
    return true;
  }

  bool read_nack(std::uint8_t& data)
  {
    if (!MAP_I2C_masterReceiveMultiByteFinishWithTimeout(
          module, &data, timeout)) {
      return false;
    }

    return wait_for_bus_idle();
  }

  bool wait_for_flag(std::uint_fast16_t flag) const
  {
    for (std::uint32_t count = 0; count < timeout; ++count) {
      if (MAP_I2C_getInterruptStatus(module, EUSCI_B_I2C_NAK_INTERRUPT)) {
        return false;
      }
      if (MAP_I2C_getInterruptStatus(module, flag) != 0) {
        return true;
      }
    }
    return false;
  }

  bool wait_for_bus_idle() const
  {
    for (std::uint32_t count = 0; count < timeout; ++count) {
      if (!MAP_I2C_isBusBusy(module)) {
        return true;
      }
    }
    return false;
  }

  bool abort_transaction()
  {
    MAP_I2C_masterReceiveMultiByteStop(module);

    MAP_I2C_clearInterruptFlag(module, EUSCI_B_I2C_NAK_INTERRUPT);

    return wait_for_bus_idle();
  }
};

/** BMI160 accelerometer driver using the lab4 I2C interface. */
class bmi160 : public lab4::accelerometer
{
public:
  static constexpr std::uint8_t default_address = 0x68;

  explicit bmi160(lab4::i2c* p_i2c, std::uint8_t p_address = default_address)
    : m_i2c(p_i2c)
    , m_address(p_address)
  {
    if (!configure()) {
      std::printf(
        "BMI160 not detected. Check SDA/SCL, CS, SA0, power, and pull-ups.\n");
      while (true) {
      }
    }
  }

  /**
   * @brief Verify the device and put its accelerometer into normal mode.
   */
  bool configure()
  {
    std::uint8_t chip_id = 0;
    if (!read_register(0x00, &chip_id, 1)) {
      std::printf("cant read id  ");
      return false;
    } else if (chip_id != 0xD1) {
      std::printf("id mismatch %u  ", chip_id);
      return false;
    }

    // 100 Hz output data rate, normal bandwidth, +/-2 g range.
    std::uint8_t const accelerometer_config[] = { 0x40, 0x28 };
    std::uint8_t const accelerometer_range[] = { 0x41, 0x03 };
    if (!write_register(accelerometer_config, sizeof(accelerometer_config)) ||
        !write_register(accelerometer_range, sizeof(accelerometer_range))) {
      return false;
    }

    // The BMI160 starts with the accelerometer suspended.  0x11 requests
    // accelerometer normal mode.
    std::uint8_t const normal_mode[] = { 0x7E, 0x11 };
    if (!write_register(normal_mode, sizeof(normal_mode))) {
      return false;
    }

    // The datasheet specifies a few milliseconds for the accelerometer to
    // reach normal mode after the command is written.
    delay_milliseconds(5);
    return true;
  }

  bool last_read_ok() const
  {
    return m_last_read_ok;
  }

private:
  read_t driver_read() override
  {
    std::uint8_t data[6] = {};
    if (!read_register(0x12, data, sizeof(data))) {
      m_last_read_ok = false;
      return {};
    }

    m_last_read_ok = true;

    auto const x = to_signed(data[0], data[1]);
    auto const y = to_signed(data[2], data[3]);
    auto const z = to_signed(data[4], data[5]);

    // With ACC_RANGE = 0x03, +/-2 g maps to +/-32768 counts.
    constexpr float g_per_count = 2.0F / 32768.0F;
    return {
      static_cast<float>(x) * g_per_count,
      static_cast<float>(y) * g_per_count,
      static_cast<float>(z) * g_per_count,
    };
  }

  bool write_register(std::uint8_t const* p_data, std::size_t p_size)
  {
    return m_i2c != nullptr &&
           m_i2c->transaction(
             m_address, std::span<std::uint8_t const>(p_data, p_size), {});
  }

  bool read_register(std::uint8_t p_register,
                     std::uint8_t* p_data,
                     std::size_t p_size)
  {
    return m_i2c != nullptr &&
           m_i2c->transaction(m_address,
                              std::span<std::uint8_t const>(&p_register, 1),
                              std::span<std::uint8_t>(p_data, p_size));
  }

  static std::int16_t to_signed(std::uint8_t p_low, std::uint8_t p_high)
  {
    auto const value = static_cast<std::uint16_t>(p_low) |
                       (static_cast<std::uint16_t>(p_high) << 8);
    return static_cast<std::int16_t>(value);
  }

  lab4::i2c* m_i2c = nullptr;
  std::uint8_t m_address = default_address;
  bool m_last_read_ok = false;
};

#include <cmath>

struct pitch_roll
{
    float pitch_degrees;
    float roll_degrees;
};

pitch_roll calculate_pitch_roll(
    float accel_x,
    float accel_y,
    float accel_z)
{
    constexpr float radians_to_degrees =
        180.0F / 3.14159265358979323846F;

    pitch_roll result{};

    result.pitch_degrees =
        std::atan2(
            -accel_x,
            std::sqrt(
                accel_y * accel_y +
                accel_z * accel_z)) *
        radians_to_degrees;

    result.roll_degrees =
        std::atan2(
            accel_y,
            std::sqrt(
                accel_x * accel_x +
                accel_z * accel_z)) *
        radians_to_degrees;

    return result;
}

int main()
{
  // Stop the watchdog timer. Without this, the device resets a few seconds
  // after boot. DriverLib is allowed for this lab's I2C driver, but this
  // call is unrelated boilerplate that applies regardless.
  MAP_WDT_A_holdTimer();

  initialise_monitor_handles();
  std::printf("Starting BMI160 test\n");

  msp432_I2C i2c;

  // SA0/SAO is grounded on the sensor, so use the 0x68 address.
  bmi160 imu(&i2c, 0x68);
  std::printf("BMI160 found at I2C address 0x68\n");

  std::printf("BMI160 ready - rotate the sensor to see X/Y/Z change\n");

  while (true) {
    auto const acceleration = imu.read();
    if (!imu.last_read_ok()) {
      std::printf("ACCEL READ ERROR\n");
      continue;
    }

    auto const x_mg = static_cast<long>(acceleration.x * 1000.0F);
    auto const y_mg = static_cast<long>(acceleration.y * 1000.0F);
    auto const z_mg = static_cast<long>(acceleration.z * 1000.0F);

    auto const attitude = calculate_pitch_roll(x_mg, y_mg, z_mg);
    auto const pitch_milli = static_cast<long>(attitude.pitch_degrees * 1000.0F);

    auto const roll_milli = static_cast<long>(attitude.roll_degrees * 1000.0F);

    auto const pitch_abs = pitch_milli < 0 ? -pitch_milli : pitch_milli;

    auto const roll_abs = roll_milli < 0 ? -roll_milli : roll_milli;

    std::printf("Pitch: %s%ld.%03ld deg, Roll: %s%ld.%03ld deg\n",
                pitch_milli < 0 ? "-" : "+",
                pitch_abs / 1000,
                pitch_abs % 1000,
                roll_milli < 0 ? "-" : "+",
                roll_abs / 1000,
                roll_abs % 1000);

    delay_milliseconds(100);
  }
}
