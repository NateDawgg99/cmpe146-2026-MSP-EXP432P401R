#include <ti/devices/msp432p4xx/driverlib/driverlib.h>

#include <cstddef>
#include <cstdint>
#include <cstdio>

#include "../hal/gpio.hpp"
#include "../hal/spi.hpp"

// Routes std::printf/std::fgets through CCS semihosting.
extern "C" void initialise_monitor_handles(void);


// ============================================================
// MSP432 GPIO OUTPUT DRIVER
// P5.0 is used as the flash chip-select pin.
// ============================================================

class msp432_p5_0_output : public lab1::output_pin
{
private:
  static constexpr std::uintptr_t p5in_address   = 0x40004C40;
  static constexpr std::uintptr_t p5out_address  = 0x40004C42;
  static constexpr std::uintptr_t p5dir_address  = 0x40004C44;
  static constexpr std::uintptr_t p5ren_address  = 0x40004C46;
  static constexpr std::uintptr_t p5sel0_address = 0x40004C4A;
  static constexpr std::uintptr_t p5sel1_address = 0x40004C4C;

  static constexpr std::uint8_t pin_mask = 0x01;

  bool driver_configure(settings const& p_settings) override
  {
    auto p5out =
      reinterpret_cast<volatile std::uint8_t*>(p5out_address);

    auto p5dir =
      reinterpret_cast<volatile std::uint8_t*>(p5dir_address);

    auto p5ren =
      reinterpret_cast<volatile std::uint8_t*>(p5ren_address);

    auto p5sel0 =
      reinterpret_cast<volatile std::uint8_t*>(p5sel0_address);

    auto p5sel1 =
      reinterpret_cast<volatile std::uint8_t*>(p5sel1_address);

    // P5.0 should be GPIO, not a peripheral function.
    *p5sel0 &= static_cast<std::uint8_t>(~pin_mask);
    *p5sel1 &= static_cast<std::uint8_t>(~pin_mask);

    // P5.0 is an output.
    *p5dir |= pin_mask;

    // We do not need open-drain for SPI chip select.
    if (p_settings.open_drain) {
      return false;
    }

    // Configure optional pull resistor.
    if (p_settings.resistor == lab1::pin_resistor::none) {
      *p5ren &= static_cast<std::uint8_t>(~pin_mask);
    }
    else {
      *p5ren |= pin_mask;

      if (p_settings.resistor == lab1::pin_resistor::pull_up) {
        *p5out |= pin_mask;
      }
      else {
        *p5out &= static_cast<std::uint8_t>(~pin_mask);
      }
    }

    return true;
  }

  void driver_level(bool p_high) override
  {
    auto p5out =
      reinterpret_cast<volatile std::uint8_t*>(p5out_address);

    if (p_high) {
      *p5out |= pin_mask;
    }
    else {
      *p5out &= static_cast<std::uint8_t>(~pin_mask);
    }
  }

  bool driver_level() override
  {
    auto p5in =
      reinterpret_cast<volatile std::uint8_t*>(p5in_address);

    return (*p5in & pin_mask) != 0;
  }
};


// ============================================================
// MSP432 SPI DRIVER
//
// eUSCI_B0
//
// P1.5 = UCB0CLK
// P1.6 = UCB0SIMO / MOSI
// P1.7 = UCB0SOMI / MISO
// ============================================================

class msp432_spi : public lab3::spi
{
private:
  static constexpr std::uintptr_t p1sel0_address = 0x40004C0A;
  static constexpr std::uintptr_t p1sel1_address = 0x40004C0C;

  static constexpr std::uintptr_t ucb0ctlw0_address = 0x40002000;
  static constexpr std::uintptr_t ucb0brw_address   = 0x40002006;
  static constexpr std::uintptr_t ucb0rxbuf_address = 0x4000200C;
  static constexpr std::uintptr_t ucb0txbuf_address = 0x4000200E;
  static constexpr std::uintptr_t ucb0ifg_address   = 0x4000202C;

  static constexpr std::uint8_t spi_pin_mask = 0xE0;

  msp432_spi() {
    driver_configure({});
  }

  // Default MSP432 LaunchPad SMCLK = 3 MHz.
  static constexpr std::uint32_t smclk_frequency = 3'000'000;

  bool driver_configure(settings const& p_settings) override
  {
    if (p_settings.clock_rate == 0) {
      return false;
    }

    auto p1sel0 =
      reinterpret_cast<volatile std::uint8_t*>(p1sel0_address);

    auto p1sel1 =
      reinterpret_cast<volatile std::uint8_t*>(p1sel1_address);

    auto ucb0ctlw0 =
      reinterpret_cast<volatile std::uint16_t*>(ucb0ctlw0_address);

    auto ucb0brw =
      reinterpret_cast<volatile std::uint16_t*>(ucb0brw_address);

    // --------------------------------------------------------
    // Configure P1.5, P1.6, P1.7 for eUSCI_B0.
    //
    // SEL0 = 1
    // SEL1 = 0
    // --------------------------------------------------------

    *p1sel0 |= spi_pin_mask;
    *p1sel1 &= static_cast<std::uint8_t>(~spi_pin_mask);

    // --------------------------------------------------------
    // Build UCB0CTLW0.
    //
    // bit 13 UCMSB   = 1  -> MSB first
    // bit 12 UC7BIT  = 0  -> 8-bit data
    // bit 11 UCMST   = 1  -> master
    // bits10:9       = 00 -> 3-pin SPI
    // bit 8 UCSYNC   = 1  -> synchronous
    // bits7:6        = 10 -> SMCLK
    // bit 0 UCSWRST  = 1  -> hold in reset during setup
    //
    // Fixed value = 0x2981
    // --------------------------------------------------------

    std::uint16_t control = 0x2981;

    // UCCKPL — clock polarity: whether the clock rests LOW or HIGH.
    // UCCKPH — clock phase: which clock edge captures data.
    // Add clock phase/polarity settings.
    /*
    | Mode | `UCCKPH` | `UCCKPL` | Code added |
|---|---:|---:|---:|
| `m0` | 1 | 0 | `0x8000` |
| `m1` | 0 | 0 | Nothing |
| `m2` | 1 | 1 | `0xC000` |
| `m3` | 0 | 1 | `0x4000` |
 ex. 0x8000 sets bit 15,
 ph = 1, capture on first edge, else second
 pl = 0, clock rests low, first edge rising, else rests high, edge is falling
    */
    switch (p_settings.bus_mode) {
      case mode::m0:
        // UCCKPH = 1
        // UCCKPL = 0
        control |= 0x8000;
        break;

      case mode::m1:
        // UCCKPH = 0
        // UCCKPL = 0
        break;

      case mode::m2:
        // UCCKPH = 1
        // UCCKPL = 1
        control |= 0xC000;
        break;

      case mode::m3:
        // UCCKPH = 0
        // UCCKPL = 1
        control |= 0x4000;
        break;
    }

    // Peripheral is still held in reset here.
    *ucb0ctlw0 = control;

    // --------------------------------------------------------
    // Calculate divider.
    //
    // SPI clock = SMCLK / divider
    //
    // Round upward so actual SPI frequency never exceeds
    // the requested frequency.
    // --------------------------------------------------------

    // 3mill/300k = 30
    std::uint32_t divider =
      smclk_frequency / p_settings.clock_rate;

    if ((smclk_frequency % p_settings.clock_rate) != 0) {
      divider++;
    }

    // divider can not be 0
    // If requested rate > SMCLK, maximum possible rate is SMCLK.
    if (divider == 0) {
      divider = 1;
    }

    // UCB0BRW is 16 bits. largest value -> 65,535
    if (divider > 0xFFFF) {
      divider = 0xFFFF;
    }

    // writes the divider into spi speed reg
    *ucb0brw = static_cast<std::uint16_t>(divider);

    // Release eUSCI_B0 from software reset.
    // clears bit 0, wrst, releasing eUSCI_B0 from reset
    // spi hardware can now start operating with configured settings
    *ucb0ctlw0 &=
      static_cast<std::uint16_t>(~0x0001);

    return true;
  }


  // dataout=bytes that MSP432 should send
  // datain = received bytes hould be stored
  // filler is dummby byte when more bytes must be receieved after all output bytes
  // have been sent
  void driver_transfer(std::span<std::uint8_t const> p_data_out,
                       std::span<std::uint8_t> p_data_in,
                       std::uint8_t p_filler) override
  {
    auto ucb0rxbuf =
      reinterpret_cast<volatile std::uint16_t*>(ucb0rxbuf_address); //write here to transmit

    auto ucb0txbuf =
      reinterpret_cast<volatile std::uint16_t*>(ucb0txbuf_address); //read here to receive

    auto ucb0ifg =
      reinterpret_cast<volatile std::uint16_t*>(ucb0ifg_address); // check hardware is ready

    // transfer runs for whichever span is longer
    std::size_t transfer_count = p_data_out.size();

    if (p_data_in.size() > transfer_count) {
      transfer_count = p_data_in.size();
    }

    // if another output byte exists, send it
    // else, send filler byte to generate clk pulses needed to get more data
    for (std::size_t i = 0; i < transfer_count; i++) {
      std::uint8_t tx_byte = p_filler;

      if (i < p_data_out.size()) {
        tx_byte = p_data_out[i];
      }

      // UCTXIFG = bit 1.
      // Wait until TXBUF is ready.
      // 0x0002 checks IFG, bit 1 (0 -> TxBUF is busy, 1 if ready)
      while ((*ucb0ifg & 0x0002) == 0) {
      }

      *ucb0txbuf = tx_byte;

      // UCRXIFG = bit 0.
      // Wait until one complete byte has been received.
      // 0x0001 checks UCRXIFG, bit 0, 0-> complete byte not received
      // 1-> received byte is ready
      while ((*ucb0ifg & 0x0001) == 0) {
      }

      // Always read RXBUF, even if caller does not need the byte.
      std::uint8_t rx_byte =
        static_cast<std::uint8_t>(*ucb0rxbuf);

      if (i < p_data_in.size()) {
        p_data_in[i] = rx_byte;
      }
    }
  }
};


// ============================================================
// GENERIC SPI FLASH MEMORY DRIVER
// W25Q32JV commands used by this lab.
// ============================================================

class flash_memory
{
public:
  struct jedec_id
  {
    std::uint8_t manufacturer;
    std::uint8_t memory_type;
    std::uint8_t capacity;
  };

  // spi - sends and receives spi bytes
  // chip select controls the falsh /CS pin
  flash_memory(lab3::spi* p_spi,
               lab1::output_pin* p_chip_select)
    : m_spi(p_spi)
    , m_chip_select(p_chip_select)
  {
  }


  // ----------------------------------------------------------
  // Read JEDEC ID
  //
  // 0x9F ->
  // manufacturer, memory type, capacity
  // ----------------------------------------------------------

  jedec_id read_jedec_id()
  {
    // JEDEC ID command
    std::uint8_t command[1] = {
      0x9F
    };

    //creates space for 4 received bytes, initially 0
    std::uint8_t response[4] = {};

    // pulls /CS LOW, selecting flash
    m_chip_select->level(false);

    /*| Transfer | Sent | Received |
      |---:|---|---|
      | 0 | `0x9F` command | Unused/dummy byte |
      | 1 | Filler byte | Manufacturer |
      | 2 | Filler byte | Memory type |
      | 3 | Filler byte | Capacity code |
    */
    m_spi->transfer(
      std::span<std::uint8_t const>(command, 1),
      std::span<std::uint8_t>(response, 4));

    //ends transaction
    m_chip_select->level(true);

    // returns manufacturer, memory type, capacity
    return {
      response[1],
      response[2],
      response[3]
    };
  }


  // ----------------------------------------------------------
  // Convert JEDEC capacity ID into bytes.
  //
  // W25Q32JV:
  // capacity ID = 0x16 = 22

  // 2^22 = 4,194,304 bytes
  // ----------------------------------------------------------

  // reads jedec id bytes from flash
  // check prevents invalid 32 bit shift
  std::uint32_t capacity_bytes()
  {
    jedec_id id = read_jedec_id();

    if (id.capacity >= 32) {
      return 0;
    }
    /*  1 < 22 = 2^(22) -> 4,194,304 bytes = 4 MiB = 32 Mbit
    4 Mib x 8 bits per byte = 32 Mbit
    */
    return static_cast<std::uint32_t>(1) << id.capacity;
  }


  // ----------------------------------------------------------
  // Read first 32 bytes at address 0x000000.
  // ----------------------------------------------------------

  void read_first_32_bytes(std::uint8_t* p_data)
  {
    std::uint8_t command[4] = {
      0x03, // standard flash Read Data command
      0x00, // addresses bits 23-16
      0x00, // 15- 8
      0x00 // 7 - 0
    };
    // forms 0x000000

    //space needed for 4 cmd/add transfers + 32 data transfer = 36
    std::uint8_t response[36] = {};


    m_chip_select->level(false);

    // spi driver sends 4 cmd bytes, then sends filler bytes to generate
    // enough clk cpulses to ceceive the 32 data bytes
    m_spi->transfer(
      std::span<std::uint8_t const>(command, 4),
      std::span<std::uint8_t>(response, 36));

    //ends flash transaction, bc spi sends and receives simultaneously
    // response[0-3] -> unused bytes received while sending cmd/add
    // response[4-35] -> actual 32 flash bytes
    m_chip_select->level(true);

    // First four received bytes correspond to command/address
    // transmissions, so actual flash data begins at response[4].
    for (std::size_t i = 0; i < 32; i++) {
      p_data[i] = response[i + 4];
    }
  }

  void read_first(std::span<std::uint8_t> p_data)
  {
    std::uint8_t command[4] = {
      0x03, // standard flash Read Data command
      0x00, // addresses bits 23-16
      0x00, // 15- 8
      0x00 // 7 - 0
    };
    // forms 0x000000

    m_chip_select->level(false);

    // spi driver sends 4 cmd bytes, then sends filler bytes to generate
    // enough clk cpulses to ceceive the 32 data bytes
    m_spi->transfer(command, {});
    m_spi->transfer({}, p_data);

    //ends flash transaction, bc spi sends and receives simultaneously
    // response[0-3] -> unused bytes received while sending cmd/add
    // response[4-35] -> actual 32 flash bytes
    m_chip_select->level(true);
  }


  // ----------------------------------------------------------
  // Erase the first sector and program up to 32 bytes.
  // ----------------------------------------------------------

  void write_first_32_bytes(
    std::span<std::uint8_t const> p_data)
  {
    // if no data supplied, exit
    if (p_data.empty()) {
      return;
    }
    // if more then 32 bytes, limit to span to its first 32 bytes
    if (p_data.size() > 32) {
      p_data = p_data.first(32);
    }

    // erase sector containing 0 addresses
    sector_erase(0x000000);

    //program the supplied bytes beginning
    page_program(
      0x000000,
      p_data);
  }


private:
  // ----------------------------------------------------------
  // Write Enable - 0x06
  // ----------------------------------------------------------

  void write_enable()
  {
    std::uint8_t command[1] = {
      0x06
    };

    // /CS low to begin command
    m_chip_select->level(false);

    // send 0x06, empty input span means program does
    // not need to save the received byte
    m_spi->transfer(
      std::span<std::uint8_t const>(command, 1),
      std::span<std::uint8_t>{});

    // FLASH THEN SETS ITS WE LATCH (WEL)
    // erase/program commands are permitetd
    m_chip_select->level(true);
  }


  // ----------------------------------------------------------
  // Read Status Register 1 - 0x05
  //
  // bit 0 = BUSY
  // bit 1 = WEL
  /*
  | Transfer | Sent | Received |
    |---:|---|---|
    | 0 | `0x05` command | Unused byte |
    | 1 | Filler byte | Status Register 1 |*/
  // ----------------------------------------------------------

  std::uint8_t read_status_register_1()
  {
    std::uint8_t command[1] = {
      0x05
    };

    std::uint8_t response[2] = {};

    m_chip_select->level(false);

    m_spi->transfer(
      std::span<std::uint8_t const>(command, 1),
      std::span<std::uint8_t>(response, 2));

    m_chip_select->level(true);

    return response[1];
  }


  // ----------------------------------------------------------
  // Poll BUSY until flash finishes program/erase operation.
  // ----------------------------------------------------------
  // busy is 0 , loop ends
  void wait_until_ready()
  {
    while ((read_status_register_1() & 0x01) != 0) {
    }
  }


  // ----------------------------------------------------------
  // Sector Erase - 0x20
  //
  // Erases one 4 KB sector.
  // ----------------------------------------------------------

  void sector_erase(std::uint32_t p_address)
  {
    write_enable();

    std::uint8_t command[4] = {
      0x20,
      static_cast<std::uint8_t>((p_address >> 16) & 0xFF),
      static_cast<std::uint8_t>((p_address >> 8) & 0xFF),
      static_cast<std::uint8_t>(p_address & 0xFF)
    };

    m_chip_select->level(false);

    m_spi->transfer(
      std::span<std::uint8_t const>(command, 4),
      std::span<std::uint8_t>{});

    m_chip_select->level(true);

    wait_until_ready();
  }


  // ----------------------------------------------------------
  // Page Program - 0x02
  //
  // W25Q32JV supports 1-256 bytes per page.
  // Lab only writes <= 32 bytes.
  // ----------------------------------------------------------

  void page_program(
    std::uint32_t p_address,
    std::span<std::uint8_t const> p_data)
  {
    if (p_data.empty()) {
      return;
    }

    // sets WEL using cmd 0x06
    write_enable();

    // 0x02 -> page program cmd
    // next 3 bytes - > 24 bit destination add.
    //
    std::uint8_t command[4] = {
      0x02,
      static_cast<std::uint8_t>((p_address >> 16) & 0xFF),
      static_cast<std::uint8_t>((p_address >> 8) & 0xFF),
      static_cast<std::uint8_t>(p_address & 0xFF)
    };

    // /CS must remain LOW across BOTH transfers.
    m_chip_select->level(false);

    // sends page program command and ddress
    m_spi->transfer(
      std::span<std::uint8_t const>(command, 4),
      std::span<std::uint8_t>{});

    // immediately sends data to write
    // cmd, add, data must be one continous transaction
    m_spi->transfer(
      p_data,
      std::span<std::uint8_t>{});

    m_chip_select->level(true);

    // wait until falsh clears busy bit
    wait_until_ready();
  }

  // begin as null ptr, constructor sets them
  lab3::spi* m_spi = nullptr;
  lab1::output_pin* m_chip_select = nullptr;
};


// ============================================================
// MAIN
// ============================================================

int main()
{
  // Only DriverLib call permitted by the assignment.
  MAP_WDT_A_holdTimer();

  // Enable printf/fgets through CCS debugger semihosting.
  initialise_monitor_handles();

  std::printf("Lab 3 - SPI Flash Memory\n\n");


  // ==========================================================
  // Configure SPI
  // ==========================================================

  msp432_spi spi;

  lab3::spi::settings spi_settings;

  spi_settings.clock_rate = 100'000;
  spi_settings.bus_mode   = lab3::spi::mode::m0;

  if (!spi.configure(spi_settings)) {
    std::printf("SPI configuration failed.\n");

    while (true) {
    }
  }




  // ==========================================================
  // Configure chip select GPIO
  // ==========================================================

  msp432_p5_0_output chip_select;

  lab1::output_pin::settings cs_settings;

  cs_settings.resistor   = lab1::pin_resistor::none;
  cs_settings.open_drain = false;

  if (!chip_select.configure(cs_settings)) {
    std::printf("GPIO configuration failed.\n");

    while (true) {
    }
  }

  // /CS is active LOW, so HIGH means flash is not selected.
  chip_select.level(true);


  // ==========================================================
  // Construct flash driver
  // ==========================================================

  flash_memory flash(
    &spi,
    &chip_select);


  // ==========================================================
  // Read JEDEC ID
  // ==========================================================

  flash_memory::jedec_id id =
    flash.read_jedec_id();

  std::printf(
    "Manufacturer ID: 0x%02X\n",
    static_cast<unsigned int>(id.manufacturer));

  std::printf(
    "Memory Type:     0x%02X\n",
    static_cast<unsigned int>(id.memory_type));

  std::printf(
    "Capacity ID:     0x%02X\n",
    static_cast<unsigned int>(id.capacity));


  // ==========================================================
  // Print capacity
  // ==========================================================

  std::uint32_t capacity =
    flash.capacity_bytes();

  std::printf(
    "Capacity:        %lu bytes\n",
    static_cast<unsigned long>(capacity));

  std::printf(
    "Capacity:        %lu MiB\n",
    static_cast<unsigned long>(
      capacity / (1024UL * 1024UL)));


  // ==========================================================
  // Read first 32 bytes
  // ==========================================================

  std::uint8_t data[32] = {};

  flash.read_first_32_bytes(data);

  std::printf("\nFirst 32 bytes before write:\n");

  for (std::size_t i = 0; i < 32; i++) {
    std::printf(
      "%02X ",
      static_cast<unsigned int>(data[i]));
  }

  std::printf("\n");


  // ==========================================================
  // Get user input
  // ==========================================================

  char input[33] = {};

  std::printf(
    "\nEnter up to 32 characters to write to flash:\n");

  if (std::fgets(input, sizeof(input), stdin) == nullptr) {
    std::printf("Input failed.\n");

    while (true) {
    }
  }

  std::size_t length = 0;

  while (length < 32 &&
         input[length] != '\0' &&
         input[length] != '\n' &&
         input[length] != '\r') {
    length++;
  }

  std::printf(
    "Writing %lu byte(s)...\n",
    static_cast<unsigned long>(length));


  // ==========================================================
  // Write first 32-byte region
  // ==========================================================

  auto user_data =
    std::span<std::uint8_t const>(
      reinterpret_cast<std::uint8_t const*>(input),
      length);

  flash.write_first_32_bytes(user_data);

  std::printf("Write complete.\n");


  // ==========================================================
  // Read back to verify
  // ==========================================================

  std::uint8_t verify[32] = {};

  flash.read_first_32_bytes(verify);

  std::printf(
    "\nFirst 32 bytes after write:\n");

  for (std::size_t i = 0; i < 32; i++) {
    std::printf(
      "%02X ",
      static_cast<unsigned int>(verify[i]));
  }

  std::printf("\n");


  // Stay here forever.
  while (true) {
    continue;
  }
}
