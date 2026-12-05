#include <ti/devices/msp432p4xx/driverlib/driverlib.h>

#include <cstdint>
#include <cstdio>

#include "../hal/gpio.hpp"

extern "C" void initialise_monitor_handles(void);

// ----------------------------------------------------------------------------
// Hardware Register Mapping — same layout as your older code
// ----------------------------------------------------------------------------
namespace {

struct gpio_port_a_t {
    volatile uint8_t p1in;      // +0x00
    volatile uint8_t p2in;      // +0x01
    volatile uint8_t p1out;     // +0x02
    volatile uint8_t p2out;     // +0x03
    volatile uint8_t p1dir;     // +0x04
    volatile uint8_t p2dir;     // +0x05
    volatile uint8_t p1ren;     // +0x06
    volatile uint8_t p2ren;     // +0x07
    volatile uint8_t p1ds;      // +0x08
    volatile uint8_t p2ds;      // +0x09
    volatile uint8_t p1sel0;    // +0x0A
    volatile uint8_t p2sel0;    // +0x0B
    volatile uint8_t p1sel1;    // +0x0C
    volatile uint8_t p2sel1;    // +0x0D
};

constexpr uintptr_t PORT_A_BASE = 0x40004C00;
//fucntion(port address)

auto& portA =
    *reinterpret_cast<gpio_port_a_t*>(PORT_A_BASE); // (base addres)
 // port address(base adrdress, port #)

// ----------------------------------------------------------------------------
// Port 1 Input Pin
// ----------------------------------------------------------------------------
class msp432_p1_input_pin : public lab1::input_pin {
private:
    uint8_t pin_mask;

public:
    // Accept a pin number, just like your old code.
    explicit msp432_p1_input_pin(uint8_t pin)
        : pin_mask(pin < 8
                       ? static_cast<uint8_t>(1u << pin)
                       : uint8_t{0}) {

        // Default input settings select pull-up.
        // Configure immediately, like your old constructor.
        configure(settings{});
    }

    // Keep your original read() syntax.
    bool read() {
        return level();
    }

private:
    // Required by lab1::input_pin.
    bool driver_configure(settings const& p_settings) override {
        if (pin_mask == 0) {
            return false;
        }

        // Reject invalid resistor values before changing hardware.
        if (p_settings.resistor != lab1::pin_resistor::none &&
            p_settings.resistor != lab1::pin_resistor::pull_up &&
            p_settings.resistor != lab1::pin_resistor::pull_down) {
            return false;
        }

        // DIR = 0 -> Input
        portA.p1dir &= ~pin_mask;

        // SEL0 = 0 and SEL1 = 0 -> GPIO
        portA.p1sel0 &= ~pin_mask;
        portA.p1sel1 &= ~pin_mask;

        // Disable the resistor while choosing its setting.
        portA.p1ren &= ~pin_mask;

        if (p_settings.resistor == lab1::pin_resistor::pull_up) {
            // OUT = 1 -> Pull-up
            portA.p1out |= pin_mask;
            portA.p1ren |= pin_mask;
        }
        else if (p_settings.resistor ==
                 lab1::pin_resistor::pull_down) {
            // OUT = 0 -> Pull-down
            portA.p1out &= ~pin_mask;
            portA.p1ren |= pin_mask;
        }

        // For "none", REN stays cleared.
        return true;
    }

    // Required by lab1::input_pin.
    bool driver_level() override {
        return (portA.p1in & pin_mask) != 0;
    }
};

// ----------------------------------------------------------------------------
// Port 2 Output Pin
// ----------------------------------------------------------------------------
class msp432_p2_output_pin : public lab1::output_pin {
private:
    uint8_t pin_mask;

public:
    // Accept a pin number, just like your old code.
    explicit msp432_p2_output_pin(uint8_t pin)
        : pin_mask(pin < 8
                       ? static_cast<uint8_t>(1u << pin)
                       : uint8_t{0}) {

        // Default output: no resistor, no open-drain.
        msp432_p2_output_pin::driver_configure(settings{});
    }

    // Keep your original set(), reset(), and toggle() syntax.
    void set() {
        level(true);
    }

    void reset() {
        level(false);
    }

    void toggle() {
        // Toggle the output latch, not the sampled input level.
        portA.p2out ^= pin_mask;
    }

private:
    // Required by lab1::output_pin.
    bool driver_configure(settings const& p_settings) override {
        if (pin_mask == 0) {
            return false;
        }

        // This simple LED driver supports normal outputs only.
        if (p_settings.open_drain ||
            p_settings.resistor != lab1::pin_resistor::none) {
            return false;
        }

        // Temporarily select input while preparing the output.
        portA.p2dir &= ~pin_mask;

        // Disable the internal resistor.
        portA.p2ren &= ~pin_mask;

        // Prepare LOW before enabling the output: LED starts off.
        portA.p2out &= ~pin_mask;

        // SEL0 = 0 and SEL1 = 0 -> GPIO
        portA.p2sel0 &= ~pin_mask;
        portA.p2sel1 &= ~pin_mask;

        // DIR = 1 -> Output
        portA.p2dir |= pin_mask;

        return true;
    }

    // Required by lab1::output_pin: write the output level.
    void driver_level(bool high) override {
        if (high) {
            portA.p2out |= pin_mask;
        }
        else {
            portA.p2out &= ~pin_mask;
        }
    }

    // Required by lab1::output_pin: read the actual pin level.
    bool driver_level() override {
        return (portA.p2in & pin_mask) != 0;
    }
};

} // namespace

// ----------------------------------------------------------------------------
// Main — same button and LED syntax as your older code
// ----------------------------------------------------------------------------
int main() {
    // Startup boilerplate retained from your newer code.
    MAP_WDT_A_holdTimer();

    initialise_monitor_handles();
    std::printf("Hello, World\n");

    // S1 = P1.1
    // S2 = P1.4
    msp432_p1_input_pin button_s1(1,1);
    msp432_p1_input_pin button_s2(4,4);

    // Choose each button's resistor here.
    // Onboard buttons connect to GND when pressed, so use pull_up.
    // pull_down is for external buttons wired to VCC (active-high).
    lab1::input_pin::settings s1_settings;
    s1_settings.resistor = lab1::pin_resistor::pull_up;

    lab1::input_pin::settings s2_settings;
    s2_settings.resistor = lab1::pin_resistor::pull_up;

    if (!button_s1.configure(s1_settings) ||
        !button_s2.configure(s2_settings)) {
        std::printf("Button configuration failed\n");
        return 1;
    }

    // RGB LED:
    // Red   = P2.0
    // Green = P2.1
    // Blue  = P2.2
    msp432_p2_output_pin led_red(0);
    msp432_p2_output_pin led_green(1);
    msp432_p2_output_pin led_blue(2);


    while (true) {
        // Buttons are active-low.
        bool s1_pressed = !button_s1.read();
        bool s2_pressed = !button_s2.read();

        led_red.reset();
        led_green.reset();
        led_blue.reset();

        if (s1_pressed && s2_pressed) {
            // Both buttons -> Blue
            led_blue.set();
        }
        else if (s1_pressed) {
            // S1 -> Red
            led_red.set();
        }
        else if (s2_pressed) {
            // S2 -> Green
            led_green.set();
        }
    }
}
