// This device header gives names to the MSP432's hardware registers and bit
// fields. For example, TIMER_A0->CTL means "Timer_A0 control register."
// We still configure the registers ourselves; we are not using DriverLib to
// build the clock or PWM drivers for us.
#include <ti/devices/msp432p4xx/driverlib/driverlib.h>

#include <cstdio>
#include <cstdint>
#include <cstdlib>

// timer.hpp contains the two abstract interfaces the professor gave us:
// lab2::steady_clock and lab2::pwm. Our concrete classes below implement them.
#include "../hal/timer.hpp"

// timer_util.hpp contains the provided lab2::delay(). It will work when we
// give it a clock whose frequency() and uptime() functions are correct.
#include "../hal/timer_util.hpp"

// Routes printf to the CCS Console while the debugger is connected.
extern "C" void initialise_monitor_handles(void);

namespace {

// The MSP432 uses its DCO as the default source for SMCLK after reset. SMCLK
// therefore runs at 3 MHz: the timers receive 3,000,000 ticks every second.
constexpr std::uint32_t smclk_frequency_hz = 3'000'000;

// A 16-bit number has 65,536 possible values: 0 through 65,535. Timer_A wraps
// from 65,535 back to 0 after this many ticks.
constexpr std::uint64_t timer_a_range = 65'536;

// ---------------------------------------------------------------------------
// Steady clock: Timer_A0
// ---------------------------------------------------------------------------

// "volatile" tells the compiler this value can change unexpectedly because an
// interrupt changes it. The main code must therefore read it from memory and
// must not assume an old copy is still current.
//
// Timer_A0 is only 16-bit. Each time it wraps, the interrupt below adds 65,536
// to this software value. Combining both values gives us a 64-bit clock:
//
//   total uptime = completed 16-bit ranges + current hardware count
volatile std::uint64_t timer_a0_completed_ticks = 0;

// "final" means nobody should create another class derived from this one.
// Inheriting from lab2::steady_clock means this class must supply the private
// virtual driver_frequency() and driver_uptime() functions from timer.hpp.
class msp432_steady_clock final : public lab2::steady_clock
{
public:
  // A constructor runs automatically when we create the clock object in main.
  // Its job is to configure and start Timer_A0.
  msp432_steady_clock()
  {
    // Clear Timer_A0 before configuring it so it starts from a known count of 0.
    TIMER_A0->CTL = TIMER_A_CTL_CLR;
    timer_a0_completed_ticks = 0;

    // Timer_A0 sends its overflow through the TA0_N interrupt. This enables
    // that interrupt inside the ARM processor's interrupt controller (NVIC).
    NVIC_EnableIRQ(TA0_N_IRQn);

    // Build the Timer_A0 control-register value by OR-ing together these bits:
    //
    // SSEL__SMCLK  -> choose the 3 MHz SMCLK as the timer's input
    // ID__1        -> divide that clock by 1, so it stays at 3 MHz
    // MC__CONTINUOUS -> count 0..65535 repeatedly
    // IE           -> request an interrupt whenever the counter wraps
    // CLR          -> clear the counter while starting it
    TIMER_A0->CTL = TIMER_A_CTL_SSEL__SMCLK |
                    TIMER_A_CTL_ID__1 |
                    TIMER_A_CTL_MC__CONTINUOUS |
                    TIMER_A_CTL_IE |
                    TIMER_A_CTL_CLR;
  }

private:
  // The public frequency() function in timer.hpp calls this override. Because
  // the timer uses 3 MHz SMCLK divided by 1, its real frequency is 3 MHz.
  std::uint32_t driver_frequency() override
  {
    return smclk_frequency_hz;
  }

  // The public uptime() function in timer.hpp calls this override. The return
  // value is the total number of 3 MHz ticks since this clock was constructed.
  std::uint64_t driver_uptime() override
  {
    // The MSP432 CPU is 32-bit, so reading a 64-bit number takes more than one
    // operation. Save the old interrupt state and briefly pause interrupts so
    // the ISR cannot change the number halfway through our read.
    const std::uint32_t previous_interrupt_mask = __get_PRIMASK();
    __disable_irq();

    // Take a consistent snapshot of the software and hardware portions.
    std::uint64_t completed_ticks = timer_a0_completed_ticks;
    std::uint16_t current_count = TIMER_A0->R;

    // There is one small race to handle: the hardware may have wrapped just
    // before we disabled interrupts. In that case its IFG (interrupt flag) is
    // set, but the ISR has not added the 65,536 ticks yet. Include that pending
    // wrap ourselves and reread the new post-wrap hardware count.
    if ((TIMER_A0->CTL & TIMER_A_CTL_IFG) != 0U) {
      completed_ticks += timer_a_range;
      current_count = TIMER_A0->R;
    }

    // Put interrupts back exactly as the caller had them, then combine the two
    // portions of the clock and return the total tick count.
    __set_PRIMASK(previous_interrupt_mask);
    return completed_ticks + current_count;
  }
};

// ---------------------------------------------------------------------------
// PWM: Timer_A1 channels 1, 2, and 3
// ---------------------------------------------------------------------------

// CCR0 is shared by every compare channel in one Timer_A peripheral, so all
// three RGB channels must share one PWM frequency. These variables remember
// the shared Timer_A1 setup after the first PWM object configures it.
bool timer_a1_configured = false;
// Timer A1 ccr0 value (0-65,535) (hardware reg val)
std::uint16_t timer_a1_period = 0;
// freq = smclk/period_tick (32 bits) (software calculated)
std::uint32_t timer_a1_pwm_frequency_hz = 0;

// P2.0, P2.1, and P2.2 are "port-mapped" pins. Port mapping is like an
// internal switchboard: we tell the chip which timer signal should be connected
// to each physical pin.
void configure_rgb_port_mapping()
{
  // Port mapping is a protected operation. Pause interrupts so another piece
  // of code cannot interrupt us while the mapping registers are unlocked.
  const std::uint32_t previous_interrupt_mask = __get_PRIMASK();
  __disable_irq();

  // Writing the special key temporarily permits changes. Then connect:
  //   Timer_A1 CCR1 output -> P2.0 -> red LED
  //   Timer_A1 CCR2 output -> P2.1 -> green LED
  //   Timer_A1 CCR3 output -> P2.2 -> blue LED
  //   P2MAP->PMAP_REGISTER0 = 24U
  PMAP->KEYID = PMAP_KEYID_VAL;
  P2MAP->PMAP_REGISTER0 = PMAP_TA1CCR1A;
  P2MAP->PMAP_REGISTER1 = PMAP_TA1CCR2A;
  P2MAP->PMAP_REGISTER2 = PMAP_TA1CCR3A;

  // Writing zero locks the mapping registers again so an accidental write
  // later cannot reroute our LED signals.
  PMAP->KEYID = 0;

  __set_PRIMASK(previous_interrupt_mask);
}

// Each object represents one PWM output channel, but the objects share the
// period stored in Timer_A1 CCR0. This class implements the professor-provided
// lab2::pwm interface from timer.hpp.
class msp432_pwm final : public lab2::pwm
{
public:
  // The constructor takes the two things needed to create a PWM output:
  //   p_channel: 1 = red, 2 = green, 3 = blue
  //   p_requested_frequency_hz: how many PWM cycles happen each second
  msp432_pwm(std::uint8_t p_channel, std::uint32_t p_requested_frequency_hz)
    : channel_(p_channel)
  {
    // Reject invalid inputs. CCR0 owns the period, so it is not available as a
    // normal output; only channels 1, 2, and 3 are used for the RGB LED.
    // ccr1 -> red, green , blue
    // freq must be NON zero
    // period_ticks = smclk_freq / p_requested_freq_hz (divide by 0)
    if (channel_ < 1U || channel_ > 3U ||
        p_requested_frequency_hz == 0U) {
      std::abort();
    }

    // Convert channel 1/2/3 into the P2.0/P2.1/P2.2 bit mask:
    // channel 1 -> 0000 0001, channel 2 -> 0000 0010, channel 3 -> 0000 0100.
    pin_mask_ = static_cast<std::uint8_t>(1U << (channel_ - 1U));

    // Frequency tells us how many complete PWM cycles occur each second.
    // The timer receives 3,000,000 ticks per second, so:
    //
    //   ticks per PWM cycle = 3,000,000 / requested PWM frequency
    //
    // For our 1,000 Hz PWM, this gives 3,000 ticks per cycle. Adding half of
    // the divisor before dividing rounds to the nearest whole timer tick.
    const std::uint32_t period_ticks = static_cast<std::uint32_t>(
      (static_cast<std::uint64_t>(smclk_frequency_hz) +
       (p_requested_frequency_hz / 2U)) /
      p_requested_frequency_hz);

    // A period needs at least two ticks and cannot exceed the 65,536 values a
    // 16-bit Timer_A register can represent.
    if (period_ticks < 2U || period_ticks > timer_a_range) {
      std::abort();
    }

    // In Up mode, Timer_A counts both endpoints: 0, 1, 2, ... CCR0. Therefore
    // a 3,000-tick period must store 2,999 in CCR0.
    const auto requested_period =
      static_cast<std::uint16_t>(period_ticks - 1U);
    /*Requested PWM frequency
          ↓
      Divide the 3 MHz timer clock by the requested frequency
          ↓
      Round to the nearest whole timer tick
                ↓
      Store result in period_ticks
                ↓
      Check that 2 ≤ period_ticks ≤ 65,536
                ↓
      Subtract one to obtain CCR0
                ↓
      Write the result into TIMER_A1->CCR[0]
    */
    // Only the first PWM object configures the shared timer and CCR0.
    if (!timer_a1_configured) {
      configure_rgb_port_mapping();

      timer_a1_period = requested_period;

      // Report the frequency Timer_A can actually produce after rounding the
      // period to a whole number of ticks.
      timer_a1_pwm_frequency_hz = smclk_frequency_hz / period_ticks;

      // Clear Timer_A1, place the calculated period in CCR0, then start Up mode
      // from the 3 MHz SMCLK with no clock divider. Unlike the steady clock,
      // this timer resets to zero whenever it reaches CCR0.
      TIMER_A1->CTL = TIMER_A_CTL_CLR;
      TIMER_A1->CCR[0] = timer_a1_period;
      TIMER_A1->CTL = TIMER_A_CTL_SSEL__SMCLK |
                      TIMER_A_CTL_ID__1 |
                      TIMER_A_CTL_MC__UP |
                      TIMER_A_CTL_CLR;
      timer_a1_configured = true;
    }
    else if (requested_period != timer_a1_period) {
      // A later red/green/blue object cannot request a different period,
      // because changing shared CCR0 would also change the existing channels.
      std::abort();
    }

    // Begin with the compare output LOW and its compare count at zero.
    // ccr - comparison count
    // cctl  - comparison/output behavior
    TIMER_A1->CCTL[channel_] = 0;
    TIMER_A1->CCR[channel_] = 0;

    // Prepare the physical LED pin:
    // OUT = 0  -> start low/off
    // DIR = 1  -> make it an output
    // SEL1/SEL0 = 0/1 -> select the primary port-mapped peripheral function
    P2->OUT &= static_cast<std::uint8_t>(~pin_mask_);
    P2->DIR |= pin_mask_;
    P2->SEL1 &= static_cast<std::uint8_t>(~pin_mask_);
    P2->SEL0 |= pin_mask_;
  }

private:
  // lab2::pwm::frequency() calls this function. All three objects return the
  // actual shared Timer_A1 PWM frequency.
  std::uint32_t driver_frequency() override
  {
    return timer_a1_pwm_frequency_hz;
  }

  // lab2::pwm::duty_cycle() calls this function. Duty cycle controls what
  // fraction of each PWM period the LED receives power and therefore controls
  // its apparent brightness.
  void driver_duty_cycle(std::uint16_t p_duty_cycle) override
  {
    // The interface represents 0% with 0 and 100% with 65,535. Force the exact
    // endpoints LOW or HIGH because a compare waveform can be ambiguous when
    // its compare event occurs at the same instant as the period boundary.
    if (p_duty_cycle == 0U) {
      TIMER_A1->CCTL[channel_] = 0;
      return;
    }
    if (p_duty_cycle == UINT16_MAX) {
      TIMER_A1->CCTL[channel_] = TIMER_A_CCTLN_OUT;
      return;
    }

    // For values between 0% and 100%, CCR[channel] decides when the output
    // changes during the period:
    //
    //   compare value = CCR0 * requested fraction / 65,535
    //
    // Convert CCR0 to 32 bits before multiplying. Without that conversion,
    // multiplying two 16-bit values can overflow signed integer arithmetic.
    // Casting one operand to uint32_t changes
    // the multiplication to unsigned 32-bit arithmetic:
    TIMER_A1->CCR[channel_] = static_cast<std::uint16_t>(
      (static_cast<std::uint32_t>(timer_a1_period) * p_duty_cycle) /
      UINT16_MAX);

    // Reset/set output mode creates the PWM waveform in hardware. The CPU does
    // not need to turn the pin on and off manually for every pulse.
    TIMER_A1->CCTL[channel_] = TIMER_A_CCTLN_OUTMOD_7;
  }

  // Remember which Timer_A1 CCR register and which Port 2 pin belong to this
  // object so duty_cycle() knows what hardware to update later.
  std::uint8_t channel_;
  std::uint8_t pin_mask_ = 0;
};

// ---------------------------------------------------------------------------
// RGB color wheel
// ---------------------------------------------------------------------------

// One color consists of three independent brightness values. Keeping them in
// one structure lets color_at() return red, green, and blue together.
struct rgb_brightness
{
  std::uint8_t red;
  std::uint8_t green;
  std::uint8_t blue;
};

// The wheel is split into six color transitions. Each transition contains 256
// tiny brightness steps (0 through 255), so the whole wheel has 1,536 steps.
constexpr std::uint16_t color_wheel_segment_size = 256;
constexpr std::uint16_t color_wheel_size =
  6 * color_wheel_segment_size;

// Translate a position around the wheel into three LED brightness values.
// Only one channel changes during each segment while another stays fully on.
// That produces these continuous transitions:
//
//   red -> yellow -> green -> cyan -> blue -> magenta -> red
rgb_brightness color_at(std::uint16_t p_position)
{
  // The remainder operator wraps any position back into the valid wheel. For
  // example, position 1536 becomes position 0 again.
  p_position %= color_wheel_size;

  // Integer division tells us which of the six transitions we are in.
  const std::uint8_t segment = static_cast<std::uint8_t>(
    p_position / color_wheel_segment_size);

  // The remainder tells us our 0..255 progress inside that transition.
  const std::uint8_t rising = static_cast<std::uint8_t>(
    p_position % color_wheel_segment_size);

  // One channel rises 0..255 while another falls 255..0.
  const std::uint8_t falling = static_cast<std::uint8_t>(255U - rising);

  // Each returned list is ordered { red, green, blue }.
  switch (segment) {
    case 0: return { 255, rising, 0 };   // red -> yellow
    case 1: return { falling, 255, 0 };  // yellow -> green
    case 2: return { 0, 255, rising };   // green -> cyan
    case 3: return { 0, falling, 255 };  // cyan -> blue
    case 4: return { rising, 0, 255 };   // blue -> magenta
    default: return { 255, 0, falling }; // magenta -> red
  }
}

// color_at() uses the easy-to-read 8-bit range 0..255, but lab2::pwm expects
// the 16-bit range 0..65,535. Multiplication by 257 expands the complete range:
//
//   brightness 0   -> duty cycle 0      -> LED off
//   brightness 255 -> duty cycle 65,535 -> LED fully on
std::uint16_t brightness_to_duty_cycle(std::uint8_t p_brightness)
{
  return static_cast<std::uint16_t>(p_brightness * 257U);
}

}  // namespace

// The startup code calls this function automatically whenever Timer_A0 wraps.
// "extern C" preserves the exact handler name expected by the interrupt table.
// The interrupt can temporarily stop main(), perform this small job, and then
// return to the exact point where main() was interrupted.
extern "C" void TA0_N_IRQHandler(void)
{
  // Confirm Timer_A0's overflow flag caused the shared interrupt.
  if ((TIMER_A0->CTL & TIMER_A_CTL_IFG) != 0U) {
    // Add the complete range that the 16-bit hardware counter just finished.
    timer_a0_completed_ticks += timer_a_range;

    // Clear the flag so the processor knows this interrupt was handled.
    TIMER_A0->CTL &= static_cast<std::uint16_t>(~TIMER_A_CTL_IFG);
  }
}

int main()
{
  // This lets us write readable durations such as 10ms instead of manually
  // constructing a std::chrono duration object.
  using namespace std::chrono_literals;

  // The watchdog resets the board if software does not periodically service it.
  // This lab does not use the watchdog, so stop it immediately. The password
  // bit is required before the watchdog accepts a control-register write.
  WDT_A->CTL = WDT_A_CTL_PW | WDT_A_CTL_HOLD;

  // Prepare printf semihosting so startup information appears in the CCS
  // Console while the debugger is attached.
  initialise_monitor_handles();

  // Constructing these objects configures and starts the hardware:
  //   clock     -> Timer_A0 continuous time base
  //   red_pwm   -> Timer_A1 CCR1 -> P2.0
  //   green_pwm -> Timer_A1 CCR2 -> P2.1
  //   blue_pwm  -> Timer_A1 CCR3 -> P2.2
  //
  // All PWM objects request 1,000 Hz, so they safely share Timer_A1 CCR0.
  msp432_steady_clock clock;
  msp432_pwm red_pwm(1, 1'000);
  msp432_pwm green_pwm(2, 1'000);
  msp432_pwm blue_pwm(3, 1'000);

  std::printf("Hello, World\n");
  std::printf("Steady clock frequency: %lu Hz\n",
              static_cast<unsigned long>(clock.frequency()));
  std::printf("RGB PWM frequency: %lu Hz\n",
              static_cast<unsigned long>(red_pwm.frequency()));
  std::printf("RGB color wheel running\n");

  // Update the color every 10 ms, but advance by four of the 1,536 positions
  // each time. One complete color-wheel trip therefore takes:
  //
  //   (1536 / 4) updates * 10 ms = 3,840 ms = 3.84 seconds
  constexpr std::uint16_t positions_per_update = 4;
  constexpr auto update_period = 10ms;
  std::uint16_t wheel_position = 0;

  // Embedded programs normally run forever. Each loop calculates one color,
  // writes its three hardware PWM duty cycles, waits, and advances the wheel.
  while (true) {
    // Determine how bright red, green, and blue should be at this position.
    const rgb_brightness color = color_at(wheel_position);

    // Convert each easy 0..255 brightness into the 0..65535 duty-cycle format
    // required by the professor-provided lab2::pwm interface.
    red_pwm.duty_cycle(brightness_to_duty_cycle(color.red));
    green_pwm.duty_cycle(brightness_to_duty_cycle(color.green));
    blue_pwm.duty_cycle(brightness_to_duty_cycle(color.blue));

    // delay() repeatedly checks our Timer_A0 uptime until 10 ms has passed.
    // Meanwhile Timer_A1 continues producing PWM pulses entirely in hardware.
    lab2::delay(clock, update_period);

    // Move forward and wrap back to position zero at the end of the wheel.
    wheel_position = static_cast<std::uint16_t>(
      (wheel_position + positions_per_update) % color_wheel_size);
  }
}
