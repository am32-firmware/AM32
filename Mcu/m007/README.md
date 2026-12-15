# CH32M007 port

The WCH CH32M007 is a motor control microcontroller: a 48 MHz RISC-V core
(QingKe V2C, RV32EC with a hardware multiplier), 62 KB of flash, 8 KB of RAM,
and a three-phase gate driver in the same package. Its six driver inputs are
bonded to GPIO pads that TIM1 reaches through a remap.

The only target so far is `COGLESS_M007`, the open hardware
[Cogless ESC](https://github.com/rmingon/Cogless) (CH32M007G8R6, SSOP-28).

**Status: experimental.** On the bench it starts and runs an unloaded motor at
low throttle with DShot300 on the input. Nothing else is validated.

## What works on this board, and what does not

| AM32 feature | State | Why |
|---|---|---|
| Six-step sensorless drive, complementary PWM | Runs an unloaded motor at 5 % and 10 % throttle | |
| Back-EMF detection | By ADC, in step with the PWM | The board has no comparator on the phases, only three dividers on ADC inputs |
| DShot300 | Runs a motor at low throttle | The input pin has no usable timer capture, so the line is sampled by DMA and decoded in software |
| Servo PWM input (1000..2000 us) | Written, untested | Edges time-stamped by EXTI |
| DShot150, DShot600, bidirectional DShot | No | Not written (150), sampling too fast for the bus (600), no way to answer on the pin (bidirectional) |
| Bootloader, configurator | No | There is no AM32 bootloader for this chip. Settings are the compiled defaults |
| Serial telemetry | No | No free UART pad |
| Current, voltage and temperature limits | Written, untested | Shunt through the internal PGA, battery divider, NTC |
| Hardware over-current cut | Yes | CMP2 on the PGA output breaks TIM1 at about 66 A |
| Sine start, braking | Compiles, untested | |

## How the port works

The chip has one advanced timer (TIM1), one general purpose timer with a
prescaler (TIM2), a timer without prescaler (TIM3) and SysTick.

| Resource | Use |
|---|---|
| TIM1 CH1..3 + CH1N..3N | PWM to the internal gate driver, 24 kHz by default, break input from CMP2 |
| TIM1 CH4 (no pin) | Sampling point of the back-EMF. Its interrupt starts the ADC by software and runs from RAM |
| TIM2 | Free running at 0.5 us per tick, never written. Interval timer (count minus an offset), commutation timer (compare channel 1), delays, input time stamps |
| SysTick | 20 kHz AM32 routine, lower preemption level |
| ADC, injected group | Floating phase, plus battery, shunt or NTC every seventh sample |
| EXTI line 1 | Control input edges on PA1 |
| TIM3 + DMA channels 1, 2 and 3 | DShot300: PA1 sampled at 2 MHz, stopped once servo PWM is chosen |
| Last flash page (0x0800F700) | Settings |

**Back-EMF "comparator".** The floating phase is sampled at the end of the OFF
time (zero cross at 0 V) and at the end of the ON time (zero cross at half the
bus voltage). Below about 34 kHz both points are used in each period, above
that the longer one. The result is the comparator level AM32 reads. A zero
cross seen between two samples is dated half way between them. Tunables are at
the top of [Src/comparator.c](Src/comparator.c).

**Control input.** The port chooses the protocol itself, then hands AM32 the
edge times it expects. TIM3 paces DMA transfers that copy the port A input
register to a ring of 256 bytes, 6.7 samples per DShot300 bit. On this chip a
TIM3 compare event requests DMA channels 1, 2 and 3 one after the other and
waits for each: channel 1 fills the ring, channels 2 and 3 copy one byte to a
dummy variable. The edge interrupt turns channel 2 into a countdown, and when
it ends the sampling stalls with the frame in the ring. The 20 kHz routine
decodes it ([Src/dshot_decode.c](Src/dshot_decode.c)), checks the CRC, and arms
the next capture. Three valid frames in a row select DShot. Three rising edges
followed by a line held high select servo PWM, and the sampling stops.

**Phase outputs.** Each pin switches between the TIM1 alternate function and a
plain output, as in the other ports. The driver inputs are always driven. A
TIM1 break latches a fault: the bridge stays off until the throttle has been
at zero for 500 ms.

## Limits

- PWM frequency: 24 kHz default. Above about 48 kHz the sampling windows are
  too short. Variable PWM frequency doubles the configured value at high
  speed, so leave it at 24 kHz when it is enabled.
- Speed: one or two samples per PWM period bound the zero-cross resolution.
  The ceiling is below what a real comparator gives and is not measured.
- Each comparator level is a single ADC sample. The AM32 filter loops read the
  same sample again, they do not filter here.
- Current reads zero below about 12 % duty (ON time too short for the shunt
  conversion).
- About one DShot frame in two is decoded at an 8 kHz frame rate, every frame
  at 4 kHz and below.
- Settings cannot be changed without rebuilding: the defaults are in
  [Src/eeprom.c](Src/eeprom.c) (EEPROM layout version 4).
- LED: solid when armed, slow blink when waiting for a signal, fast blink on a
  hardware fault.

## Build and flash

```sh
make COGLESS_M007
```

The compiler is the `riscv-none-embed-gcc` of the tools package, the one the
V203 targets use. It has no name for "multiplier without divider", so the
makefile asks for `rv32emc` with `-mno-div`. The libraries it then links are
built for `rv32em` and some of their functions divide in hardware, which this
core cannot do: the image must not contain a `div` or `rem` instruction.

```sh
riscv-none-embed-objdump -d obj/AM32_COGLESS_M007_*.elf | grep -E "\s(div|rem)u?\s"
```

Flash `obj/AM32_COGLESS_M007_<version>.elf` with a WCH-LinkE. The application
starts at address 0, there is no bootloader.

First power-up of a board: current-limited supply, no propeller, and the CMP2
break left enabled.

## Another board on this chip

The phase pins belong to the package. What a board decides is in
[Inc/board.h](Inc/board.h) (ADC channels, dividers, NTC table, LED) and in its
target block in `Inc/targets.h`. The control input is tied to PA1 and its
EXTI line in `IO.c`, `peripherals.c` and `dshot_decode.h`. A pin with a timer
capture would need a different input layer.
