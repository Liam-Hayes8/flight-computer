# Build log

Newest first. Every work session gets an entry: **did / broke / learned / next.**

## 2026-12-02 — FatFs logging works; PA5 stolen a second time, caught by reading MODER

**Did:** FATFS middleware (User-defined) wired to sd_read_block/sd_write_block
through user_diskio.c. Card was already FAT32 from the factory so no format
step needed, though f_mkfs is in place if it ever is. Firmware opens the next
free LOGnnn.CSV at boot, writes one row per 10 Hz cycle, syncs every 2 s. Hold
USER at reset and it prints the newest log over serial, so no card reader is
needed. First real log: 746 rows, 665 intervals at 99 to 101 ms, the rest
109 to 111 ms (one late tick per card flush), no gaps. Gyro integration now
uses real elapsed ticks so a late tick is a longer step, not a lost sample.

**Broke:** Rows failed from the loop but not from init, every time, with the
card answering nothing (R1 = 0xFF). Interrupts, idle time, GPS ISR, FatFs
state: all ruled out by experiment. Printed the hardware registers at the
failure point: MODER for PA5 read 1 (GPIO output) instead of 2 (alternate
function). The SPI clock pin had been reconfigured. Cause: CubeMX regenerated
a BSP_LED_Init(LED2) call outside the USER CODE region when FATFS was added,
because the Nucleo BSP "USER LED GREEN" box was still ticked. Same root cause
as the Nov 24 LED bug; that time I deleted the calls, this time I turned off
the source. Also: opening the .ioc had silently dropped SPI1 entirely
(6,865 lines deleted), caught by git diff --stat before building.

**Learned:** When software says the bus is dead and the hardware is unchanged,
read the pin configuration registers before touching a wire. Fix generated
code at the generator, not in the output. Run git diff --stat after every
CubeMX generate.

**Next:** Car test. Power bank, phone GPS logger, drive a loop, overlay the
tracks and compare altitude. Then update README and the technical notes, and
the resume gets SPI and "validated against GPS ground truth."

---

## 2026-12-01 — SD card fully initialised, barometer "death" was a solder joint

**Did:** Finished the SD card SPI driver from the spec: CMD8 voltage check,
ACMD41 init loop, CMD58 for block addressing, CMD9 CSD parse for capacity, then
CMD17/CMD24 single-block read and write. Self test reads block 0 and checks the
55 AA boot signature, then writes a pattern to the last block and reads it back.
32 GB SDHC card: all steps pass, 0 of 512 bytes mismatched. Bus runs at 351 kHz
for init and 2.8 MHz after. Also hardened bmp581.c: soft reset at init, config
write verified by read-back, readings outside 300 to 1250 hPa rejected instead
of being turned into a fake altitude.

**Broke:** The barometer had been frozen at -2190.75 m since Thanksgiving. Chip
ID read fine, config writes read back fine, soft reset and power cycle changed
nothing, so I concluded the sensor die was dead and nearly ordered a new one.
Reflowed the header first because the LED flickered when touched. Sensor came
straight back. A high-resistance VIN or GND joint fed enough current for the
LED and the I2C interface but not for the measurement core: STATUS core_rdy
stayed 0 and the data registers never left their reset value. Also: ACMD41
timed out at 1 s when polled back to back, then succeeded in 220 ms once I put
10 ms between tries. The card was busy answering instead of initialising. And
a wire into the empty row next to 5 V cost twenty minutes of "no card"
(CMD0 = 0xFF).

**Learned:** "Digital works, analog dead" on a sensor is a supply problem until
proven otherwise, even with the power LED lit. Check the joints before blaming
the silicon. Read the datasheet's status bits before asserting what they mean
(I printed a crack_test flag that doesn't mean what I said). Give an SD card
breathing room during ACMD41. And on a breadboard, "the row next to the right
one" is the most common fault there is.

**Next:** FatFs on top of sd_read_block / sd_write_block, log telemetry to CSV
at 10 Hz with a sync every second, watch the overrun counter. Then the car test.

---

## 2026-11-24 — Magnetometer moved to bypass mode, SD breakout wired

**Did:** Soldered headers on the Adafruit microSD breakout, wired it to SPI1 (D13/D12/D11,
CS on D10/PB6), enabled SPI1 in CubeMX and confirmed the regenerated build still brought
up every sensor. Then spent the rest of the night on the magnetometer, which had started
failing at boot. Final fix: stop using the ICM-20948's internal I2C master entirely. Set
BYPASS_EN so the AK09916 appears on the main bus at 0x0C and read it directly with a
9-byte I2C read from ST1 through ST2. Heading now updates on every 10 Hz telemetry line.

**Broke:** AK09916 init failed on every button reset but worked after a programmer flash,
six fails in a row. First theory was the usual one: long jumpers, bad contact. Wrong, and
provably wrong: the gyro on the same chip was streaming fine, and the AK09916 is a second
die inside the ICM-20948 package, so no wire on the breadboard touches its bus. Second
theory was a warm-reset race: the ICM master still polling the mag when DEVICE_RESET hits.
Added a clean master shutdown before reset. Still failed. Added a diagnostic that reads
I2C_MST_STATUS on failure: WIA=0x00, status 0x00, no NACK, no arbitration loss. Rewrote
the single-register path to use SLV4 with its DONE flag and reset-and-retry ten times, the
way SparkFun's driver does it. TIMEOUT after 10 tries. The master was not completing a
single transaction. My first attempt at a fix also added 80 ms of blocking delays to the
runtime re-arm, which showed up immediately as 8 overruns every 2 s. Reverted to a
non-blocking state machine before moving on.

**Learned:** The breadboard theory in the README was wrong and I had been repeating it
for two months. Instrument before you rewire: one printf of a status register did more
than an hour of guessing. The old master path was also quietly bad even when it worked,
delivering a fresh sample about once a second instead of 100 Hz; that showed up as $HDG
printing at 1 Hz, which I had never questioned. And the overrun counter earned its keep
again, catching my own regression within seconds.

**Next:** sd.c: CMD0 handshake, then CMD8/ACMD41/CMD58, block read/write, FatFs. Fix the
README and technical notes where they blame signal integrity for the mag.

---

## 2026-09-04 — Altitude fusion, demo video, Phase 2 complete

**Did:** Implemented barometer/GPS altitude fusion as a second complementary filter. The
barometer supplies fast, precise motion; a slowly-corrected offset (0.001 per sample at
10 Hz, roughly a 100 s time constant) anchors it to GPS altitude. Aligned once on first
fix, then tracked. Verified outdoors: GPS altitude wandered 31.1 to 31.2 m while the fused
value held 32.54 to 32.60 m, a 6 cm spread. Recorded the ground-station demo video.
Rewrote the README with measured performance and Phase 2 marked complete.

**Broke:** First attempt pasted the fusion block outside the 10 Hz scope, referencing
variables that only exist inside it. Second attempt nested the new block inside the old
one, producing two `static uint8_t div10` declarations. Both were paste-placement errors,
not logic errors.

**Learned:** The two filters have very different time constants for a reason. Attitude
uses 0.49 s because accelerometer noise is fast and gyro drift is slow. Altitude uses
about 100 s because GPS noise lives on a timescale of seconds while barometric weather
drift lives on tens of minutes. Setting the crossover between the two noise regimes is the
whole design decision. Also: raw barometric altitude read 47 m, 24 m, then 17 m across
three days in the same apartment. That is 30 m of apparent altitude from pressure systems,
which is why an unfused barometer cannot be an absolute altitude reference.

**Next:** MicroSD logging over SPI with FATFS once the breakout arrives. Then the car test
against phone-GPS ground truth. Then KiCad.

---

## 2026-08-28 — NMEA GGA parser with host-side test suite

**Did:** Wrote `gps_parse.c`: a field-walker, degrees-minutes to decimal-degrees
conversion, hemisphere sign handling, empty-field guards, and XOR checksum validation.
Built a host-side test harness (`nmeatest.c`) that runs on the Mac with `gcc`, using five
real sentences captured from the hardware including a no-fix sentence, a wrong sentence
type, and a deliberately corrupted checksum. All tests passed before the parser ever
touched the board. Wired it into the firmware, which now emits `$POS,lat,lon,alt,sats`
lines from a real fix. Ordered microSD breakout and card.

**Broke:** Replacing the raw `GPS:` print with the parsed version removed the only way to
tell "sentences arriving, no fix" apart from "no sentences at all." Added a `$POS,nofix`
branch so silence became informative. Also hit the `cmake: command not found` problem;
the VS Code extension bundles its own CMake that is not on PATH. Fixed with `brew install
cmake`.

**Learned:** Pure-logic modules should be developed and tested on the host where the
edit-run cycle is one second, not a build-flash-connect-reset cycle. This is how real
firmware teams structure code. Also: NMEA packs coordinates as degrees+minutes in one
number, and latitude uses two degree digits while longitude uses three. That asymmetry is
the classic parsing bug.

**Next:** Altitude fusion, which now has all its inputs available.

---

## 2026-08-27 — Gyro bias calibration and I2C bus recovery

**Did:** Added startup gyro bias calibration: 200 samples averaged over one second with
the board still, then subtracted from every reading. Measured bias came out at x 2.161,
y 0.149 deg/s. Fused roll settled to 0.20 to 0.25 deg where it had sat at +1.3 deg before.
Added an I2C bus-recovery routine that runs before peripheral init: drives SCL as GPIO,
issues nine clock pulses, then a manual STOP. Pressing RESET repeatedly now brings both
sensors back every time.

**Broke:** Pressing RESET mid-session had killed the I2C bus three separate times: scan
found 0 devices, both sensors FAILED, and overruns exploded (1128 of 1729 ticks) because
each failed read blocked for its full 100 ms timeout. Cause: RESET restarts the STM32 but
not the sensors, so a sensor left mid-transaction holds SDA low forever and the master
cannot generate a START.

**Learned:** The residual attitude error before calibration was predictable from theory:
gyro bias times filter time constant = 2.13 deg/s x 0.49 s = 1.04 deg predicted, 0.98 deg
observed. The hardware agreed with the math to within 6%. Also: a stationary alignment
period at startup is a real operational constraint, and it is the same reason an aircraft
INS needs to sit still before taxi.

**Next:** NMEA parsing, then altitude fusion.

---

## 2026-08-26 (evening) — Fixed-rate loop, attitude fusion, ground station

**Did:** Replaced `HAL_Delay(500)` with a TIM2 hardware timer at exactly 100 Hz (84 MHz /
8400 / 100). The loop now runs on a flag set by the timer ISR, counts its own overruns,
and decouples rates: IMU at 100 Hz, telemetry at 10 Hz, health line at 1 Hz. Verified
ticks climbing by exactly 100 per second with zero overruns. Then built attitude
estimation in three deliberate stages. Stage 1, accelerometer only: correct and stable on
a still desk, catastrophic during motion (consecutive samples 100 ms apart showed an 83.6
deg jump, an implied 836 deg/s that never happened). Stage 2, gyro only: silky through
motion, but drifted perfectly linearly to 128.2 deg in 60 seconds while motionless (2.14
deg/s, matching the bias measured weeks earlier). Stage 3, complementary filter at
0.98/0.02: held within 0.08 deg over a minute while the gyro-only estimate went to 117
deg, and traced a smooth curve through an aggressive shake while the accelerometer thrashed
between +91 and -18 deg on consecutive samples. Then wrote the Python ground station:
firmware emits `$TLM,roll,pitch,alt` at 10 Hz; `horizon.py` reads it over pyserial and
draws an artificial horizon in pygame.

**Broke:** The board was running stale firmware for a while: exactly two prints per second
is the signature of `HAL_Delay(500)`, and it took a moment to recognize that the new code
had been built but not flashed. Also: `pip install` hit PEP 668 "externally managed
environment" on Homebrew Python. Fixed with a virtual environment, which is the right
answer anyway.

**Learned:** Every line of fusion math depends on `dt` being exact, not approximate. With
`HAL_Delay` the real interval was 500 ms plus however long the sensor reads and printfs
took, which varies. Integrating with a wrong `dt` accumulates error forever. Also: seeing
each sensor fail on its own before fusing them is what makes the filter feel inevitable
rather than magic. The accelerometer and gyro have exactly complementary failure modes.

**Next:** Bias calibration to remove the 1 deg residual. Bus recovery for the reset
problem.

---

## 2026-08-26 (day) — GPS first fix, driver refactor, race condition

**Did:** Took the board outside and got the first satellite fix: `$GNGGA` with fix
quality 1, five satellites, real coordinates, and the date field reading 260826 downloaded
from orbit. Both `$GP` and `$GL` sentences present, confirming the dual-constellation
PA1616D. Refactored `main.c` into modular drivers: `bmp581.c`, `icm20948.c`, `gps.c`,
each with its own header and a small init/read API. Behavior byte-for-byte identical
before and after, which is the definition of a successful refactor.

**Broke:** After the refactor, GPS lines printed empty. Root cause was a race condition:
`gps_get_sentence()` cleared the ready flag and handed main a pointer to the shared
buffer, then `printf` read it slowly while the ISR overwrote it. Fixed by copying the
sentence out inside a `__disable_irq()` critical section. Then a second bug appeared that
looked like GPS reboots (`$PMTK011` startup messages, concatenated fragments) and was
diagnosed as power sag. It was actually tio launched without `-b 115200`, decoding the
stream at the wrong baud rate. The garbage was a measurement artifact.

**Learned:** `volatile` stops the compiler from optimizing away reads; it does nothing to
stop an interrupt from firing mid-operation. Shared state between an ISR and the main loop
needs both `volatile` and a critical section. And the bigger lesson: verify the
measurement tool before diagnosing the system. I spent a round diagnosing a hardware fault
that was a terminal misconfiguration. Also added `HAL_UART_ErrorCallback` because a single
overrun or framing error otherwise stalls interrupt reception permanently.

**Next:** Fixed-rate timing, then fusion.

---

## 2026-08-25 — GPS soldered and wired, first NMEA text

**Did:** Soldered headers on the Ultimate GPS (nine pins, cleaner joints than the first two
boards). Wired VIN to 3V3, GND, and the TX/RX crossover to D2/D8 (USART1 on PA10/PA9).
Enabled USART1 at 9600 baud in CubeMX. First version polled the UART with a blocking read
and got truncated `GPS: $` fragments because the loop was asleep most of the time.
Replaced with interrupt-driven reception: a one-byte ISR assembles lines and re-arms itself
after every byte. Full `$GNGGA` sentences immediately.

**Broke:** The polling approach dropped most of every sentence. Not a wiring problem; the
main loop simply was not listening when bytes arrived.

**Learned:** UART TX and RX cross over: the GPS's transmit goes to the STM32's receive.
Wiring them straight across fails silently with no error. Also: interrupt-driven reception
is the only correct approach for asynchronous serial data. Polling works in a tutorial and
fails the moment the main loop has other work to do.

**Next:** Get a fix outdoors. Refactor the growing `main.c`.

---

## 2026-08-20 — ICM-20948 bring-up: two sensors on one bus

**Did:** Soldered the ICM-20948 (two header rows, straddling the breadboard center
channel). Wired VIN/GND/SCL/SDA into the same rows the barometer already occupies. Scan
found two devices: 0x47 and 0x69. WHO_AM_I read 0xEA. Wrote the init sequence: device
reset, clear sleep mode, enable all six axes, then bank-switch to bank 2 for gyro (+/-250
dps) and accel (+/-2 g) config, and back to bank 0 for reading. Burst-read twelve bytes
from 0x2D. Flat on the desk: Z reads 1.02 g, X and Y near zero, gyro shows about 1.9 deg/s
of X bias at rest. Tilt test through all orientations: gravity magnitude stayed 1.02 to
1.07 across every orientation, confirming consistent calibration on all three axes.

**Broke:** Nothing on the bus. But the tilt-test data captured the accelerometer being
corrupted by hand motion: magnitude drifted off 1.0 g during fast movement because it
measures gravity plus acceleration and cannot separate them.

**Learned:** The ICM-20948 has more registers than fit in its address space, so it uses
banks: write to 0x7F to select which set of registers is visible. Also: this chip sends
data big-endian (high byte first), the opposite of the BMP581. Getting endianness backwards
produces plausible-looking garbage. And the measured gyro bias is the whole reason a
Kalman or complementary filter exists: integrating 1.9 deg/s naively gives 114 deg of error
per minute.

**Next:** GPS, the last Phase 1 sensor.

---

## 2026-08-18 — BMP581 live readings, first real instrument

**Did:** Configured the BMP581: wrote 0x60 to OSR_CONFIG (pressure enabled, 16x
oversampling) and 0x5D to ODR_CONFIG (normal mode, 10 Hz). Burst-read six bytes from
0x1D: temperature is bytes 0 to 2 divided by 65536, pressure is bytes 3 to 5 divided by
64. Converted pressure to altitude with the standard atmosphere formula. Measured the noise
floor: 0.8 Pa peak-to-peak, about 7 cm of altitude. Lifted the board 80 cm by hand: 9.6 Pa
swing, a clean rise and return, signal-to-noise about 12:1.

**Broke:** The first build printed blank floats because the default newlib-nano printf has
no float support. Fixed with `target_link_options(... -u _printf_float)` in CMakeLists.
This one bites everybody once.

**Learned:** The barometer is a genuine instrument: 7 cm resolution, sub-second response,
returns to its starting value after a round trip. But its absolute value depends on a
sea-level pressure assumption that today's weather does not match, so only the change is
trustworthy. That is the seed of the altitude-fusion argument.

**Next:** The IMU.

---

## 2026-08-18 — First sensor on the bus

**Did:** Soldered headers on the BMP581 (first solder joints ever). Wired VIN to 3V3, GND,
SCL to D15 (PB8), SDA to D14 (PB9). Scan reported `answered: 0x47`. Read register 0x01
and got 0x50, matching the chip ID from the datasheet homework. Both numbers predicted in
advance from the datasheet, both confirmed by the hardware.

**Broke:** Pressed the board into the breadboard by the PCB instead of the header spacer,
and two pins popped loose through the plastic. The joints that failed were the skimpy ones.
Resoldered with more dwell time. Also initially soldered with peaks instead of cones (iron
pulled away too fast); reflowed.

**Learned:** Press on the black plastic spacer, not the board. Solder joints should be
small shiny cones that flow onto both pad and pin; dull grey beads sitting on top are cold
joints. And the address (0x47, where it lives on the bus) and the chip ID (0x50, what it
is, in register 0x01) are two different numbers with two different jobs.

**Next:** Configure it and read pressure.

---

## 2026-08-13 — First hardware bring-up

**Did:** Parts arrived. Plugged in the Nucleo, flashed with `STM32_Programmer_CLI`,
connected with a serial terminal. Got the LED blinking and the boot banner over the
ST-LINK virtual COM port. I2C scan correctly reported 0 devices with nothing wired.

**Broke:** Almost everything, in sequence. The blink code had been sitting between `USER
CODE END WHILE` and `USER CODE BEGIN 3`, which is outside the protected region, and CubeMX
deleted it on regenerate. The printf and scanner paste-ins had never been saved. CubeMX
had dropped the PA5 LED config, so `LD2_Pin` no longer existed; switched to the BSP's
`BSP_LED_Init/Toggle(LED2)`. Flashed the stale binary twice before noticing the identical
9.47 KB size. Closed a `screen` window instead of quitting it, which left an orphan holding
the serial port ("Resource busy"). Switched to `tio`.

**Learned:** The USER CODE markers are not a suggestion. Rebuild before flashing, and
check the reported size. "Undefined reference" at link time means a source file is missing
from the build, not that the code is wrong. And one serial program at a time.

**Next:** Solder the barometer.

---

## 2026-07-17 — printf and I2C scanner, pre-written before hardware

**Did:** Enabled USART2 (115200 8N1, routed over the ST-LINK VCP) and I2C1 (PB8/PB9) in
CubeMX. Retargeted `printf` to the UART via `_write`. Wrote the boot banner and an I2C
bus scanner that knocks on 0x08 to 0x77 and reports every device that ACKs. Clean build.
Flash grew from 7.1 KB to 9.7 KB, the cost of printf formatting plus the UART and I2C
drivers.

**Broke:** USART2 came up disabled in the .ioc and had to be enabled by hand. CubeMX's
recent-projects entry pointed at a stale path after the project moved into the repo.

**Learned:** Peripheral hardware ships disabled; CubeMX pin config plus generate is what
turns it on, and the matching HAL driver files only compile once the peripheral is enabled.
Also: the scan runs 0x08 to 0x77 because the protocol reserves the first and last eight
addresses, and `addr << 1` makes room for the read/write bit.

**Next:** Wait for parts.

---

## 2026-07-13 — Toolchain complete, first clean build

**Did:** Installed the current STM32CubeCLT after the VS Code bundle manager came up empty
on the compiler. First clean build of the generated F446RE project: flash 7.1 KB, RAM 1.6
KB. Added an LED blink between the USER CODE markers.

**Broke:** ST's site search served a three-year-old x86 CubeCLT (v1.13, 2023). Gatekeeper
blocked the .pkg. Then the disk hit 100% full mid-build (ENOSPC): macOS had reported 188
GB available, but that counted purgeable space; `df` showed 117 MB. The real culprit was
about 50 GB of security-class ISOs in Downloads, not the ST tools. Also discovered VS Code
itself was running from Downloads and had to be moved to Applications.

**Learned:** Get ST tools from product pages, not site search. Restart VS Code after any
PATH change. `df -h /` shows the truth about disk space at write time.

**Next:** Pre-write bring-up firmware while parts ship.

---

## 2026-07-03 — Day 0

**Did:** Ordered Phase 1 parts. Set up the toolchain on macOS and verified a clean build
of a generated NUCLEO-F446RE project. Created this repo.

**Broke:** Original plan was STM32CubeIDE, but on Apple Silicon it runs x86 under Rosetta,
and current macOS 26 builds hit a known Eclipse text-selection bug ST lists as unsupported.
Switched to ST's VS Code flow: STM32Cube extension pack plus standalone STM32CubeMX for
peripheral config and CMake project generation.

**Learned:** Check the host-OS support notes before committing to a toolchain. ST's
ecosystem is mid-migration from Eclipse to VS Code, and the VS Code path is the supported
one on this hardware. Also: the BMP390 was unavailable everywhere, so the BMP581 (newer,
higher precision, same interface) was substituted. Supply-chain substitution with an
equivalent part is a routine engineering event.

**Next:** Generate the CMake project, get a clean build, push. When parts arrive: blink,
printf, I2C scan.
