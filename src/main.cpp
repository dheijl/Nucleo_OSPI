// OCTOSPI controller for the Alchitry Au octal SPI test (FPGA side:
// AlchitryAuTests/nucleo_ospi). The octal follow-up to Nucleo_SPI.
//
// Loop: wait for DRQ from the Au, read 196 bytes from the Au (READ command),
// then write the "quick brown fox" text to the Au (WRITE command), and print
// what was sent and received as "TX: <hex>" / "RX: <hex>" lines on Serial (the
// ST-LINK virtual COM port, 115200 baud).
//
// Transaction format (README.md, "Transaction format"): the instruction is
// always 8 cycles on IO0, and the opcode tells the Au how many lines the data
// uses (the usual flash opcodes for 1-1-1, 1-1-4 and 1-1-8). Reads have 8
// dummy cycles: the Au design has that number built in (DUMMY in
// alchitry_top.sv), so d<n> with another value shifts the read data.
//
// Serial commands (end with a newline):
//   f<MHz>   set CLK, e.g. "f50" (whole MHz, 2..MAX_CLK_MHZ)
//   l<n>     data bus width: l1, l4 or l8 (the instruction is always 1 line)
//   d<n>     dummy cycles before the read data, 0..31. Must equal DUMMY
//            in the Au's alchitry_top.sv (8, allowed 2..15; changing it
//            there needs a rebuild and reflash), or every READ is shifted.
//   s<n>     sample shift: s0 = none, s1 = half a cycle later
//   y<n>     delay block: y0 = bypassed, y1..y128 = sample later by tap 1
//            with unit delay n-1, not calibrated (see dlyb_init)
//   t        do one transaction now, without waiting for DRQ (scope checks)
//   ?        print the current settings
//
// Loopback test (loop_test.py in the Au project drives it):
//   r<n>     run n loopback transfers (r0 = until stopped): each writes
//            pseudo-random data to the Au with a loop write (opcode + 0x10),
//            reads it back with a loop read and compares. Any character
//            received stops the run. Prints only errors, a progress line
//            per second and a summary (see loop_run for the format).
//   n<n>     bytes per loopback transfer, 1..256 (default 256)
//   z<n>     seed for the loopback data (default 1); transfer i of a run
//            gets the same data for the same seed and length
//   v<n>     v1: after each loopback error also print the bytes read, the
//            bytes written and those of a second read (hex), v0 = off
//
// CLK: OCTOSPI1's kernel clock comes from PLL2R at 2 x CLK, and the OCTOSPI
// prescaler divides it by 2, so any whole MHz is possible (the same trick as
// PLL3 for SPI1 in Nucleo_SPI). PLL2 also feeds SDMMC, which is not used here.

//  A few things to look at:
//
// IO2 is on PF7 (CN9-26), not PE2: on PE2 (CN9-14) IO2 alone read the
// previous bit at 100 MHz (2026-12-04), and PE2 also runs to CN10-25 and
// CN11-46 (README.md, "IO2: PF7, not PE2").
// OCTOSPI kernel clock : the highest allowed value(2 × CLK) is still unchecked in RM0468, 
// so don't go near the 140 MHz cap until that's confirmed.
// Sample shift: the Au changes read data on the falling CLK edge. Without
// sample shift (s0) it is sampled half a cycle later, which limits CLK to
// about 48 MHz (Au timing analysis, slow corner); s1 gives it a full cycle,
// about 97 MHz.

#include <Arduino.h>
#include "stm32h7xx_ll_delayblock.h"

#define DEBUG

//
// AU IS WIRED TO OCTOSPIM PORT 1, mostly on Zio connector CN10 (README.md)
//
//    NCS  PG6   CN10-13  AF10
//    CLK  PF10  CN9-11   AF9   (A5; PB2 stays free for DQS)
//    IO0  PD11  CN10-23  AF9
//    IO1  PD12  CN10-21  AF9
//    IO2  PF7   CN9-26   AF10  (or CN11-11; was PE2 / CN9-14, see README.md)
//    IO3  PD13  CN10-19  AF9
//    IO4  PE7   CN10-20  AF10
//    IO5  PE8   CN10-18  AF10
//    IO6  PE9   CN10-4   AF10
//    IO7  PE10  CN10-24  AF10
//    DRQ  PE14  CN10-8   GPIO input
//    GND        CN10-5, 17, 22, 27
//
// In 1-line mode IO0 is the controller's output (like MOSI) and IO1 its
// input (like MISO). In 4-line mode only IO0..IO3 are used.
//
constexpr uint32_t PIN_AU_DRQ = PE14;

struct OspiPin {
  GPIO_TypeDef* port;
  uint16_t pin;
  uint8_t af;
  uint32_t pull;
};

// Weak pull-ups on NCS and the data lines keep them defined while nobody
// drives them (bus turnaround, Au not connected), as the core's pin map does.
static const OspiPin ospi_pins[] = {
  { GPIOG, GPIO_PIN_6, GPIO_AF10_OCTOSPIM_P1, GPIO_PULLUP }, // NCS
  { GPIOF, GPIO_PIN_10, GPIO_AF9_OCTOSPIM_P1, GPIO_NOPULL }, // CLK
  { GPIOD, GPIO_PIN_11, GPIO_AF9_OCTOSPIM_P1, GPIO_PULLUP }, // IO0
  { GPIOD, GPIO_PIN_12, GPIO_AF9_OCTOSPIM_P1, GPIO_PULLUP }, // IO1
  { GPIOF, GPIO_PIN_7, GPIO_AF10_OCTOSPIM_P1, GPIO_PULLUP }, // IO2 (PF7; PE2 was late at 100 MHz)
  { GPIOD, GPIO_PIN_13, GPIO_AF9_OCTOSPIM_P1, GPIO_PULLUP }, // IO3
  { GPIOE, GPIO_PIN_7, GPIO_AF10_OCTOSPIM_P1, GPIO_PULLUP }, // IO4
  { GPIOE, GPIO_PIN_8, GPIO_AF10_OCTOSPIM_P1, GPIO_PULLUP }, // IO5
  { GPIOE, GPIO_PIN_9, GPIO_AF10_OCTOSPIM_P1, GPIO_PULLUP }, // IO6
  { GPIOE, GPIO_PIN_10, GPIO_AF10_OCTOSPIM_P1, GPIO_PULLUP }, // IO7
};

// Bring-up starts slow (README.md, "Bring-up order").
constexpr uint32_t START_CLK_MHZ = 10;
// DS13313 Table 76: SDR, 2.7..3.6 V, 20 pF load. The kernel clock is 2 x CLK;
// check the highest OCTOSPI kernel clock in RM0468 before going near this.
constexpr uint32_t MAX_CLK_MHZ = 140;

// Transaction format: 8-bit instruction on 1 line, no address, dummy cycles
// only before read data, data on `lines` lines. The opcode gives the width.
//                    1 line  4 lines  8 lines
// write (-> Au)       0x02    0x32     0x82
// read  (Au ->)       0x03    0x6B     0x8B  (see write_op/read_op)
constexpr uint32_t START_LINES = 1;
constexpr uint32_t START_DUMMY = 8; // = DUMMY in the Au's alchitry_top.sv

constexpr uint32_t OSPI_TIMEOUT_MS = 100;

static OSPI_HandleTypeDef hospi;
static uint32_t clk_mhz = 0;
static uint32_t lines = START_LINES;
static uint32_t dummy = START_DUMMY;
static bool sample_shift = false;
// Delay block (DLYB) on the sampling clock. At 97-100 MHz IO2 alone was late
// (Au README, "IO2 was the slow line"); delaying the sampling a little helps
// it, at the cost of hold margin on all lines. 0 = bypassed.
static uint32_t dly_setting = 0; // y<n>: 0 = bypassed, else unit delay n-1 on tap 1

static uint8_t write_op()
{
  return lines == 8 ? 0x82 : lines == 4 ? 0x32 : 0x02;
}
static uint8_t read_op()
{
  return lines == 8 ? 0x8B : lines == 4 ? 0x6B : 0x03;
}

const char* tqbf =
"the quick brown fox jumps over the lazy dog0123456789THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG\r\n\
the quick brown fox jumps over the lazy dog0123456789THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG\r\n";

static uint8_t txbuf[256];
static uint8_t rxbuf[256];
static uint8_t rxbuf2[256]; // loopback: second read after an error

// loopback test settings (n, z, v)
static uint32_t loop_len = 256;
static uint32_t loop_seed = 1;
static bool loop_dump = false;

static void init_pins();
static bool set_clk(uint32_t mhz);
static bool ospi_init();
static bool dlyb_init();
static bool ospi_cmd(uint8_t op, uint32_t ndummy, uint32_t nbytes);
static void transaction();
static void print_settings();
static bool wait_sdata();
static bool poll_commands();
static void loop_run(uint32_t count);
static void print_hex(uint8_t x);

void setup()
{
  Serial.begin(115200);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  pinMode(PIN_AU_DRQ, INPUT_PULLDOWN); // idle (waiting) when the Au is not connected
  Serial.println("Nucleo_OSPI: AU on OCTOSPI1, OCTOSPIM port 1");
  init_pins();
  if (!set_clk(START_CLK_MHZ)) {
    Serial.println("OCTOSPI setup failed");
    digitalWrite(LED_RED, HIGH);
  }
}

void loop()
{
  // wait for data ready from the Au, or a 't' command
  wait_sdata();
  transaction();
}

// One exchange: read the Au's data, then send the fox text.
static void transaction()
{
  size_t count = strlen(tqbf);
  memset(txbuf, 0xff, sizeof(txbuf));
  memcpy(txbuf, tqbf, count);
  memset(rxbuf, 0, sizeof(rxbuf));
#ifdef DEBUG
  Serial.print("TX: ");
  for (size_t i = 0; i < count; i++) {
    print_hex(txbuf[i]);
  }
  Serial.println();
#endif
  auto st = micros();
  bool ok = ospi_cmd(read_op(), dummy, count)
    && HAL_OSPI_Receive(&hospi, rxbuf, OSPI_TIMEOUT_MS) == HAL_OK
    && ospi_cmd(write_op(), 0, count)
    && HAL_OSPI_Transmit(&hospi, txbuf, OSPI_TIMEOUT_MS) == HAL_OK;
  auto et = micros();
  digitalToggle(LED_GREEN);
  if (!ok) {
    // 1 = timeout, 2 = transfer, 0x10 = invalid sequence (driver still busy)
    Serial.println("OCTOSPI transfer failed, HAL error 0x" + String(HAL_OSPI_GetError(&hospi), HEX));
    // Without this the driver stays busy after a timeout and refuses every
    // later transfer with error 0x10.
    HAL_OSPI_Abort(&hospi);
    digitalWrite(LED_RED, HIGH);
    return;
  }
  digitalWrite(LED_RED, LOW);
#ifdef DEBUG
  Serial.print("RX: ");
  for (size_t i = 0; i < count; i++) {
    print_hex(rxbuf[i]);
  }
  Serial.println();
#endif
  auto tt = et - st;
  Serial.println("Elapsed: " + String(tt) + " micros for " + String(2 * count) + " bytes, per byte: " + String((float)tt / (float)(2 * count), 3) + " micros");
}

// ------------------------------------------------------------- loopback test
// The Au's loop opcodes (its normal opcode + 0x10): a loop write stores the
// data like a write but doesn't echo it to the serial port or touch DRQ; a
// loop read returns what the last write stored.

static bool loop_write(uint8_t* data, uint32_t n)
{
  return ospi_cmd(write_op() + 0x10, 0, n)
    && HAL_OSPI_Transmit(&hospi, data, OSPI_TIMEOUT_MS) == HAL_OK;
}

static bool loop_read(uint8_t* data, uint32_t n)
{
  memset(data, 0, n);
  return ospi_cmd(read_op() + 0x10, dummy, n)
    && HAL_OSPI_Receive(&hospi, data, OSPI_TIMEOUT_MS) == HAL_OK;
}

static uint32_t mix32(uint32_t x)
{
  x ^= x >> 16;
  x *= 0x7feb352dU;
  x ^= x >> 15;
  x *= 0x846ca68bU;
  x ^= x >> 16;
  return x;
}

// the data of transfer i: xorshift32, seeded from loop_seed and i
static void loop_data(uint32_t i, uint8_t* p, uint32_t n)
{
  uint32_t s = mix32(loop_seed * 0x9E3779B9U + i);
  if (s == 0) {
    s = 1;
  }
  for (uint32_t k = 0; k < n; k += 4) {
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    for (uint32_t b = 0; b < 4 && k + b < n; b++) {
      p[k + b] = s >> (8 * b);
    }
  }
}

static void print_bytes(const char* prefix, const uint8_t* p, uint32_t n)
{
  Serial.print(prefix);
  for (uint32_t k = 0; k < n; k++) {
    print_hex(p[k]);
  }
  Serial.println();
}

// One error line:
//   ERR <i> <kind>: <bad> bytes wrong (<first>..<last>), byte <first> got xx want yy, bits xx[, <shape>]
// bits: all bits that were wrong in any byte, ORed (8 lines: bit n = IOn).
static void loop_report(uint32_t i, const char* kind, const uint8_t* got, const uint8_t* want, uint32_t n)
{
  uint32_t first = n, last = 0, bad = 0;
  uint8_t bits = 0;
  for (uint32_t k = 0; k < n; k++) {
    if (got[k] != want[k]) {
      if (first == n) {
        first = k;
      }
      last = k;
      bad++;
      bits |= got[k] ^ want[k];
    }
  }
  if (bad == 0) {
    return;
  }
  bool all_ff = true, late = first > 0, early = true;
  for (uint32_t k = first; k < n; k++) {
    all_ff = all_ff && got[k] == 0xFF;
    late = late && got[k] == want[k - 1];
    early = early && (k + 1 >= n || got[k] == want[k + 1]);
  }
  Serial.print("ERR " + String(i) + " " + kind + ": " + String(bad) + " bytes wrong (" + String(first) + ".." + String(last) + "), byte " + String(first) + " got ");
  print_hex(got[first]);
  Serial.print(" want ");
  print_hex(want[first]);
  Serial.print(", bits ");
  print_hex(bits);
  if (bad > 1) {
    Serial.print(all_ff ? ", all FF from there on" : late ? ", one byte late from there on" : early ? ", one byte early from there on" : "");
  }
  Serial.println();
}

// Run `count` loopback transfers (0 = until a character arrives). Output:
//   LOOP: <count> transfers of <n> bytes, seed <seed>, <lines> line(s)
//   ERR ...        per bad transfer, see loop_report; kind is
//                    READ   the first read was wrong, a second read was right
//                    WRITE  both reads returned the same wrong data: the Au
//                           stored it wrong, or a read error that repeats
//                           exactly with the same data (common on hardware:
//                           a hint, not proof)
//                    READ2  both reads wrong, differently
//                    XFER   the OCTOSPI transfer itself failed (HAL error)
//   GOT:/WANT:/AGAIN: <hex>   with v1, after each ERR line
//   PROG <done> <errors> <ms>  about once a second
//   END <done> <errors> read <n> write <n> read2 <n> xfer <n> ms <ms>[ stopped]
static void loop_run(uint32_t count)
{
  const uint32_t n = loop_len;
  Serial.println("LOOP: " + (count ? String(count) : String("until stopped,")) + " transfers of " + String(n) + " bytes, seed " + String(loop_seed) + ", " + String(lines) + " line(s)");
  digitalWrite(LED_RED, LOW);
  uint32_t errors = 0, n_read = 0, n_write = 0, n_read2 = 0, n_xfer = 0;
  uint32_t done = 0;
  bool stopped = false;
  uint32_t t0 = millis();
  uint32_t t_prog = t0;
  for (uint32_t i = 0; count == 0 || i < count; i++) {
    if (Serial.available()) {
      while (Serial.available()) {
        Serial.read();
      }
      stopped = true;
      break;
    }
    loop_data(i, txbuf, n);
    bool ok = loop_write(txbuf, n) && loop_read(rxbuf, n);
    if (!ok) {
      Serial.println("ERR " + String(i) + " XFER: HAL error 0x" + String(HAL_OSPI_GetError(&hospi), HEX));
      HAL_OSPI_Abort(&hospi);
      n_xfer++;
      errors++;
      digitalWrite(LED_RED, HIGH);
    }
    else if (memcmp(rxbuf, txbuf, n) != 0) {
      errors++;
      digitalWrite(LED_RED, HIGH);
      bool ok2 = loop_read(rxbuf2, n);
      if (!ok2) {
        HAL_OSPI_Abort(&hospi);
      }
      const char* kind;
      if (ok2 && memcmp(rxbuf2, txbuf, n) == 0) {
        kind = "READ";
        n_read++;
      }
      else if (ok2 && memcmp(rxbuf2, rxbuf, n) == 0) {
        kind = "WRITE";
        n_write++;
      }
      else {
        kind = "READ2";
        n_read2++;
      }
      loop_report(i, kind, rxbuf, txbuf, n);
      if (loop_dump) {
        print_bytes("GOT: ", rxbuf, n);
        print_bytes("WANT: ", txbuf, n);
        print_bytes("AGAIN: ", rxbuf2, n);
      }
    }
    done = i + 1;
    uint32_t now = millis();
    if (now - t_prog >= 1000) {
      t_prog = now;
      digitalToggle(LED_GREEN);
      Serial.println("PROG " + String(done) + " " + String(errors) + " " + String(now - t0));
    }
  }
  Serial.println("END " + String(done) + " " + String(errors) + " read " + String(n_read) + " write " + String(n_write) + " read2 " + String(n_read2) + " xfer " + String(n_xfer) + " ms " + String(millis() - t0) + (stopped ? " stopped" : ""));
}

// OCTOSPIM port 1 pins as AF, very high speed. The datasheet's OCTOSPI timings
// assume the I/O compensation cell is on, so turn that on too (it needs CSI).
static void init_pins()
{
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  for (const OspiPin& p : ospi_pins) {
    GPIO_InitTypeDef g = {};
    g.Pin = p.pin;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = p.pull;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = p.af;
    HAL_GPIO_Init(p.port, &g);
  }

  __HAL_RCC_CSI_ENABLE();
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  HAL_EnableCompensationCell();
  uint32_t t0 = millis();
  while (!(SYSCFG->CCCSR & SYSCFG_CCCSR_READY)) {
    if (millis() - t0 > 10) {
      Serial.println("I/O compensation cell not ready");
      break;
    }
  }
}

// Clock OCTOSPI1 from PLL2R = 2 x mhz and (re)start it with prescaler 2.
// PLL2: HSE 8 MHz (from the ST-LINK) / M 4 = 2 MHz reference, VCO = 2 MHz x N
// (kept at 400 MHz or more, well inside the wide VCO range), PLL2R = VCO / R.
static bool set_clk(uint32_t mhz)
{
  if (mhz < 2 || mhz > MAX_CLK_MHZ) {
    Serial.println("CLK must be 2.." + String(MAX_CLK_MHZ) + " MHz");
    return false;
  }
  uint32_t r = (200 + mhz - 1) / mhz; // smallest R with VCO = 2 * mhz * R >= 400 MHz
  uint32_t n = mhz * r;               // VCO = 2 MHz * N

  static bool begun = false;
  if (begun) {
    HAL_OSPI_DeInit(&hospi); // change the kernel clock only while OCTOSPI1 is off
  }

  RCC_PeriphCLKInitTypeDef clk = {};
  clk.PeriphClockSelection = RCC_PERIPHCLK_OSPI;
  clk.OspiClockSelection = RCC_OSPICLKSOURCE_PLL2;
  clk.PLL2.PLL2M = 4;
  clk.PLL2.PLL2N = n;
  clk.PLL2.PLL2P = r; // P (SDMMC) and Q are not used; keep them at 2 x mhz too
  clk.PLL2.PLL2Q = r;
  clk.PLL2.PLL2R = r;
  clk.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_1; // 2..4 MHz reference
  clk.PLL2.PLL2VCOSEL = RCC_PLL2VCOWIDE;
  clk.PLL2.PLL2FRACN = 0;
  bool ok = HAL_RCCEx_PeriphCLKConfig(&clk) == HAL_OK;

  clk_mhz = mhz;
  ok = ospi_init() && ok;
  begun = true;
  print_settings();
  return ok;
}

static bool ospi_init()
{
  __HAL_RCC_OCTOSPIM_CLK_ENABLE();
  __HAL_RCC_OSPI1_CLK_ENABLE();

  hospi.Instance = OCTOSPI1;
  hospi.Init.FifoThreshold = 4;
  hospi.Init.DualQuad = HAL_OSPI_DUALQUAD_DISABLE;
  hospi.Init.MemoryType = HAL_OSPI_MEMTYPE_MICRON;
  hospi.Init.DeviceSize = 32;
  hospi.Init.ChipSelectHighTime = 2;
  hospi.Init.FreeRunningClock = HAL_OSPI_FREERUNCLK_DISABLE;
  hospi.Init.ClockMode = HAL_OSPI_CLOCK_MODE_0; // CLK low while NCS is high
  hospi.Init.WrapSize = HAL_OSPI_WRAP_NOT_SUPPORTED;
  hospi.Init.ClockPrescaler = 2; // kernel clock / 2: 50% duty cycle
  hospi.Init.SampleShifting = sample_shift ? HAL_OSPI_SAMPLE_SHIFTING_HALFCYCLE : HAL_OSPI_SAMPLE_SHIFTING_NONE;
  hospi.Init.DelayHoldQuarterCycle = HAL_OSPI_DHQC_DISABLE;
  hospi.Init.ChipSelectBoundary = 0;
  hospi.Init.DelayBlockBypass = dly_setting ? HAL_OSPI_DELAY_BLOCK_USED : HAL_OSPI_DELAY_BLOCK_BYPASSED;
  hospi.Init.MaxTran = 0;
  hospi.Init.Refresh = 0;
  if (HAL_OSPI_Init(&hospi) != HAL_OK) {
    Serial.println("HAL_OSPI_Init failed");
    return false;
  }

  OSPIM_CfgTypeDef io = {};
  io.ClkPort = 1;
  io.NCSPort = 1;
  io.DQSPort = 0; // no DQS yet; PB2 later
  io.IOLowPort = HAL_OSPIM_IOPORT_1_LOW;
  io.IOHighPort = HAL_OSPIM_IOPORT_1_HIGH;
  io.Req2AckTime = 1;
  if (HAL_OSPIM_Config(&hospi, &io, OSPI_TIMEOUT_MS) != HAL_OK) {
    Serial.println("HAL_OSPIM_Config failed");
    return false;
  }
  return dlyb_init();
}

// Delay block on the sampling clock, set by hand: tap 1 with unit delay
// dly_setting - 1. Its delay is a fixed part (unknown, about 1 ns?) plus the
// unit delay, and grows with dly_setting.
// Calibration (LL DelayBlock_Enable, with the free-running clock on) was
// tried first: at CLK 100 MHz it ended at "1 tap per period, unit 126", so
// the line could only just span one period of its input clock, apparently
// the 200 MHz kernel clock (5 ns), not CLK. Tap 1 at unit 126 is then about
// 5 ns, far more than the fraction of a ns IO2 needs, and reads timed out.
static bool dlyb_init()
{
  if (dly_setting == 0) {
    DelayBlock_Disable(DLYB_OCTOSPI1);
    return true;
  }
  DelayBlock_Configure(DLYB_OCTOSPI1, 1, dly_setting - 1);
  return true;
}

// Send the command phases (instruction, dummy cycles) of one transaction; the
// data phase follows with HAL_OSPI_Transmit or HAL_OSPI_Receive.
static bool ospi_cmd(uint8_t op, uint32_t ndummy, uint32_t nbytes)
{
  uint32_t dmode;
  switch (lines) {
  case 8:
    dmode = HAL_OSPI_DATA_8_LINES;
    break;
  case 4:
    dmode = HAL_OSPI_DATA_4_LINES;
    break;
  default:
    dmode = HAL_OSPI_DATA_1_LINE;
    break;
  }
  OSPI_RegularCmdTypeDef c = {};
  c.OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
  c.FlashId = HAL_OSPI_FLASH_ID_1;
  c.Instruction = op;
  c.InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE; // always: the opcode gives the data width
  c.InstructionSize = HAL_OSPI_INSTRUCTION_8_BITS;
  c.InstructionDtrMode = HAL_OSPI_INSTRUCTION_DTR_DISABLE;
  c.AddressMode = HAL_OSPI_ADDRESS_NONE;
  c.AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
  c.DataMode = dmode;
  c.NbData = nbytes;
  c.DataDtrMode = HAL_OSPI_DATA_DTR_DISABLE;
  c.DummyCycles = ndummy;
  c.DQSMode = HAL_OSPI_DQS_DISABLE;
  c.SIOOMode = HAL_OSPI_SIOO_INST_EVERY_CMD;
  return HAL_OSPI_Command(&hospi, &c, OSPI_TIMEOUT_MS) == HAL_OK;
}

// print the current CLK rate and bus settings
static void print_settings()
{
  PLL2_ClocksTypeDef pll2;
  HAL_RCCEx_GetPLL2ClockFreq(&pll2);
  uint32_t kernel = pll2.PLL2_R_Frequency;
  uint32_t div = (OCTOSPI1->DCR2 & OCTOSPI_DCR2_PRESCALER) + 1;
  Serial.println("CLK: requested " + String(clk_mhz) + " MHz, kernel clock " + String(kernel / 1e6, 3) + " MHz / " + String(div) + " = " + String(kernel / div / 1e6, 3) + " MHz");
  String dly = "bypassed";
  if (dly_setting) {
    dly = "y" + String(dly_setting) + " (tap 1, unit " + String(dly_setting - 1) + ", not calibrated)";
  }
  Serial.println("Bus: " + String(lines) + " line(s), " + String(dummy) + " dummy cycles, sample shift " + (sample_shift ? "half cycle" : "none") + ", delay block " + dly);
  Serial.println("Loop: " + String(loop_len) + " bytes, seed " + String(loop_seed) + ", dump " + (loop_dump ? "on" : "off"));
}

// check commands entered on serial port (see the top of this file);
// returns true when a 't' command asks for a transaction now
static bool poll_commands()
{
  static char line[16];
  static size_t len = 0;
  bool go = false;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') {
      if (len < sizeof(line) - 1) {
        line[len++] = c;
      }
      continue;
    }
    line[len] = 0;
    uint32_t v = strtoul(line + 1, nullptr, 10);
    switch (line[0]) {
    case 'f':
      set_clk(v);
      break;
    case 'l':
      if (v == 1 || v == 4 || v == 8) {
        lines = v;
        print_settings();
      }
      else {
        Serial.println("bus width must be 1, 4 or 8");
      }
      break;
    case 'd':
      if (v <= 31) {
        dummy = v;
        print_settings();
      }
      else {
        Serial.println("dummy cycles must be 0..31");
      }
      break;
    case 's':
      sample_shift = v != 0;
      set_clk(clk_mhz); // re-init with the new sample shift
      break;
    case 'y':
      if (v <= 128) {
        dly_setting = v;
        set_clk(clk_mhz); // re-init with the new delay
      }
      else {
        Serial.println("delay block setting must be 0..128");
      }
      break;
    case 't':
      go = true;
      break;
    case '?':
      print_settings();
      break;
    case 'n':
      if (v >= 1 && v <= 256) {
        loop_len = v;
        print_settings();
      }
      else {
        Serial.println("loop bytes must be 1..256");
      }
      break;
    case 'z':
      loop_seed = v;
      print_settings();
      break;
    case 'v':
      loop_dump = v != 0;
      print_settings();
      break;
    case 'r':
      len = 0;
      loop_run(v);
      continue;
    }
    len = 0;
  }
  return go;
}

// wait for the DRQ line from the AU, or a 't' command;
// returns true if DRQ started the transaction
static bool wait_sdata()
{
  Serial.println("Waiting for AU data ready");
  digitalWrite(LED_YELLOW, HIGH);
  bool drq = true;
  while (digitalRead(PIN_AU_DRQ) == LOW) {
    if (poll_commands()) {
      drq = false;
      break;
    }
  }
  digitalWrite(LED_YELLOW, LOW);
  Serial.println(drq ? "AU data ready" : "Transaction without DRQ");
  return drq;
}

static void print_hex(uint8_t x)
{
  if (x < 16) {
    Serial.print('0');
  }
  Serial.print(x, HEX);
}
