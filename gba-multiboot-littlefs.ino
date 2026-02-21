/*
  LittleFS GBA Multiboot Uploader (Single Game Pak)

  An implementation of uploading a singular multiboot program for the GBA,
  using a Microcontroller as the Master Device (as a Sender) stored via LittleFS.

  The Circuit:
  * SO (GBA Serial Out) = MCU Input (Pull Up)
  * SI (GBA Serial In) = MCU Output
  * SC (GBA Serial Clock)= MCU Output

  Created 21 February 2026
  By DeCoded_Void (https://github.com/DeCoded-Void)
  Modified 21 February 2026
  By DeCoded_Void (https://github.com/DeCoded-Void)

  Protocol reference:
  https://www.problemkaputt.de/gbatek.htm#biosmultibootsinglegamepak
*/

#define DEBUG_PRINTS 0

#include <Arduino.h>
#include <LittleFS.h>
#include <stdint.h>

// User Config
constexpr uint8_t SC_PIN = 3;
constexpr uint8_t SO_PIN = 4;
constexpr uint8_t SI_PIN = 5;
// SD can be left disconnected, floating, or grounded
// GND MUST BE SHARED BETWEEN THE MICROCONTROLLER & GBA

// Transfer Mode, 256Khz, Normal mode
constexpr uint32_t BIT_DELAY_US = 1;
constexpr uint32_t WORD_GAP_US  = 300;

// Slave Target
constexpr uint8_t  SLAVE_BIT    = 2;

#if DEBUG_PRINTS
  #define DBG_BEGIN() do { Serial.begin(115200); while (!Serial) {} } while (0)
  #define DBGLN(x) do { Serial.println(x); } while (0)
#else
  #define DBG_BEGIN() do {} while (0)
  #define DBGLN(x) do {} while (0)
#endif

static inline void gap_word() { if (WORD_GAP_US) delayMicroseconds(WORD_GAP_US); }

static uint32_t exchange32(uint32_t output) {
  uint32_t input = 0;
  for (int i = 31; i >= 0; --i) {
    digitalWrite(SC_PIN, LOW);
    digitalWrite(SI_PIN, (output & (1u << i)) ? HIGH : LOW);
    delayMicroseconds(BIT_DELAY_US);
    digitalWrite(SC_PIN, HIGH);
    input |= (digitalRead(SO_PIN) == HIGH ? 1u : 0u) << i;
    delayMicroseconds(BIT_DELAY_US);
  }
  digitalWrite(SI_PIN, HIGH);
  return input;
}

static inline uint32_t xfer32(uint32_t out32) {
  uint32_t r = exchange32(out32);
  gap_word();
  return r;
}

static inline uint16_t xfer16(uint16_t out16) {
  uint16_t r = (uint16_t)(exchange32((uint32_t)out16) >> 16);
  gap_word();
  return r;
}

static inline void readFill(File &f, uint8_t *buf, size_t n) {
  size_t got = f.read(buf, n);
  for (size_t i = got; i < n; ++i) buf[i] = 0;
}

static bool multiboot_from_file(const char *path) {
  if (!LittleFS.begin()) return false;

  File f = LittleFS.open(path, "r");
  if (!f) return false;

  const uint32_t raw_len = (uint32_t)f.size();
  if (raw_len < 0xC0 || raw_len > 0x40000) return false;

  uint32_t len = (raw_len + 15u) & ~15u;

  // Times  Send   Receive   Expl.
  // 15     6200   720x      Repeat 15 times, if failed: delay 1/16s and restart
  //
  // x = bit 1,2,or 3 set if slave 1,2,or 3
  while (true) {
    uint16_t r = xfer16((uint16_t)(0x6200 | SLAVE_BIT));
    if ((r & 0xFFF0) == 0x7200 && (r & 0x000F) == SLAVE_BIT) break;
    delay(1000 / 16);
  }

  // Times  Send   Receive   Expl.
  // 1      610y   720x      Recognition okay, exchange master/slave info
  if (xfer16((uint16_t)(0x6100 | SLAVE_BIT)) != (uint16_t)(0x7200 | SLAVE_BIT)) return false;

  // Times  Send   Receive   Expl.
  // 60h    xxxx   NN0x      Transfer C0h bytes header data in units of 16bits
  //
  // xxxx = header data, transferred in 16bit (!) units (even in 32bit normal mode)
  for (uint32_t i = 0; i < 0xC0; i += 2) {
    uint8_t b[2];
    readFill(f, b, 2);
    uint16_t w = (uint16_t)b[0] | ((uint16_t)b[1] << 8);
    uint16_t r = xfer16(w);
    uint8_t expectedNN = (uint8_t)((0xC0 - i) / 2);
    if (((r >> 8) & 0xFF) != expectedNN) return false;
    if ((r & 0xFF) != SLAVE_BIT) return false;
  }

  // Times  Send   Receive   Expl.
  // 1      6200   000x      Transfer of header data completed
  //
  // x = bit 1,2,or 3 set if slave 1,2,or 3
  if (xfer16(0x6200) != SLAVE_BIT) return false;

  // Times  Send   Receive   Expl.
  // 1      620y   720x      Exchange master/slave info again
  //
  // y = client_bit, bit(s) 1-3 set if slave(s) 1-3 detected
  // x = bit 1,2,or 3 set if slave 1,2,or 3
  if (xfer16((uint16_t)(0x6200 | SLAVE_BIT)) != (uint16_t)(0x7200 | SLAVE_BIT)) return false;

  // pp = palette_data
  uint8_t pp = 0xD1;

  // Times  Send   Receive   Expl.
  // ...    63pp   720x      Wait until all slaves reply 73cc instead 720x
  // 1      63pp   73cc      Send palette_data and receive client_data[1-3]
  uint16_t r;
  do { r = xfer16((uint16_t)(0x6300 | pp)); } while ((r & 0xFF00) != 0x7300);

  // cc = random client_data[1..3] from slave 1-3, FFh if slave not exists
  uint8_t cc = (uint8_t)(r & 0xFF);

  // hh = handshake_data, 11h+client_data[1]+client_data[2]+client_data[3]
  uint8_t hh = (uint8_t)((0x11 + cc + 0xFF + 0xFF) & 0xFF);

  // Times  Send   Receive   Expl.
  // 1      64hh   73uu      Send handshake_data for final transfer completion
  //
  // uu = random data, not used, ignore this value
  r = xfer16((uint16_t)(0x6400 | hh));
  if ((r & 0xFF00) != 0x7300) return false;

  // Times  Send   Receive   Expl.
  // DELAY  -      -         Wait 1/16 seconds at master side
  delay(1000 / 16);

  // Times  Send   Receive   Expl.
  // 1      llll   73rr      Send length information and receive random data[1-3]
  //
  uint16_t llll = (uint16_t)((len - 0xC0) / 4 - 0x34);
  r = xfer16(llll);
  if ((r & 0xFF00) != 0x7300) return false;
  // random data from each slave for encryption, FFh if slave not exists
  uint8_t rr = (uint8_t)(r & 0xFF);

  // if normal_mode    then c=C387h:x=C37Bh:k=43202F2Fh
  //
  // c=chksum, x=chkxor, f=chkfin, k=keyxor, m=keymul
  uint32_t c = 0xC387, x = 0xC37B, k = 0x43202F2F;
  // m = dword(pp,cc,cc,cc)
  uint32_t m = 0xFFFF0000u | ((uint32_t)cc << 8) | (uint32_t)pp;
  // f aka fin = dword(hh,rr,rr,rr)
  uint32_t fin = 0xFFFF0000u | ((uint32_t)rr << 8) | (uint32_t)hh;

  // Times  Send   Receive   Expl.
  // LEN    yyyy   nnnn      Transfer main data block in units of 16 or 32 bits
  //
  // yyyy = encoded data in 16bit (multiplay) or 32bit (normal mode) units
  // nnnn = response value, lower 16bit of destadr in GBA memory (00C0h and up)
  //
  // for ptr=000000C0h to (file_size-4) step 4
  for (uint32_t i = 0xC0; i < len; i += 4) {
    uint8_t b[4];
    readFill(f, b, 4);
    uint32_t data = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);

    // c = c xor data[ptr]:for i=1 to 32:c=c shr 1:if carry then c=c xor x:next
    c ^= data;
    for (int bit = 0; bit < 32; ++bit) {
      uint32_t carry = c & 1u;
      c >>= 1;
      if (carry) c ^= x;
    }

    // m = (6F646573h*m)+1
    m = (0x6F646573u * m + 1u) & 0xFFFFFFFFu;
    uint32_t complement = (uint32_t)(-0x02000000) - i;
    uint32_t y = data ^ complement ^ m ^ k;

    // send_32_or_2x16 (data[ptr] xor (-2000000h-ptr) xor m xor k)
    uint32_t resp = xfer32(y);
    if ((uint16_t)(resp >> 16) != (uint16_t)(i & 0xFFFF)) return false;

    if ((i & 0x0FFFu) == 0) delay(1);
  }

  f.close();

  // c=c xor f:for i=1 to 32:c=c shr 1:if carry then c=c xor x:next
  c ^= fin;
  for (int bit = 0; bit < 32; ++bit) {
    uint32_t carry = c & 1u;
    c >>= 1;
    if (carry) c ^= x;
  }

  // Times  Send   Receive   Expl.
  // 1      0065   nnnn      Transfer of main data block completed, request CRC
  //
  // nnnn = response value, lower 16bit of destadr in GBA memory (00C0h and up)
  r = xfer16(0x0065);
  if (r != (uint16_t)(len & 0xFFFF)) return false;

  // Times  Send   Receive   Expl.
  // ...    0065   0074      Wait until all slaves reply 0075 instead 0074
  // 1      0065   0075      All slaves ready for CRC transfer
  while (true) {
    r = xfer16(0x0065);
    if (r == 0x0075) break;
    if (r != 0x0074) return false;
  }

  // Times  Send   Receive   Expl.
  // 1      0066   0075      Signalize that transfer of CRC follows
  if (xfer16(0x0066) != 0x0075) return false;

  // Times  Send   Receive   Expl.
  // 1      zzzz   zzzz      Exchange CRC must be same for master and slaves
  //
  // zzzz = 16bit download CRC value, must be same for master and slaves
  //
  // wait_all_units_ready_for_checksum:send_32_or_1x16 (c)
  uint16_t crc16 = (uint16_t)c;
  if (xfer16(crc16) != crc16) return false;

  return true;
}

void setup() {
  pinMode(SO_PIN, INPUT_PULLUP);
  pinMode(SI_PIN, OUTPUT);
  pinMode(SC_PIN, OUTPUT);
  digitalWrite(SI_PIN, HIGH);
  digitalWrite(SC_PIN, HIGH);

  DBG_BEGIN();
  DBGLN("start");

  (void)multiboot_from_file("/rom.mb");

  DBGLN("done");
}

void loop() {}