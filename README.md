# UAV-R21-B-radar-over-CAN-only-FF-frames-no-object-data-despite-valid-CAN-levels
UAV-R21-B radar over CAN using MCP2515 (8 MHz, 500 kbps). Radar powered with 12 V, gets warm. CAN_H/L ~2.5 V idle, 120 Ω termination present. MCP2515 in normal mode. I receive frames but mostly ID 0xDFFFFFFF / 0x1FFFFFFF with DLC=15 and FF data. No change when objects move. Does this radar need an activation frame or special init? 
Hi,

I am interfacing a UAV-R21-B rear radar (4-pin: 12V, GND, CAN_H, CAN_L)
with an Arduino Uno + MCP2515 (8 MHz crystal).

Hardware status:
- Radar powered with stable 12V, gets warm
- CAN_H ≈ 2.5V, CAN_L ≈ 2.5V (idle)
- Common ground between radar and MCP2515
- 120Ω termination present on MCP2515 board

MCP2515 setup:
- 500 kbps @ 8 MHz
- Normal mode confirmed via CANSTAT
- RX buffers accept all frames
- Using MCP_CAN_lib and also raw SPI implementations

Observed behavior:
- MCP2515 receives frames, but many are:
  ID: 0xDFFFFFFF / 0x1FFFFFFF
  DLC: 15
  DATA: FF FF FF FF FF FF FF FF ...
- Occasionally other IDs appear but data does not change when objects move
- Waving hand / moving radar produces no data variation

Questions:
1) Are these FF frames indicative of bus errors or uninitialized RX buffers?
2) Does UAV-R21-B require a CAN “activation / start measurement” frame?
3) Is this radar known to be OEM-locked (e.g., requires flight controller or vendor tool)?
4) Is DLC=15 a symptom of incorrect RX read or RX_STATUS usage?


code:
#include <SPI.h>

#define CAN_CS 10

// MCP2515 Commands
#define MCP_RESET       0xC0
#define MCP_READ        0x03
#define MCP_WRITE       0x02
#define MCP_BITMOD      0x05
#define MCP_READ_STATUS 0xA0

// MCP2515 Registers
#define MCP_CANCTRL  0x0F
#define MCP_CANSTAT  0x0E
#define MCP_CANINTF  0x2C
#define MCP_CNF1     0x2A
#define MCP_CNF2     0x29
#define MCP_CNF3     0x28
#define MCP_RXB0CTRL 0x60
#define MCP_CANINTE  0x2B

// ---------------- MCP LOW LEVEL ----------------
void mcpWrite(uint8_t reg, uint8_t data) {
  digitalWrite(CAN_CS, LOW);
  SPI.transfer(MCP_WRITE);
  SPI.transfer(reg);
  SPI.transfer(data);
  digitalWrite(CAN_CS, HIGH);
}

uint8_t mcpRead(uint8_t reg) {
  digitalWrite(CAN_CS, LOW);
  SPI.transfer(MCP_READ);
  SPI.transfer(reg);
  uint8_t v = SPI.transfer(0x00);
  digitalWrite(CAN_CS, HIGH);
  return v;
}

void mcpReset() {
  digitalWrite(CAN_CS, LOW);
  SPI.transfer(MCP_RESET);
  digitalWrite(CAN_CS, HIGH);
  delay(100);
}

// ---------------- READ FRAME ----------------
void readFrame() {
  digitalWrite(CAN_CS, LOW);
  SPI.transfer(MCP_READ);
  SPI.transfer(0x61);   // RXB0SIDH

  uint8_t sidh = SPI.transfer(0);
  uint8_t sidl = SPI.transfer(0);
  uint8_t eid8 = SPI.transfer(0);
  uint8_t eid0 = SPI.transfer(0);
  uint8_t dlc  = SPI.transfer(0) & 0x0F;

  uint8_t data[8];
  for (int i = 0; i < dlc && i < 8; i++) {
    data[i] = SPI.transfer(0);
  }
  digitalWrite(CAN_CS, HIGH);

  // Clear RX0 interrupt
  mcpWrite(MCP_CANINTF, 0x00);

  if (dlc > 8) return;  // ignore garbage

  // Extended ID
  uint32_t id =
    ((uint32_t)sidh << 21) |
    ((uint32_t)(sidl & 0xE0) << 13) |
    ((uint32_t)(sidl & 0x03) << 16) |
    ((uint32_t)eid8 << 8) |
    eid0;

  Serial.print("ID: 0x");
  Serial.print(id, HEX);
  Serial.print(" DLC=");
  Serial.print(dlc);
  Serial.print(" DATA: ");

  for (int i = 0; i < dlc; i++) {
    if (data[i] < 16) Serial.print("0");
    Serial.print(data[i], HEX);
    Serial.print(" ");
  }
  Serial.println();
}

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(115200);
  SPI.begin();
  pinMode(CAN_CS, OUTPUT);
  digitalWrite(CAN_CS, HIGH);

  Serial.println("\n=== MCP2515 RAW LISTENER ===");

  mcpReset();

  // Config mode
  mcpWrite(MCP_CANCTRL, 0x80);
  delay(10);

  // 500 kbps @ 8 MHz
  mcpWrite(MCP_CNF1, 0x00);
  mcpWrite(MCP_CNF2, 0x90);
  mcpWrite(MCP_CNF3, 0x02);

  // Accept ALL frames
  mcpWrite(MCP_RXB0CTRL, 0x60);
  mcpWrite(MCP_CANINTE, 0x01);

  // Normal mode
  mcpWrite(MCP_CANCTRL, 0x00);
  delay(10);

  Serial.println("Listening... move objects in front of radar");
}

// ---------------- LOOP ----------------
void loop() {
  uint8_t status = mcpRead(MCP_READ_STATUS);
  if (status & 0x01) {
    readFrame();
  }
}



Any guidance or known CAN IDs / init sequences would help a lot.

Thanks!
