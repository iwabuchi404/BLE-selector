/*********************************************************************
 * BLE Scanner - Match jitter firmware setup exactly
 * Starts advertising + scanning, no HID filter, dumps all ads
 *********************************************************************/
#include <Adafruit_TinyUSB.h>
#include <bluefruit.h>

void scan_callback(ble_gap_evt_adv_report_t* report);

void setup()
{
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

  Serial.begin(115200);
  delay(3000);

  Serial.println("BLE Scanner (jitter-match)");
  Serial.flush();

  // Same as jitter: 1 peripheral, 1 central
  Bluefruit.begin(1, 1);
  Bluefruit.setTxPower(4);

  // --- Peripheral advertising (same as jitter) ---
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addAppearance(BLE_APPEARANCE_HID_MOUSE);
  Bluefruit.Advertising.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);

  Serial.println("Advertising started");
  Serial.flush();

  // --- Central scanning (same as jitter, but NO filter) ---
  Bluefruit.Scanner.setRxCallback(scan_callback);
  Bluefruit.Scanner.restartOnDisconnect(true);
  Bluefruit.Scanner.setInterval(160, 80);
  // NO filterService — see all devices
  Bluefruit.Scanner.useActiveScan(false);
  Bluefruit.Scanner.start(0);

  Serial.println("Scanning started (no filter)");
  Serial.flush();
}

// Ring buffer for scan results (callback writes, loop reads)
#define SCAN_BUF_SIZE 16
#define SCAN_LINE_LEN 128
static char scan_lines[SCAN_BUF_SIZE][SCAN_LINE_LEN];
static volatile uint8_t scan_head = 0;
static volatile uint8_t scan_tail = 0;
static volatile uint32_t scan_count = 0;

void scan_callback(ble_gap_evt_adv_report_t* report)
{
  digitalWrite(LED_BUILTIN, LOW);

  char* buf = scan_lines[scan_head];
  int pos = 0;

  uint8_t* addr = report->peer_addr.addr;
  pos += snprintf(buf + pos, SCAN_LINE_LEN - pos,
                  "ADDR: %02X:%02X:%02X:%02X:%02X:%02X RSSI=%d ",
                  addr[5], addr[4], addr[3], addr[2], addr[1], addr[0],
                  report->rssi);

  pos += snprintf(buf + pos, SCAN_LINE_LEN - pos, "%s %s ",
                  report->type.scan_response ? "[SCAN_RSP]" : "[ADV]",
                  report->type.connectable ? "conn" : "nonconn");

  // Parse advertising data
  uint8_t* data = report->data.p_data;
  uint8_t  len  = report->data.len;
  uint8_t  i    = 0;

  while (i < len && pos < SCAN_LINE_LEN - 16)
  {
    uint8_t field_len = data[i];
    if (field_len == 0) break;
    uint8_t field_type = data[i + 1];

    switch (field_type)
    {
      case 0x01:
        pos += snprintf(buf + pos, SCAN_LINE_LEN - pos, "flags=0x%02X ", data[i + 2]);
        break;
      case 0x02:
      case 0x03:
        pos += snprintf(buf + pos, SCAN_LINE_LEN - pos, "UUID16:");
        for (uint8_t j = 0; j < field_len - 1; j += 2)
        {
          uint16_t uuid = data[i + 2 + j] | (data[i + 2 + j + 1] << 8);
          pos += snprintf(buf + pos, SCAN_LINE_LEN - pos, " 0x%04X", uuid);
        }
        pos += snprintf(buf + pos, SCAN_LINE_LEN - pos, " ");
        break;
      case 0x06:
      case 0x07:
        pos += snprintf(buf + pos, SCAN_LINE_LEN - pos, "UUID128:");
        for (uint8_t j = 0; j < 16; j++)
          pos += snprintf(buf + pos, SCAN_LINE_LEN - pos, " %02X", data[i + 2 + j]);
        pos += snprintf(buf + pos, SCAN_LINE_LEN - pos, " ");
        break;
      case 0x08:
      case 0x09:
      {
        char name[64];
        uint8_t name_len = field_len - 1;
        if (name_len > 63) name_len = 63;
        memcpy(name, &data[i + 2], name_len);
        name[name_len] = 0;
        pos += snprintf(buf + pos, SCAN_LINE_LEN - pos, "name=\"%s\" ", name);
        break;
      }
      case 0x19:
      {
        uint16_t appearance = data[i + 2] | (data[i + 2 + 1] << 8);
        pos += snprintf(buf + pos, SCAN_LINE_LEN - pos, "appearance=0x%04X ", appearance);
        break;
      }
      default:
        break;
    }

    i += field_len + 1;
  }

  scan_head = (scan_head + 1) % SCAN_BUF_SIZE;
  scan_count++;
}

void loop()
{
  // Drain scan result buffer
  noInterrupts();
  uint8_t local_head = scan_head;
  uint8_t local_tail = scan_tail;
  interrupts();

  while (local_tail != local_head)
  {
    Serial.println(scan_lines[local_tail]);
    Serial.flush();
    local_tail = (local_tail + 1) % SCAN_BUF_SIZE;
  }

  noInterrupts();
  scan_tail = local_tail;
  interrupts();

  static uint32_t last = 0;
  if (millis() - last >= 2000)
  {
    last = millis();
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    Serial.printf("loop  scanning=%d  count=%lu  head=%u tail=%u\n",
                  Bluefruit.Scanner.isRunning() ? 1 : 0, scan_count,
                  scan_head, scan_tail);
    Serial.flush();
  }
}
