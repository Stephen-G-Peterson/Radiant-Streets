FUNCTION_BLOCK Communication
  VAR_INPUT
    N_Departure : BOOL;
    S_Departure : BOOL;
    E_Departure : BOOL;
    W_Departure : BOOL;
    RAW_DATA_DEP : ULINT := 0;
    RAW_DATA_ARR : ULINT := 0;
    NS_Primary_Arrival : BOOL := 0;
    EW_Primary_Arrival : BOOL := 0;
    DIR : BOOL := 0;
    RED : BOOL := 0;
    YELLOW : BOOL := 0;
    GREEN : BOOL := 0;
  END_VAR
  VAR_OUTPUT
    NS_Secondary_Arrival : BOOL := 0;
    EW_Secondary_Arrival : BOOL := 0;
  END_VAR
#include <WiFi.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include <esp_now.h>

// ---------------------------------------------------------------------------
// Sending: a packet goes out to the other light AND the monitor
//   * immediately when any status or color bit changes (event-driven), and
//   * every HEARTBEAT_MS when nothing changes (keeps the packet-loss count going).
// Previously packets only went out every ~550 ms, so a departure could wait up to
// half a second before the other light heard about it, and a car that crossed a
// departure sensor in less than that could be missed entirely.
// ---------------------------------------------------------------------------
const unsigned long HEARTBEAT_MS      = 100;   // regular send when nothing changes (try 100 for link tests)
const unsigned long MIN_GAP_MS        = 20;    // fastest event send: at most 50 packets/s
const unsigned long SECONDARY_HOLD_MS = 500;   // a received hand-off stays high at least this long
const unsigned long LINK_TIMEOUT_MS   = 1000;  // drop the hand-off if the other light goes quiet
const uint8_t       COLOR_EVENT_FLAG  = 0x10;  // color bit 4: tells the HMI/parser this firmware sends on change
#define COMM_DEBUG 0                           // 1 = print every send to Serial (slows the PLC scan)

struct Message {
  uint8_t allert = 0;
  int packetsSent = 0;
} sendData, recvData;

// Layout must stay identical to the monitor's raw_data_struct.
typedef struct raw_data_struct {
  unsigned long time = 0;
  uint8_t light_number;
  uint8_t light_status = 0;
  uint8_t light_color = 0;
  uint64_t RAW_DATA_D;
  uint64_t RAW_DATA_A;
  int packetsRecieved = 0;
  int packetsExpected = 0;
} raw_data_struct;

raw_data_struct raw_data;
enum State{GET_MAC, SEND, RECV, PANIC};

unsigned long lastTime = 0;
unsigned long currentTime = 0;
volatile unsigned long lastRecvTime = 0; // Tracks when the last valid message arrived

String myMAC;
int myIndex = -1;                        // 0 or 1 once the MAC has been matched
// Set these to your own boards' Wi-Fi MAC addresses before flashing. Each light prints
// "ESP32 MAC Address: ..." on its USB serial at boot; the monitor prints "# monitor: MAC ...".
// MACList entries must be UPPERCASE with colons, exactly as the board prints them.
String MACList[] = {"00:00:00:00:00:01", "00:00:00:00:00:02"};  // [0] = light 0 (southern), [1] = light 1 (northern)
String MonitorMAC = "00:00:00:00:00:03";                        // monitor ESP32 plugged into the PC
uint8_t targetAddress[6];
uint8_t monitorMAC[6];
String ErrorMessage = ("IDK nothing makes sense from my end anyway :/");
State CurrentState = GET_MAC;
State NextState = GET_MAC;

// Temporary buffer variables for OpenPLC sync
volatile bool temp_N_Arrival = false;
volatile bool temp_E_Arrival = false;
volatile bool temp_S_Arrival = false;
volatile bool temp_W_Arrival = false;
volatile bool new_packet_received = false;
bool FIRST_PACKET_RCVD = false;
int packetCount = 0;
int packetStart = 0;
int packetsRecieved = -1;
int packetsExpected = 0;

// Event-driven send state
unsigned long lastSendTime = 0;
uint8_t lastSentStatus = 0xFF;           // 0xFF forces a send on the first scan
uint8_t lastSentColor  = 0xFF;
uint8_t allertLatch = 0;                 // departures seen since the last send (catches short pulses)

// Hand-off receive state
bool incomingNS = false;                 // what the other light's latest packet said
unsigned long secondarySetTime = 0;

void parseMAC(String macStr, uint8_t *macBytes) {
  sscanf(macStr.c_str(), "%hhx:%hhx:%hhx:%hhx:%hhx:%hhx",
         &macBytes[0], &macBytes[1], &macBytes[2],
         &macBytes[3], &macBytes[4], &macBytes[5]);
}

void OnDataRecv(const esp_now_recv_info *info, const uint8_t *incoming, int len) {
  memcpy(&recvData, incoming, sizeof(recvData));

    temp_N_Arrival = recvData.allert & 0b00000001;
    temp_E_Arrival = recvData.allert & 0b00000010;
    temp_S_Arrival = recvData.allert & 0b00000100;
    temp_W_Arrival = recvData.allert & 0b00001000;
    packetCount = recvData.packetsSent;
    lastRecvTime = millis();
    packetsRecieved++;
    new_packet_received = true;
    if(!FIRST_PACKET_RCVD) {
        packetStart = packetCount;
        FIRST_PACKET_RCVD = true;
    }
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  Serial.begin(115200);
  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW Init Failed");
    return;
  }

  esp_now_register_recv_cb(OnDataRecv);
}

void loop() {
  currentTime = millis();

  // ---- Hand-off from the other light -> NS_Secondary_Arrival ----
  // L0 listens for L1's South departure, L1 listens for L0's North departure.
  if (new_packet_received) {
    new_packet_received = false;
    if (myIndex == 0)      incomingNS = temp_S_Arrival;
    else if (myIndex == 1) incomingNS = temp_N_Arrival;
  }
  if (currentTime - lastRecvTime >= LINK_TIMEOUT_MS) {
    incomingNS = false;                  // other light went quiet
  }
  if (incomingNS) {
    if (!NS_Secondary_Arrival) {
      NS_Secondary_Arrival = true;       // rising edge: main's R_TRIG9 -> SR4 latches GW_NS
      secondarySetTime = currentTime;
    }
  } else if (NS_Secondary_Arrival && (currentTime - secondarySetTime >= SECONDARY_HOLD_MS)) {
    NS_Secondary_Arrival = false;        // held at least SECONDARY_HOLD_MS so the PLC logic can't miss it
  }
  EW_Secondary_Arrival = false;

  CurrentState = NextState;

  if (CurrentState == GET_MAC) {
    if (currentTime - lastTime > 150) {
      lastTime = currentTime;

      myMAC = WiFi.macAddress();         // read once here, not every scan
      Serial.print("ESP32 MAC Address: ");
      Serial.println(myMAC);

      String otherMAC = "";
      if (myMAC == MACList[0]) {
        otherMAC = MACList[1];
        myIndex = 0;
      } else if (myMAC == MACList[1]) {
        otherMAC = MACList[0];
        myIndex = 1;
      } else {
        NextState = PANIC;
        ErrorMessage = "Unknown MAC address";
        return;
      }
      raw_data.light_number = myIndex;

      parseMAC(otherMAC, targetAddress);
      parseMAC(MonitorMAC, monitorMAC);

      esp_now_peer_info_t peerInfo = {};
      peerInfo.channel = 0;
      peerInfo.encrypt = false;

      memcpy(peerInfo.peer_addr, monitorMAC, 6);
      if (esp_now_add_peer(&peerInfo) != ESP_OK){
          Serial.println("Failed to add monitor peer");
          return;
      }

      memcpy(peerInfo.peer_addr, targetAddress, 6);
      if (esp_now_add_peer(&peerInfo) == ESP_OK) {
        NextState = SEND;
      } else {
        NextState = PANIC;
        ErrorMessage = "Failed to add peer";
      }
    }

  } else if (CurrentState == SEND) {
    // Remember every departure until it has been sent, so a car that crosses a
    // departure sensor between two scans' worth of sends is still handed off.
    uint8_t allert = 0;
    if (N_Departure) allert |= 0b00000001;
    if (E_Departure) allert |= 0b00000010;
    if (S_Departure) allert |= 0b00000100;
    if (W_Departure) allert |= 0b00001000;
    allertLatch |= allert;
    uint8_t sendAllert = allertLatch;

    uint8_t status = (NS_Secondary_Arrival << 7) |
                     (EW_Secondary_Arrival << 6) |
                     (((sendAllert >> 0) & 1) << 5) |   // N departure
                     (((sendAllert >> 1) & 1) << 4) |   // E departure
                     (((sendAllert >> 2) & 1) << 3) |   // S departure
                     (((sendAllert >> 3) & 1) << 2) |   // W departure
                     (NS_Primary_Arrival << 1) |
                     (EW_Primary_Arrival);
    uint8_t color = COLOR_EVENT_FLAG | (DIR << 3) | (RED << 2) | (YELLOW << 1) | (GREEN);

    unsigned long sinceSend = currentTime - lastSendTime;
    bool changed = (status != lastSentStatus) || (color != lastSentColor);

    if (sinceSend >= HEARTBEAT_MS || (changed && sinceSend >= MIN_GAP_MS)) {
      lastSendTime = currentTime;
      lastTime = currentTime;

      // 1) hand-off message to the other light
      sendData.allert = sendAllert;
      allertLatch = 0;
      esp_err_t result = esp_now_send(targetAddress, (uint8_t *)&sendData, sizeof(sendData));
      if (result == ESP_OK)
        sendData.packetsSent++;

      // 2) telemetry to the monitor, built in the same scan so its time matches the hand-off
      raw_data.time = currentTime;
      raw_data.light_status = status;
      raw_data.light_color = color;
      raw_data.RAW_DATA_D = RAW_DATA_DEP;
      raw_data.RAW_DATA_A = RAW_DATA_ARR;

      packetsExpected = packetCount - packetStart;
      raw_data.packetsExpected = packetsExpected;
      raw_data.packetsRecieved = packetsRecieved;
      if(packetsExpected < packetsRecieved - 10) {
          packetsRecieved = -1;
          FIRST_PACKET_RCVD = false;
      }
      result = esp_now_send(monitorMAC, (uint8_t *) &raw_data, sizeof(raw_data_struct));

      lastSentStatus = status;
      lastSentColor = color;

#if COMM_DEBUG
      if (result == ESP_OK) {
          Serial.println("Sent with success");
          Serial.println(RAW_DATA_DEP);
          Serial.println(RAW_DATA_ARR);
      } else {
          Serial.println("Error sending the data");
      }
#endif
    }
    // No RECV wait state any more: the old 50 ms pause after every send only delayed events.

  } else if (CurrentState == PANIC) {
    if (currentTime - lastTime > 1000) {
      lastTime = currentTime;
      Serial.println("STOP SOMETHING WENT WRONG");
      Serial.println(ErrorMessage);
      Serial.println("YOU SHOULD CHECK YOUR CODE");
    }
  }
}

END_FUNCTION_BLOCK