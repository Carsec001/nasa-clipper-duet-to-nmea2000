#include <Arduino.h>
#include <ESP32SPISlave.h>
#include <sevenseg2char.h>

// NMEA 0183 (Backup Serial2)
#include <NMEA0183.h>
#include <NMEA0183Msg.h>
#include <NMEA0183Messages.h>

// NMEA 2000 CAN-siin (GPIO 4 = RX, GPIO 5 = TX)
#define ESP32_CAN_TX_PIN GPIO_NUM_5
#define ESP32_CAN_RX_PIN GPIO_NUM_4
#include <NMEA2000_CAN.h>
#include <N2kMessages.h>

#define LED_PIN 2
#define DISTANCE_TIMEOUT 60
#define SAFE_OFFSET 0.0 // Kiilu nihe meetrites (nt -1.2 kui soovid sügavust kiilu alt)
#define SEND_INTERVAL_MS 500 // Saadab andmeid 2 korda sekundis

// NASA SPI viigud
#define PIN_HTDATA GPIO_NUM_25    // MOSI
#define PIN_HTDATAOUT GPIO_NUM_13 // MISO (kasutamata)
#define PIN_HTCLK GPIO_NUM_26     // CLK (WR)
#define PIN_HTCS GPIO_NUM_27      // CS

// Serial2 (NMEA0183 backup) seaded
#define NMEA0183_SPEED 4800
#define SERIAL2_RXD 16
#define SERIAL2_TXD 17

ESP32SPISlave slave;
tNMEA0183 NMEA0183_Out;
tNMEA0183Msg NMEA0183Msg;
tN2kMsg N2kMsg;

static constexpr uint32_t BUFFER_SIZE{36};
uint8_t spi_slave_rx_buf[BUFFER_SIZE];

void shiftBufferLeft1Bit(uint8_t *buf, uint32_t len)
{
  for (uint32_t i = 0; i < len - 1; i++)
  {
    buf[i] = (buf[i] << 1) | (buf[i + 1] >> 7);
  }
  buf[len - 1] <<= 1;
}

inline uint8_t segdata(uint8_t seg, uint8_t com, uint8_t *buf)
{
  const uint8_t shift_by = 3 + 6;
  return ((buf[(seg * 4 + com + shift_by) / 8] >> (7 - ((seg * 4 + com + shift_by) % 8))) & 1);
}

inline uint8_t mkdigit0(uint8_t *buf) { return (segdata(13, 1, buf) << 6) | (segdata(14, 0, buf) << 5) | (segdata(14, 1, buf) << 4) |
                                               (segdata(15, 1, buf) << 3) | (segdata(12, 1, buf) << 2) | (segdata(12, 0, buf) << 1) | (segdata(13, 0, buf)); }

inline uint8_t mkdigit1(uint8_t *buf) { return (segdata(11, 1, buf) << 6) | (segdata(15, 0, buf) << 5) | (segdata(7, 1, buf) << 4) |
                                               (segdata(7, 0, buf) << 3) | (segdata(10, 1, buf) << 2) | (segdata(10, 0, buf) << 1) | (segdata(11, 0, buf)); }

inline uint8_t mkdigit2(uint8_t *buf) { return (segdata(8, 1, buf) << 6) | (segdata(9, 0, buf) << 5) | (segdata(9, 1, buf) << 4) |
                                               (segdata(6, 1, buf) << 3) | (segdata(16, 1, buf) << 2) | (segdata(16, 0, buf) << 1) | (segdata(8, 0, buf)) |
                                               (segdata(6, 0, buf) << 7); }

inline uint8_t mkdigit3(uint8_t *buf) { return (segdata(26, 1, buf) << 6) | (segdata(25, 0, buf) << 5) | (segdata(25, 1, buf) << 4) |
                                               (segdata(28, 1, buf) << 3) | (segdata(27, 1, buf) << 2) | (segdata(27, 0, buf) << 1) | (segdata(26, 0, buf)); }

inline uint8_t mkdigit4(uint8_t *buf) { return (segdata(3, 1, buf) << 6) | (segdata(4, 1, buf) << 5) | (segdata(4, 0, buf) << 4) |
                                               (segdata(3, 0, buf) << 3) | (segdata(2, 0, buf) << 2) | (segdata(2, 1, buf) << 1) | (segdata(5, 1, buf)); }

inline uint8_t mkdigit5(uint8_t *buf) { return (segdata(0, 1, buf) << 6) | (segdata(1, 1, buf) << 5) | (segdata(1, 0, buf) << 4) |
                                               (segdata(0, 0, buf) << 3) | (segdata(17, 0, buf) << 2) | (segdata(17, 1, buf) << 1) | (segdata(23, 1, buf)) |
                                               (segdata(23, 0, buf) << 7); }

inline uint8_t mkdigit6(uint8_t *buf) { return (segdata(18, 1, buf) << 6) | (segdata(22, 1, buf) << 5) | (segdata(22, 0, buf) << 4) |
                                               (segdata(18, 0, buf) << 3) | (segdata(19, 0, buf) << 2) | (segdata(19, 1, buf) << 1) | (segdata(21, 1, buf)); }

inline uint8_t i1_trip(uint8_t *buf) { return (segdata(28, 0, buf) << 7); }
inline uint8_t i1_total(uint8_t *buf) { return (segdata(29, 0, buf) << 6); }
inline uint8_t i1_kts(uint8_t *buf) { return (segdata(31, 1, buf) << 5); }
inline uint8_t i1_mph(uint8_t *buf) { return (segdata(30, 0, buf) << 4); }
inline uint8_t i1_km(uint8_t *buf) { return (segdata(30, 1, buf) << 3); }
inline uint8_t i1_ph(uint8_t *buf) { return (segdata(31, 0, buf) << 2); }
inline uint8_t i1_n(uint8_t *buf) { return (segdata(29, 1, buf) << 1); }
inline uint8_t i1_miles(uint8_t *buf) { return (segdata(24, 1, buf)); }
inline uint8_t mkinfo1(uint8_t *buf) { return (i1_trip(buf) | i1_total(buf) | i1_kts(buf) | i1_mph(buf) | i1_km(buf) | i1_ph(buf) | i1_n(buf) | i1_miles(buf)); }

inline uint8_t i2_rowadot(uint8_t *buf) { return (segdata(6, 0, buf) << 5); }
inline uint8_t i2_rowbdot(uint8_t *buf) { return (segdata(23, 0, buf) << 4); }
inline uint8_t i2_bell(uint8_t *buf) { return (segdata(5, 0, buf) << 3); }
inline uint8_t i2_line(uint8_t *buf) { return (segdata(24, 0, buf) << 2); }
inline uint8_t i2_depthft(uint8_t *buf) { return (segdata(20, 1, buf) << 1); }
inline uint8_t i2_depthm(uint8_t *buf) { return (segdata(20, 0, buf)); }
inline uint8_t mkinfo2(uint8_t *buf) { return (i2_rowadot(buf) | i2_rowbdot(buf) | i2_bell(buf) | i2_line(buf) | i2_depthft(buf) | i2_depthm(buf)); }

struct ClipperLCD
{
  uint8_t digit0, digit1, digit2, digit3, digit4, digit5, digit6, info1, info2;
} clipperlcd;

struct ClipperData
{
  double speed_kts;
  double depth_m;
  double total_nm;
  double trip_nm;
  double offset_m;
  unsigned long last_depth, last_speed, last_total, last_trip;
};
ClipperData clipperdata;

void buf2clipperlcd()
{
  clipperlcd.digit0 = SevenSeg2Char[mkdigit0(spi_slave_rx_buf) & 0x7f];
  clipperlcd.digit1 = SevenSeg2Char[mkdigit1(spi_slave_rx_buf) & 0x7f];
  clipperlcd.digit2 = SevenSeg2Char[mkdigit2(spi_slave_rx_buf) & 0x7f];
  clipperlcd.digit3 = SevenSeg2Char[mkdigit3(spi_slave_rx_buf) & 0x7f];
  clipperlcd.digit4 = SevenSeg2Char[mkdigit4(spi_slave_rx_buf) & 0x7f];
  clipperlcd.digit5 = SevenSeg2Char[mkdigit5(spi_slave_rx_buf) & 0x7f];
  clipperlcd.digit6 = SevenSeg2Char[mkdigit6(spi_slave_rx_buf) & 0x7f];
  clipperlcd.info1 = mkinfo1(spi_slave_rx_buf);
  clipperlcd.info2 = mkinfo2(spi_slave_rx_buf);
}

uint32_t digits2int(const uint8_t d0, const uint8_t d1, const uint8_t d2, const uint8_t d3, bool dot)
{
  int x = N2kUInt32NA;

  if (d0 >= '0' && d0 <= '9')
  {
    x = d0 - '0';
    x *= 10;
  }

  if (d1 == ' ')
  {
    x = 0;
  }
  else if (d1 >= '0' && d1 <= '9')
  {
    if (x == N2kUInt32NA) x = d1 - '0';
    else x += d1 - '0';
    x *= 10;
  }
  else
  {
    return N2kUInt32NA;
  }

  if (d2 >= '0' && d2 <= '9')
  {
    x += d2 - '0';
    x *= 10;
  }
  else
  {
    return N2kUInt32NA;
  }

  if (d3 >= '0' && d3 <= '9')
  {
    x += d3 - '0';
  }
  else
  {
    return N2kUInt32NA;
  }

  return dot ? x : (x * 10);
}

double rowa2double()
{
  uint32_t val = digits2int(clipperlcd.digit0, clipperlcd.digit1, clipperlcd.digit2, clipperlcd.digit3, ((clipperlcd.info2 & (1 << 5)) == (1 << 5)));
  return (val != N2kUInt32NA) ? (((double)val) / 10.0) : N2kDoubleNA;
}

double rowb2double()
{
  uint32_t val = digits2int(' ', clipperlcd.digit4, clipperlcd.digit5, clipperlcd.digit6, ((clipperlcd.info2 & (1 << 4)) == (1 << 4)));
  return (val != N2kUInt32NA) ? (((double)val) / 10.0) : N2kDoubleNA;
}

bool NMEA0183SetVLW_NM(tNMEA0183Msg &NMEA0183Msg, double TotalNM, double TripNM, const char *Src = "II")
{
  if (!NMEA0183Msg.Init("VLW", Src)) return false;
  if (!NMEA0183Msg.AddDoubleField(TotalNM)) return false;
  if (!NMEA0183Msg.AddStrField("N")) return false;
  if (!NMEA0183Msg.AddDoubleField(TripNM)) return false;
  if (!NMEA0183Msg.AddStrField("N")) return false;
  return true;
}

// --- NMEA 2000 funktsioonid ja kella sünkroniseerimine Garminilt ---
uint8_t SID = 0;
uint16_t DaysSince1970 = N2kUInt16NA, received_DaysSince1970 = N2kUInt16NA;
double SecondsSinceMidnight = N2kDoubleNA, received_SecondsSinceMidnight = N2kDoubleNA;
unsigned long received_systemtime = 0;

const unsigned long ReceiveMessages[] PROGMEM = {129029L, 126992L, 0};
const unsigned long TransmitMessages[] PROGMEM = {128275L, 128259L, 128267L, 0};

void HandleNMEA2000Msg(const tN2kMsg &N2kMsg)
{
  unsigned char tSID;
  if (N2kMsg.PGN == 126992L)
  {
    tN2kTimeSource TimeSource;
    if (ParseN2kSystemTime(N2kMsg, tSID, DaysSince1970, SecondsSinceMidnight, TimeSource))
    {
      received_systemtime = millis();
      received_DaysSince1970 = DaysSince1970;
      received_SecondsSinceMidnight = SecondsSinceMidnight;
    }
  }
  else if (N2kMsg.PGN == 129029L)
  {
    double Lat, Lon, Alt, HDOP, PDOP, GeoidalSep, AgeOfCorr;
    tN2kGNSStype GNSStype;
    tN2kGNSSmethod GNSSmethod;
    unsigned char nSat, nRef;
    tN2kGNSStype RefType;
    uint16_t RefID;
    if (ParseN2kGNSS(N2kMsg, tSID, DaysSince1970, SecondsSinceMidnight, Lat, Lon, Alt,
                     GNSStype, GNSSmethod, nSat, HDOP, PDOP, GeoidalSep, nRef, RefType, RefID, AgeOfCorr))
    {
      received_systemtime = millis();
      received_DaysSince1970 = DaysSince1970;
      received_SecondsSinceMidnight = SecondsSinceMidnight;
    }
  }
}

void TimeUpdate()
{
  if (received_DaysSince1970 != N2kUInt16NA && received_SecondsSinceMidnight != N2kDoubleNA)
  {
    unsigned long deltat_s = (millis() - received_systemtime) / 1000;
    DaysSince1970 = received_DaysSince1970 + (deltat_s / (24 * 3600));
    SecondsSinceMidnight = received_SecondsSinceMidnight + (deltat_s % (24 * 3600));
  }
}

uint32_t GetSerialNumber()
{
  uint8_t chipid[6];
  esp_efuse_mac_get_default(chipid);
  return chipid[0] + (chipid[1] << 8) + (chipid[2] << 16) + (chipid[3] << 24);
}

void InitNMEA2000()
{
  NMEA2000.SetN2kCANMsgBufSize(8);
  NMEA2000.SetN2kCANReceiveFrameBufSize(100);

  char SnoStr[33];
  uint32_t SerialNumber = GetSerialNumber();
  snprintf(SnoStr, 32, "%lu", (long unsigned int)SerialNumber);

  NMEA2000.SetProductInformation(SnoStr, 1337, "ClipperDuet2N2k", "1.0.0.0", "1.0.0.0");
  NMEA2000.SetDeviceInformation(SerialNumber, 60, 135, 275); // Navigation / Speed & Depth
  NMEA2000.SetMode(tNMEA2000::N2km_ListenAndNode, 32);
  NMEA2000.EnableForward(false); // Ei sega Serial / Serial2 porte!


NMEA2000.ExtendTransmitMessages(TransmitMessages);
NMEA2000.ExtendReceiveMessages(ReceiveMessages);
NMEA2000.SetMsgHandler(HandleNMEA2000Msg);
NMEA2000.Open();
}
unsigned long now;
unsigned long last_send_time = 0;
char log_line[128];
void setup()
{
Serial.begin(9600);
delay(300);
pinMode(LED_PIN, OUTPUT);
digitalWrite(LED_PIN, LOW);
clipperdata.depth_m = N2kDoubleNA;
clipperdata.speed_kts = N2kDoubleNA;
clipperdata.trip_nm = N2kDoubleNA;
clipperdata.total_nm = N2kDoubleNA;
clipperdata.offset_m = SAFE_OFFSET;
// 1. NASA SPI Slave
slave.setDataMode(SPI_MODE0);
slave.begin(HSPI, PIN_HTCLK, PIN_HTDATAOUT, PIN_HTDATA, PIN_HTCS);
memset(spi_slave_rx_buf, 0, BUFFER_SIZE);
// 2. Serial2 NMEA 0183 Backup (4800 baud, TX=GPIO17)
Serial2.begin(NMEA0183_SPEED, SERIAL_8N1, SERIAL2_RXD, SERIAL2_TXD);
NMEA0183_Out.SetMessageStream(&Serial2);
NMEA0183_Out.Open();
// 3. NMEA 2000 CAN-siin (GPIO4=RX, GPIO5=TX)
InitNMEA2000();
const char *start_msg = "\r\n--- NASA -> NMEA2000 + NMEA0183 BACKUP VALMIS ---\r\n";
Serial.write((const uint8_t *)start_msg, strlen(start_msg));
}
void loop()
{
now = millis();
TimeUpdate();
NMEA2000.ParseMessages();
if (slave.remained() == 0)
{
slave.queue(spi_slave_rx_buf, BUFFER_SIZE);
}
while (slave.available())
{
uint32_t num = slave.size();
if (num > 2 && num < BUFFER_SIZE)
{
shiftBufferLeft1Bit(spi_slave_rx_buf, num);
if ((spi_slave_rx_buf[0] & 0b11100000) == 0b10100000)
{
buf2clipperlcd();
// 1. Sügavus meetrites (m)
double depth = rowb2double();
if (depth != N2kDoubleNA)
{
if ((clipperlcd.info2 & 1) == 1) clipperdata.depth_m = depth;
else if ((clipperlcd.info2 & (1 << 1)) == (1 << 1)) clipperdata.depth_m = depth / 3.281;
else clipperdata.depth_m = N2kDoubleNA;
clipperdata.last_depth = now;
}
else
{
clipperdata.depth_m = N2kDoubleNA;
}
// 2. Kiirus sõlmedes (kts) või vahemaa meremiilides (NM)
if (clipperlcd.info1 < (1 << 6))
{
double speed = rowa2double();
if (speed != N2kDoubleNA)
{
if ((clipperlcd.info1 & 0b00100000) == 0b00100000) clipperdata.speed_kts = speed;
else if ((clipperlcd.info1 & 0b00001100) == 0b00001100) clipperdata.speed_kts = speed / 1.852;
else if ((clipperlcd.info1 & 0b00010000) == 0b00010000) clipperdata.speed_kts = speed / 1.15078;
else clipperdata.speed_kts = 0.0;
clipperdata.last_speed = now;
}
else
{
clipperdata.speed_kts = N2kDoubleNA;
}
}
else
{
double distance = rowa2double();
double dist_nm = N2kDoubleNA;
if (distance != N2kDoubleNA)
{
if ((clipperlcd.info1 & 0b00000011) == 0b00000011) dist_nm = distance;
else if ((clipperlcd.info1 & 0b00001000) == 0b00001000) dist_nm = distance / 1.852;
else if ((clipperlcd.info1 & 0b00000001) == 0b00000001) dist_nm = distance / 1.15078;
}
if (dist_nm != N2kDoubleNA)
{
if ((clipperlcd.info1 & 0b10000000) == 0b10000000)
{
clipperdata.trip_nm = dist_nm;
clipperdata.last_trip = now;
}
else if ((clipperlcd.info1 & 0b01000000) == 0b01000000)
{
clipperdata.total_nm = dist_nm;
clipperdata.last_total = now;
}
}
}
}
}
slave.pop();
}
// Saadame andmed välja iga 500 ms tagant nii NMEA 2000 kui ka NMEA 0183 kaudu
if (now - last_send_time >= SEND_INTERVAL_MS)
{
last_send_time = now;
SID = (SID + 1) & 0xff;
// LED vilgub, kui NASA andmed on aktiivsed
if ((now - clipperdata.last_depth < 2000) || (now - clipperdata.last_speed < 2000) || (now - clipperdata.last_trip < 2000))
{
digitalWrite(LED_PIN, !digitalRead(LED_PIN));
}
else
{
digitalWrite(LED_PIN, LOW);
}
// --- 1. SÜGAVUS (NMEA 2000 PGN 128267 + NMEA 0183 DPT) ---
if (clipperdata.depth_m != N2kDoubleNA)
{
SetN2kWaterDepth(N2kMsg, SID, clipperdata.depth_m, clipperdata.offset_m, N2kDoubleNA);
NMEA2000.SendMsg(N2kMsg);
NMEA0183SetDPT(NMEA0183Msg, clipperdata.depth_m, clipperdata.offset_m);
NMEA0183_Out.SendMessage(NMEA0183Msg);
}
// --- 2. KIIRUS LÄBI VEE (NMEA 2000 PGN 128259 + NMEA 0183 VHW) ---
if (clipperdata.speed_kts != N2kDoubleNA)
{
double speed_ms = clipperdata.speed_kts * 0.514444444444;
SetN2kBoatSpeed(N2kMsg, SID, speed_ms, N2kDoubleNA, N2kSWRT_Paddle_wheel);
NMEA2000.SendMsg(N2kMsg);
NMEA0183SetVHW(NMEA0183Msg, NMEA0183DoubleNA, NMEA0183DoubleNA, speed_ms);
NMEA0183_Out.SendMessage(NMEA0183Msg);
}
// --- 3. LOGI / VAHEMAA (NMEA 2000 PGN 128275 + NMEA 0183 VLW) ---
if (clipperdata.total_nm != N2kDoubleNA && clipperdata.trip_nm != N2kDoubleNA)
{
SetN2kDistanceLog(N2kMsg, DaysSince1970, SecondsSinceMidnight, clipperdata.total_nm * 1852.0, clipperdata.trip_nm * 1852.0);
NMEA2000.SendMsg(N2kMsg);
NMEA0183SetVLW_NM(NMEA0183Msg, clipperdata.total_nm, clipperdata.trip_nm);
NMEA0183_Out.SendMessage(NMEA0183Msg);
}
// --- 4. USB MONITORI VÄLJUND (9600 baud) ---
char spd_str[16], dep_str[16], trip_str[16], tot_str[16];
if (clipperdata.speed_kts != N2kDoubleNA) snprintf(spd_str, sizeof(spd_str), "%.2f kts", clipperdata.speed_kts);
else snprintf(spd_str, sizeof(spd_str), "--- kts");
if (clipperdata.depth_m != N2kDoubleNA) snprintf(dep_str, sizeof(dep_str), "%.2f m", clipperdata.depth_m);
else snprintf(dep_str, sizeof(dep_str), "--- m");
if (clipperdata.trip_nm != N2kDoubleNA) snprintf(trip_str, sizeof(trip_str), "%.2f NM", clipperdata.trip_nm);
else snprintf(trip_str, sizeof(trip_str), "--- NM");
if (clipperdata.total_nm != N2kDoubleNA) snprintf(tot_str, sizeof(tot_str), "%.2f NM", clipperdata.total_nm);
else snprintf(tot_str, sizeof(tot_str), "--- NM");
int len = snprintf(log_line, sizeof(log_line), "Kiirus: %s | Sugavus: %s | Trip: %s | Total: %s\r\n", spd_str, dep_str, trip_str, tot_str);
if (len > 0)
{
Serial.write((const uint8_t *)log_line, len);
}
}
}