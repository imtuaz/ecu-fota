/*
 * esp32_gateway.ino - Bo trung tam (MCU1)
 *
 *  Dien thoai --BLE--> ESP32 --UART2 + protocol tu lam--> Blue Pill (ECU)
 *
 *  - BLE: quang ba ten "ECU-GW" (advertiser). Dien thoai (scanner, app nRF Connect)
 *    ket noi, ghi chuoi lenh vao characteristic CMD, nhan ket qua qua STATUS (notify).
 *    Dung UUID cua "Nordic UART Service" nen nRF Connect hien ten san.
 *  - Console: USB Serial 115200. Go lenh tu Serial Monitor cung duoc (de thu khong can dien thoai).
 *  - UART2: GPIO17 = TX -> PA10, GPIO16 = RX <- PA9, 115200 8N1.
 *  - MPU6050 (tuy chon, cho tro choi lai thu tren web): I2C SDA = GPIO21, SCL = GPIO22, VCC 3V3.
 *  - ADAS: web dong vai radar, gui lenh RADAR 10 lan/giay; ESP32 chi chuyen goi, ECU v3 quyet dinh.
 *  - Hop den: lenh HOPDEN doc 5 giay cuoi truoc su co tu ECU v3, dien thoai doc duoc, web ve do thi.
 *
 * Board trong Arduino IDE: "ESP32 Dev Module".
 * Truoc khi build: chay `python tools/build_all.py` de sinh fw_images.h va src/common/.
 */
#include <Arduino.h>
#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#if defined(CONFIG_BLUEDROID_ENABLED)
#include <BLE2902.h>
#endif

#include "src/common/ring_buffer.h"
#include "src/common/crc.h"
#include "src/common/protocol.h"
#include "fw_images.h"

#define BLE_NAME      "ECU-GW"
#define UUID_SERVICE  "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define UUID_CMD      "6e400002-b5a3-f393-e0a9-e50e24dcca9e"   /* dien thoai GHI lenh */
#define UUID_STATUS   "6e400003-b5a3-f393-e0a9-e50e24dcca9e"   /* ESP32 NOTIFY ket qua */

#define UART_RX_PIN   16
#define UART_TX_PIN   17
#define UART_BAUD     115200

#define MPU_SDA_PIN   21
#define MPU_SCL_PIN   22
#define MPU_ADDR      0x68

#define CMD_TRIES     5       /* LOI 20: hong ca 5 lan lien tiep chi 0,2^5 = 0,03% */
#define CMD_TIMEOUT   500
#define FW_TRIES      8       /* nap firmware ~35 goi, can chac hon. 8 x 500 ms van duoi 6 giay cho cua bootloader */
#define RADAR_TIMEOUT 100

/* ------------------------------------------------------------------ */
/* Trang thai                                                          */
/* ------------------------------------------------------------------ */
static ring_buffer_t  g_rx;          /* callback UART ghi, loop doc */
static proto_parser_t g_parser;
static uint8_t        g_seq;
static int            g_err_pct = 0; /* LOI n: lam hong n% goi gui di */

static struct {
  uint32_t sent, retries, nack_crc, timeouts, failed, injected, rx_bad;
} st;

static BLECharacteristic *g_status = nullptr;
static BLEServer         *g_server = nullptr;
static volatile bool      g_connected = false;
static QueueHandle_t      g_cmd_q;
struct CmdMsg { char s[64]; };   /* lenh tu dien thoai (BLE) */

/* Khai bao kieu o dau file: Arduino tu chen prototype ham len truoc ham dau tien */
enum TxResult { TX_ACK, TX_NACK, TX_TIMEOUT };
struct Reply { uint8_t data[PROTO_MAX_PAYLOAD]; uint8_t len; uint8_t err; };

static volatile bool g_bl_hello = false;   /* vua nhan BL_HELLO */
static bool          g_bl_app_valid = false;

/* Ket qua sau khi nap: ECU bao qua EVENT (-1 = chua nhan) */
static int g_ev_confirmed = -1;   /* version vua chay on 3 giay, tu xac nhan */
static int g_ev_rollback = -1;    /* version bootloader vua chep ve (ban moi bi loi) */

/* ------------------------------------------------------------------ */
/* In ra console va gui ve dien thoai                                  */
/* ------------------------------------------------------------------ */
static void ble_notify(const char *msg)
{
  if (!g_connected || !g_status) return;
  char line[260];
  snprintf(line, sizeof(line), "%s\n", msg);   /* xuong dong: dashboard ghep cac goi thanh dong */
  msg = line;
  size_t n = strlen(msg);
  size_t chunk = 20;                           /* MTU mac dinh 23 -> 20 byte du lieu */
  if (g_server) {
    uint16_t mtu = g_server->getPeerMTU(g_server->getConnId());
    if (mtu > 23) chunk = mtu - 3;               /* dien thoai xin MTU lon thi gui ca cau */
  }
  if (chunk > 180) chunk = 180;
  for (size_t i = 0; i < n; i += chunk) {
    size_t k = (n - i > chunk) ? chunk : n - i;
    g_status->setValue((uint8_t *)msg + i, k);
    g_status->notify();
    delay(8);
  }
}

static void glog(const char *tag, const char *fmt, ...)
{
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  Serial.printf("[%s] %s\n", tag, buf);
}

/* In console + gui dien thoai */
static void reply(const char *fmt, ...)
{
  char buf[200];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  Serial.printf("[GW ] >> %s\n", buf);
  ble_notify(buf);
}

/* Bang dong ho (dashboard): lenh DASH 1 bat, ESP32 tu hoi ECU 4 lan/giay va day JSON */
static volatile bool g_dash_ble = false;   /* gui JSON qua BLE */
static bool          g_dash_usb = false;   /* gui JSON qua USB (du phong khi laptop khong co BLE) */

static void dash_send(const char *json)
{
  if (g_dash_ble) ble_notify(json);
  if (g_dash_usb) Serial.println(json);
}

/* pha: 0 = dang nap, 1 = nap xong, ECU dang chay thu ban moi, 2 = ban moi loi, dang quay ve ban cu */
static void dash_fota(int pct, const char *name, int phase)
{
  char j[64];
  snprintf(j, sizeof(j), "{\"p\":%d,\"f\":\"%s\",\"k\":%d}", pct, name, phase);
  dash_send(j);
}

/* Soi goi tin: bang dong ho dang mo thi in moi goi chay tren day UART thanh 1 dong JSON
 *   {"u":">" ESP32 -> ECU hoac "<" ECU -> ESP32, "n":so byte, "h":"hex", "r":lan gui lai, "z":vi tri byte bi lam hong}
 *   {"u":"t","s":seq,"y":loai goi,"ms":ms}: cho het gio ma khong co tra loi
 * Goi dai (FW_DATA) chi in 14 byte dau + 2 byte CRC. Goi hoi trang thai 4 lan/giay cua bang dong ho
 * thi khong in (g_pk_quiet), de man hinh chi con cac goi co y nghia. */
static bool g_pk_quiet = false;

static void pk_tap(char dir, const uint8_t *b, uint16_t n, int retry, uint16_t flip)
{
  if (!g_dash_ble && !g_dash_usb) return;
  char hex[48];
  size_t k = 0;
  uint16_t head = (n > 20) ? 14 : n;
  for (uint16_t i = 0; i < head; i++) k += snprintf(hex + k, sizeof(hex) - k, "%02X", b[i]);
  if (n > 20) snprintf(hex + k, sizeof(hex) - k, "-%02X%02X", b[n - 2], b[n - 1]);
  char j[112];
  snprintf(j, sizeof(j), "{\"u\":\"%c\",\"n\":%u,\"h\":\"%s\",\"r\":%d,\"z\":%u}", dir, n, hex, retry, flip);
  dash_send(j);
}

static void pk_timeout(uint8_t seq, uint8_t type, uint32_t ms)
{
  if (g_pk_quiet || (!g_dash_ble && !g_dash_usb)) return;
  char j[64];
  snprintf(j, sizeof(j), "{\"u\":\"t\",\"s\":%u,\"y\":%u,\"ms\":%lu}", seq, type, (unsigned long)ms);
  dash_send(j);
}

/* Noi them vao cuoi chuoi s (dung luong cap), khong bao gio tran */
static void sappend(char *s, size_t cap, const char *fmt, ...)
{
  size_t n = strlen(s);
  if (n + 1 >= cap) return;
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(s + n, cap - n, fmt, ap);
  va_end(ap);
}

/* ------------------------------------------------------------------ */
/* MPU6050 (tro choi lai thu tren web): nghieng module de danh lai      */
/* ------------------------------------------------------------------ */
static bool g_mpu = false;              /* da thay MPU6050 tren I2C */
static uint8_t g_mpu_addr = MPU_ADDR;   /* 0x68, hoac 0x69 neu chan AD0 noi 3V3 */

static bool mpu_write(uint8_t reg, uint8_t val)
{
  Wire.beginTransmission(g_mpu_addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

/* Thanh ghi WHO_AM_I (0x75): MPU6050 tra 0x68, ban nhai MPU6500 0x70, MPU9250 0x71 (cung doc duoc gia toc) */
static int mpu_who()
{
  Wire.beginTransmission(g_mpu_addr);
  Wire.write(0x75);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(g_mpu_addr, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

/* Danh thuc (mac dinh MPU6050 ngu), loc thong thap ~44 Hz cho bot rung tay, do gia toc +-2g.
 * Thu dia chi 0x68 roi 0x69. */
static bool mpu_init()
{
  for (uint8_t a = MPU_ADDR; a <= MPU_ADDR + 1; a++) {
    g_mpu_addr = a;
    if (mpu_write(0x6B, 0x00) && mpu_write(0x1A, 0x03) && mpu_write(0x1C, 0x00)) return true;
  }
  g_mpu_addr = MPU_ADDR;
  return false;
}

/* Doc gia toc 3 truc: thanh ghi 0x3B..0x40, moi truc 2 byte, byte cao truoc */
static bool mpu_read(int16_t a[3])
{
  Wire.beginTransmission(g_mpu_addr);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(g_mpu_addr, (uint8_t)6) != 6) return false;
  for (int i = 0; i < 3; i++) {
    int hi = Wire.read();
    int lo = Wire.read();
    a[i] = (int16_t)((hi << 8) | lo);
  }
  return true;
}

/* Bang dong ho dang mo: 20 lan/giay gui gia toc 3 truc {"g":[ax,ay,az]}, don vi 0,01 g; web tu tinh goc lai.
 * Chua thay MPU thi 2 giay thu lai 1 lan (cam vao sau cung duoc). */
static void mpu_task()
{
  static uint32_t t_next = 0;
  static bool told = false;               /* chi bao "chua thay" 1 lan, khong in lien tuc */
  if ((int32_t)(millis() - t_next) < 0) return;
  if (!g_mpu) {
    t_next = millis() + 2000;
    if (mpu_init()) {
      g_mpu = true;
      glog("MPU", "Da thay MPU6050 o 0x%02X (WHO_AM_I 0x%02X): nghieng de lai xe tren web", g_mpu_addr, mpu_who() & 0xFF);
    } else if (!told) {
      told = true;
      glog("MPU", "Chua thay MPU6050 (SDA D21, SCL D22). Khong bat buoc: web lai bang phim. Go I2C de quet");
    }
    return;
  }
  t_next = millis() + (g_dash_ble ? 100 : 50);   /* qua BLE gui thua hon: 10 lan/giay */
  if (!g_dash_ble && !g_dash_usb) return;
  int16_t a[3];
  /* Ca 3 truc = 0: module vua mat dien roi co lai nen dang ngu, phai danh thuc lai */
  if (!mpu_read(a) || (a[0] == 0 && a[1] == 0 && a[2] == 0)) {
    g_mpu = false;
    glog("MPU", "Mat MPU6050: go I2C de biet day nao ho");
    return;
  }
  char j[40];
  snprintf(j, sizeof(j), "{\"g\":[%d,%d,%d]}", a[0] / 164, a[1] / 164, a[2] / 164);   /* 16384 = 1 g */
  dash_send(j);
}

static void i2c_begin(int sda, int scl)
{
  Wire.begin(sda, scl, 400000);
  Wire.setTimeOut(20);
}

/* Quet moi dia chi I2C, ghi dia chi co thiet bi tra loi vao cuoi t. Tra ve so thiet bi */
static int i2c_scan(char *t, size_t cap)
{
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { sappend(t, cap, " 0x%02X", a); n++; }
  }
  return n;
}

/* Lenh I2C: khong thay MPU6050 thi chi ra day nao sai.
 * Module co dien thi dien tro tren module keo SDA, SCL len 3V3. ESP32 keo nhe 2 chan xuong GND
 * roi doc: chan nao van la 1 thi day do noi toi module co dien, la 0 thi day ho. */
static void i2c_check()
{
  char t[190] = "I2C: thay";
  if (i2c_scan(t, sizeof(t)) > 0) {
    if (!g_mpu) g_mpu = mpu_init();
    if (g_mpu) sappend(t, sizeof(t), " | MPU6050 dang chay o 0x%02X", g_mpu_addr);
    else sappend(t, sizeof(t), " | khong phai MPU6050 (phai la 0x68 hoac 0x69)");
    reply("%s", t);
    return;
  }

  char tmp[32] = "";
  Wire.end();
  i2c_begin(MPU_SCL_PIN, MPU_SDA_PIN);      /* thu dao 2 day */
  bool swapped = i2c_scan(tmp, sizeof(tmp)) > 0;
  Wire.end();
  pinMode(MPU_SDA_PIN, INPUT_PULLDOWN);
  pinMode(MPU_SCL_PIN, INPUT_PULLDOWN);
  delay(5);
  bool sda = digitalRead(MPU_SDA_PIN), scl = digitalRead(MPU_SCL_PIN);
  i2c_begin(MPU_SDA_PIN, MPU_SCL_PIN);      /* tra lai nhu cu */

  const char *why;
  if (swapped)           why = "SDA va SCL cam NGUOC, doi cho 2 day";
  else if (!sda && !scl) why = "module chua co dien (VCC-3V3, GND), chua cam hoac chua han chan";
  else if (!sda)         why = "ho day SDA (D21)";
  else if (!scl)         why = "ho day SCL (D22)";
  else                   why = "day co dien ma chip khong tra loi: xem GND va moi han";
  reply("I2C: khong thay MPU6050. SDA(D21)=%d SCL(D22)=%d: %s", sda, scl, why);
}

/* ------------------------------------------------------------------ */
/* UART: callback cua driver day byte vao circular buffer tu viet      */
/* ------------------------------------------------------------------ */
static void on_uart_rx()
{
  while (Serial2.available()) {
    rb_put(&g_rx, (uint8_t)Serial2.read());
  }
}

static const char *rb_reason(uint8_t r)
{
  switch (r) {
    case RB_CRC_FAIL:    return "tai ve bi hong (CRC32 sai)";
    case RB_ABORTED:     return "nap do dang (mat ket noi)";
    case RB_WATCHDOG:    return "bi treo (watchdog reset)";
    case RB_NO_CONFIRM:  return "khoi dong lai truoc khi tu xac nhan";
    case RB_APP_INVALID: return "bi hong (vd mat dien luc nap)";
    default:             return "bi loi";
  }
}

/* Vi sao hop den giu lai doan nay */
static const char *bb_reason(uint8_t why)
{
  switch (why) {
    case BB_CRASH: return "va cham";
    case BB_BRAKE: return "tu phanh";
    case BB_DODGE: return "tu ne";
    default:       return "chua co su co, 5 giay vua roi";
  }
}

/* Goi tin ECU tu gui (khong phai tra loi): EVENT, BL_HELLO */
static void handle_unsolicited(const proto_frame_t *f)
{
  if (f->type == T_BL_HELLO && f->len >= 2) {
    bool first = !g_bl_hello;
    g_bl_hello = true;
    g_bl_app_valid = f->payload[1] != 0;
    if (first) {
      char bk[12] = "khong co";
      if (f->len >= 3 && f->payload[2]) snprintf(bk, sizeof(bk), "v%u", f->payload[2]);
      glog("GW ", "BL_HELLO: ECU dang o bootloader, app %s, ban du phong %s",
           g_bl_app_valid ? "hop le" : "KHONG hop le (cho nap)", bk);
    }
  } else if (f->type == T_EVENT && f->len >= 1) {
    switch (f->payload[0]) {
      case EV_AUTO_HEAD_ON:  reply("Troi toi: ECU tu BAT den pha"); break;
      case EV_AUTO_HEAD_OFF: reply("Troi sang: ECU tu TAT den pha"); break;
      case EV_HARD_BRAKE:
        reply("PHANH GAP %u -> %u km/h: ECU tu bat den khan cap",
              f->len >= 3 ? f->payload[1] : 0, f->len >= 3 ? f->payload[2] : 0);
        break;
      case EV_OVERSPEED:
        reply("Canh bao: qua toc do (%u km/h)", f->len >= 2 ? f->payload[1] : 0);
        break;
      case EV_ADAS: {                       /* ECU vua tu can thiep, hoac vua nha phanh */
        uint8_t m = f->len >= 4 ? f->payload[1] : 0;
        if (m == ADAS_OFF) reply("ADAS: duong trong, di tiep");
        else reply("ADAS TU %s: dang %u km/h, vat can cach %u m",
                   m == ADAS_BRAKE ? "PHANH" : m == ADAS_LEFT ? "NE sang TRAI" : "NE sang PHAI", f->payload[2], f->payload[3]);
        break;
      }
      case EV_BLACKBOX:                     /* v3: vua co su co, ECU da chup lai 5 giay cuoi */
        reply("HOP DEN da giu 5 giay cuoi (%s). Gui HOPDEN de xem", bb_reason(f->len >= 2 ? f->payload[1] : 0));
        break;
      case EV_APP_STARTED:
        glog("GW ", "ECU khoi dong app v%u", f->len >= 2 ? f->payload[1] : 0);
        g_bl_hello = false;
        break;
      case EV_APP_CONFIRMED:
        g_ev_confirmed = f->len >= 2 ? f->payload[1] : 0;
        glog("GW ", "ECU: v%d chay on 3 giay, tu xac nhan", g_ev_confirmed);
        break;
      case EV_ROLLBACK:
        if (f->len >= 4) {
          g_ev_rollback = f->payload[3];
          if (f->payload[2]) reply("ECU TU QUAY VE BAN CU v%u: ban moi v%u %s",
                                   f->payload[3], f->payload[2], rb_reason(f->payload[1]));
          else reply("ECU TU QUAY VE BAN CU v%u: app %s", f->payload[3], rb_reason(f->payload[1]));
        }
        break;
      default: glog("GW ", "EVENT 0x%02X", f->payload[0]); break;
    }
  }
}

/* Doc het byte trong buffer. Tra ve true neu co 1 goi dung CRC (de trong *out). */
static bool poll_frame(proto_frame_t *out)
{
  uint8_t b;
  while (rb_get(&g_rx, &b)) {
    proto_rx_t r = proto_parse_byte(&g_parser, b, millis());
    if (r == PROTO_RX_FRAME) {
      *out = g_parser.frame;
      if (!(g_pk_quiet && (out->type == T_ACK || out->type == T_NACK))) {
        uint8_t raw[PROTO_MAX_FRAME];   /* dong goi lai y nhu tren day (CRC da dung) de in */
        pk_tap('<', raw, proto_build(raw, out->seq, out->type, out->payload, out->len), 0, 0);
      }
      return true;
    }
    if (r == PROTO_RX_BAD_CRC) st.rx_bad++;
  }
  return false;
}

/* ------------------------------------------------------------------ */
/* Gui 1 goi va cho ACK/NACK (stop-and-wait), gui lai khi loi           */
/* ------------------------------------------------------------------ */

static TxResult transact(uint8_t type, const uint8_t *pl, uint8_t len, Reply *rep,
                         int tries, uint32_t timeout_ms)
{
  uint8_t seq = g_seq++;
  uint8_t buf[PROTO_MAX_FRAME];
  proto_frame_t f;

  bool radar = type == T_RADAR;           /* chi gui 1 lan: mat thi bo, 100 ms sau co goi moi hon */
  for (int attempt = 1; attempt <= tries; attempt++) {
    uint16_t n = proto_build(buf, seq, type, pl, len);
    st.sent++;
    if (attempt > 1) st.retries++;

    uint16_t flip = 0;
    if (g_err_pct > 0 && (int)random(100) < g_err_pct) {   /* gia loi duong truyen */
      uint16_t i = 1 + random(n - 1);
      buf[i] ^= (uint8_t)(1u << random(8));
      st.injected++;
      flip = i;
    }
    Serial2.write(buf, n);
    if (!g_pk_quiet) pk_tap('>', buf, n, attempt - 1, flip);

    uint32_t t0 = millis();
    bool retry = false;
    while (!retry && millis() - t0 < timeout_ms) {
      if (!poll_frame(&f)) { delay(1); continue; }
      bool mine = (f.type == T_ACK || f.type == T_NACK) && f.len >= 1 && f.payload[0] == seq;
      if (!mine) { handle_unsolicited(&f); continue; }

      if (f.type == T_ACK) {
        if (rep) {
          rep->len = f.len - 1;
          memcpy(rep->data, &f.payload[1], rep->len);
          rep->err = 0;
        }
        if (attempt > 1) glog("GW ", "%s seq=%u -> ACK (sau %d lan gui lai)",
                              proto_type_name(type), seq, attempt - 1);
        return TX_ACK;
      }
      uint8_t err = f.len >= 2 ? f.payload[1] : 0;
      if (err == E_BAD_CRC) {
        st.nack_crc++;
        if (!radar) glog("GW ", "%s seq=%u -> NACK BAD_CRC, gui lai lan %d",
                         proto_type_name(type), seq, attempt);
        retry = true;
      } else {
        if (rep) rep->err = err;
        return TX_NACK;
      }
    }
    if (!retry) {
      st.timeouts++;
      pk_timeout(seq, type, timeout_ms);
      if (!radar) glog("GW ", "%s seq=%u -> khong co tra loi sau %lums, gui lai lan %d",
                       proto_type_name(type), seq, (unsigned long)timeout_ms, attempt);
    }
  }
  if (!radar) st.failed++;
  return TX_TIMEOUT;
}

static bool simple_cmd(uint8_t type, const uint8_t *pl, uint8_t len, Reply *rep)
{
  Reply tmp;
  if (!rep) rep = &tmp;
  TxResult r = transact(type, pl, len, rep, CMD_TRIES, CMD_TIMEOUT);
  if (r == TX_ACK) return true;
  if (r == TX_NACK) reply("ECU tu choi %s: %s", proto_type_name(type), proto_err_name(rep->err));
  else reply("ECU khong tra loi (kiem tra day UART, GND)");
  return false;
}

/* ------------------------------------------------------------------ */
/* FOTA                                                                */
/* ------------------------------------------------------------------ */
static int query_version()
{
  Reply r;
  if (transact(T_GET_VERSION, nullptr, 0, &r, CMD_TRIES, CMD_TIMEOUT) == TX_ACK && r.len >= 2)
    return r.data[1];
  return -1;
}

static void dash_poll()
{
  static uint32_t t_next = 0;
  if (!g_dash_ble && !g_dash_usb) return;
  if ((int32_t)(millis() - t_next) < 0) return;

  Reply r;
  g_pk_quiet = true;                      /* goi hoi dinh ky: khong in len man soi goi tin */
  TxResult tr = transact(T_GET_STATUS, nullptr, 0, &r, CMD_TRIES, CMD_TIMEOUT);
  g_pk_quiet = false;
  t_next = millis() + (tr == TX_ACK ? 250 : 1000);
  uint8_t d[16] = { 0 };                  /* v3 tra 16 byte (them cruise, va cham, ADAS), ban cu 13 */
  if (tr == TX_ACK) memcpy(d, r.data, r.len < sizeof(d) ? r.len : sizeof(d));
  int v = (tr == TX_ACK) ? d[4] : (tr == TX_NACK ? 0 : -1);   /* 0: dang o bootloader, -1: khong tra loi */

  char j[240];
  snprintf(j, sizeof(j),
           "{\"v\":%d,\"s\":%u,\"d\":%u,\"h\":%u,\"t\":%u,\"l\":%u,\"m\":%u,\"n\":%u,"
           "\"b\":%u,\"e\":%u,\"o\":%u,\"c\":%u,\"x\":%u,\"a\":%u,\"q\":[%lu,%lu,%lu,%lu,%lu,%d]}",
           v, d[0], d[1], d[2], d[3], (unsigned)((d[5] << 8) | d[6]), d[7],
           (unsigned)((d[8] << 8) | d[9]), d[10], d[11], d[12], d[13], d[14], d[15],
           (unsigned long)st.sent, (unsigned long)st.retries, (unsigned long)st.nack_crc,
           (unsigned long)st.timeouts, (unsigned long)st.failed, g_err_pct);
  dash_send(j);
}

/* Radar ao cho ADAS cua ECU v3: bang dong ho gui "RADAR <vat can cach bao nhieu m, 255 = duong trong> <co>"
 * 10 lan/giay. ECU tra quyet dinh ngay trong ACK, ESP32 day ve web: {"r":[che do,km/h,m can de phanh,m can de ne]} */
static void do_radar(const char *cmd)
{
  int m = RADAR_CLEAR, flags = 0;
  if (sscanf(cmd, "RADAR %d %d", &m, &flags) < 1) return;
  uint8_t pl[2] = { (uint8_t)constrain(m, 0, 255), (uint8_t)flags };
  Reply r;
  g_pk_quiet = true;                      /* 10 goi/giay: khong in len man soi goi tin */
  TxResult tr = transact(T_RADAR, pl, 2, &r, 1, RADAR_TIMEOUT);
  g_pk_quiet = false;
  if (tr != TX_ACK || r.len < 4) return;
  char j[40];
  snprintf(j, sizeof(j), "{\"r\":[%u,%u,%u,%u]}", r.data[0], r.data[1], r.data[2], r.data[3]);
  dash_send(j);
}

/* Doc hop den cua ECU v3. ACK: [ly do][vat can cach m][so dong n][n x (km/h, bits)], 100 ms 1 dong, cu nhat truoc.
 * Dien thoai nhan 1 cau (toc do tung giay), bang dong ho nhan ca khoi {"bb":"hex"} de ve do thi. */
static void do_blackbox()
{
  Reply r;
  TxResult tr = transact(T_BLACKBOX, nullptr, 0, &r, CMD_TRIES, CMD_TIMEOUT);
  if (tr == TX_NACK && r.err == E_UNKNOWN_TYPE) { reply("ECU v%d chua co hop den (NAP 3 de co)", query_version()); return; }
  if (tr == TX_NACK) { reply("ECU tu choi BLACKBOX: %s", proto_err_name(r.err)); return; }
  if (tr != TX_ACK) { reply("ECU khong tra loi (kiem tra day UART, GND)"); return; }
  int n = r.len >= 3 ? r.data[2] : 0;
  if (n == 0 || n > (int)BB_ROWS || r.len < 3 + 2 * n) { reply("Hop den chua co gi"); return; }

  char t[120] = "";
  for (int s = (n - 1) / 10; s >= 0; s--)   /* 10 dong = 1 giay */
    sappend(t, sizeof(t), "%s%ds %u", t[0] ? " | " : "", s, r.data[3 + 2 * (n - 1 - 10 * s)]);
  reply("HOP DEN (%s), km/h tung giay: %s", bb_reason(r.data[0]), t);

  char j[2 * (3 + 2 * BB_ROWS) + 16] = "{\"bb\":\"";
  for (int i = 0; i < 3 + 2 * n; i++) sappend(j, sizeof(j), "%02X", r.data[i]);
  sappend(j, sizeof(j), "\"}");
  dash_send(j);
}

static const fw_image_t *find_image(const char *name)
{
  for (int i = 0; i < FW_IMAGE_COUNT; i++)
    if (strcmp(FW_IMAGES[i].name, name) == 0) return &FW_IMAGES[i];
  return nullptr;
}

static bool wait_bl_hello(uint32_t ms)
{
  proto_frame_t f;
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    if (g_bl_hello) return true;
    if (poll_frame(&f)) handle_unsolicited(&f);
    else delay(2);
  }
  return g_bl_hello;
}

/* Doc goi tu ECU toi da ms, dung som khi ECU bao da xac nhan hoac da quay ve ban cu */
static void wait_outcome(uint32_t ms)
{
  proto_frame_t f;
  uint32_t t0 = millis();
  while (millis() - t0 < ms && g_ev_confirmed < 0 && g_ev_rollback < 0) {
    if (poll_frame(&f)) handle_unsolicited(&f);
    else delay(2);
  }
}

/* Ban moi khong vao duoc: cho bootloader chep ban cu ve roi bao ket qua */
static void wait_rollback(uint32_t ms)
{
  wait_outcome(ms);
  if (g_ev_rollback >= 0) return;           /* handle_unsolicited da bao "ECU TU QUAY VE ..." */
  int v = query_version();
  if (v > 0) reply("ECU dang chay v%d", v);
  else if (v == 0) reply("ECU dang o bootloader, khong co ban du phong: hay NAP lai");
  else reply("ECU khong tra loi");
}

/* corrupt: dao 1 byte (gia file tai ve bi hong). cut: ngung gui o giua (gia mat ket noi). */
static void do_update_steps(const fw_image_t *img, bool corrupt, bool cut)
{
  uint32_t sent0 = st.sent, retry0 = st.retries, fail0 = st.failed;
  int before = query_version();
  glog("GW ", "Cap nhat %s%s (%lu byte, CRC32 0x%08lX), ECU dang chay v%d",
       img->name, corrupt ? " (CO TINH HONG)" : cut ? " (SE NGAT GIUA CHUNG)" : "", (unsigned long)img->size,
       (unsigned long)img->crc32, before);

  /* 1. Xin vao che do cap nhat */
  Reply r;
  g_bl_hello = false;
  TxResult tr = transact(T_ENTER_UPDATE, nullptr, 0, &r, FW_TRIES, CMD_TIMEOUT);
  if (tr == TX_NACK && r.err == E_MOVING) {
    Reply s;
    int kmh = -1;
    if (transact(T_GET_STATUS, nullptr, 0, &s, CMD_TRIES, CMD_TIMEOUT) == TX_ACK && s.len >= 1) kmh = s.data[0];
    reply("Tu choi cap nhat: xe dang chay %d km/h", kmh);
    return;
  }
  if (tr != TX_ACK) { reply("Khong vao duoc che do cap nhat"); return; }

  /* 2. Cho bootloader chao */
  if (!wait_bl_hello(4000)) { reply("Khong thay bootloader tra loi"); return; }
  reply("Bat dau nap %s...", img->name);
  dash_fota(0, img->name, 0);
  g_ev_confirmed = g_ev_rollback = -1;

  /* 3. FW_START */
  uint8_t pl[4 + FW_CHUNK_SIZE];
  put_u32(&pl[0], img->size);
  put_u32(&pl[4], img->crc32);
  put_u16(&pl[8], img->version);
  tr = transact(T_FW_START, pl, 10, &r, CMD_TRIES, 3000);  /* lan dau bootloader chep ban cu sang vung du phong */
  if (tr != TX_ACK) {
    reply("FW_START that bai: %s", tr == TX_NACK ? proto_err_name(r.err) : "timeout");
    return;
  }

  /* 4. FW_DATA tung khuc 128 byte */
  uint32_t bad_at = img->size / 2;       /* NAP LOI: dao 1 byte o giua image */
  int last_pct = -1;
  for (uint32_t off = 0; off < img->size; off += FW_CHUNK_SIZE) {
    uint32_t n = img->size - off;
    if (n > FW_CHUNK_SIZE) n = FW_CHUNK_SIZE;
    put_u32(&pl[0], off);
    memcpy(&pl[4], img->data + off, n);
    if (corrupt && bad_at >= off && bad_at < off + n) pl[4 + (bad_at - off)] ^= 0xFF;

    if (cut && off >= img->size / 2) {     /* NAP NGAT: im lang luon, ECU phai tu xu ly */
      int at = (int)(off * 100 / img->size);
      reply("Gia mat ket noi o %d%%: ngung gui. Bootloader cho 6 giay roi tu quay ve ban cu...", at);
      dash_fota(at, img->name, 2);
      wait_rollback(12000);
      return;
    }

    tr = transact(T_FW_DATA, pl, (uint8_t)(4 + n), &r, FW_TRIES, CMD_TIMEOUT);
    if (tr != TX_ACK) {
      reply("Loi o offset %lu: %s. Huy, ECU quay ve ban cu...", (unsigned long)off,
            tr == TX_NACK ? proto_err_name(r.err) : "mat ket noi");
      dash_fota((int)(off * 100 / img->size), img->name, 2);
      transact(T_FW_ABORT, nullptr, 0, nullptr, 2, CMD_TIMEOUT);
      wait_rollback(12000);
      return;
    }
    int pct = (int)((off + n) * 100 / img->size);
    dash_fota(pct, img->name, 0);
    if (pct / 10 != last_pct / 10) {
      glog("GW ", "FW_DATA %3d%%", pct);
      if (pct / 25 != last_pct / 25) {
        char m[24];
        snprintf(m, sizeof(m), "Nap %d%%", pct);
        ble_notify(m);
      }
      last_pct = pct;
    }
  }

  /* 5. FW_END: bootloader kiem tra CRC32 ca image */
  tr = transact(T_FW_END, nullptr, 0, &r, FW_TRIES, 1500);
  if (tr == TX_NACK && r.err == E_IMAGE_CRC_FAIL) {
    reply("Bootloader TU CHOI: CRC32 sai -> chep lai ban cu...");
    dash_fota(100, img->name, 2);
    wait_rollback(8000);
    return;
  }
  if (tr != TX_ACK) {
    reply("FW_END khong duoc xac nhan, cho xem ECU ra sao...");
    dash_fota(100, img->name, 2);
    wait_rollback(12000);
    return;
  }
  uint32_t pk = st.sent - sent0, rt = st.retries - retry0, lost = st.failed - fail0;
  glog("GW ", "FW_END -> ACK (%lu goi, %lu gui lai, %lu mat). ECU khoi dong ban moi",
       (unsigned long)pk, (unsigned long)rt, (unsigned long)lost);
  reply("Nap xong %s. ECU chay thu: phai chay on 3 giay moi giu lai...", img->name);
  dash_fota(100, img->name, 1);

  /* 6. Cho ECU chay thu: ban moi tu xac nhan sau 3 giay, con treo thi watchdog reset
   *    va bootloader tu chep ban cu ve (bao bang EV_ROLLBACK). */
  wait_outcome(8000);
  if (g_ev_confirmed == img->version) {
    reply("Phien ban: %d -> %d OK (chay on 3 giay, da xac nhan)", before, img->version);
  } else if (g_ev_rollback < 0) {
    int after = query_version();          /* khong nghe thay su kien: hoi truc tiep */
    if (after == img->version) reply("Phien ban: %d -> %d OK", before, after);
    else reply("Nap xong nhung ECU bao v%d", after);
  }
}

static void do_update(const fw_image_t *img, bool corrupt, bool cut)
{
  do_update_steps(img, corrupt, cut);
  dash_fota(-1, "", 0);           /* dashboard an thanh tien trinh */
}

/* ------------------------------------------------------------------ */
/* Xu ly lenh                                                          */
/* ------------------------------------------------------------------ */
static void print_help()
{
  reply("Lenh: PHA BAT|TAT|TUDONG, XINHAN TRAI|PHAI|KHANCAP|TAT, TRANGTHAI, PHIENBAN, "
        "NAP 1|2|3|4|LOI|NGAT, CRUISE <20-120>|+|-|TAT, HOPDEN, VACHAM, LOI <0-50>, NGUONG <400-4000>, THONGKE, I2C");
}

static void handle_command(String cmd, const char *src)
{
  cmd.trim();
  cmd.toUpperCase();
  if (cmd.length() == 0) return;
  if (cmd.startsWith("RADAR")) { do_radar(cmd.c_str()); return; }   /* 10 lan/giay: khong ghi nhat ky */
  glog(src, "Lenh: %s", cmd.c_str());

  uint8_t pl[2];
  Reply r;

  if (cmd == "PHA BAT" || cmd == "PHA TAT" || cmd == "PHA TUDONG" || cmd == "PHA TU DONG") {
    static const char *mode_name[] = { "TAT", "BAT", "TU DONG (toi thi tu bat)" };
    pl[0] = LIGHT_HEAD;
    pl[1] = (cmd == "PHA BAT") ? HEAD_ON : (cmd == "PHA TAT") ? HEAD_OFF : HEAD_AUTO;
    TxResult tr = transact(T_SET_LIGHT, pl, 2, &r, CMD_TRIES, CMD_TIMEOUT);
    if (tr == TX_ACK) reply("Den pha: %s", mode_name[pl[1]]);
    else if (tr == TX_NACK && r.err == E_BAD_PARAM && pl[1] == HEAD_AUTO)
      reply("ECU v1 chua co che do TU DONG (NAP 2 de co)");
    else if (tr == TX_NACK) reply("ECU tu choi SET_LIGHT: %s", proto_err_name(r.err));
    else reply("ECU khong tra loi (kiem tra day UART, GND)");
  } else if (cmd.startsWith("NGUONG")) {
    String num = cmd.substring(6);
    num.trim();
    int v = num.toInt();
    if (num.length() == 0 || v < 400 || v > 4000) {
      reply("Cu phap: NGUONG <400-4000>. Xem so 'anh sang' bang TRANGTHAI: de sang va che tay, chon so o giua.");
      return;
    }
    uint8_t pp[3];
    pp[0] = PARAM_DARK_ON;
    put_u16(&pp[1], (uint16_t)v);
    if (simple_cmd(T_SET_PARAM, pp, 3, &r))
      reply("Nguong troi toi: %d (sang lai khi duoi %d)", v, v - 300);
  } else if (cmd.startsWith("XINHAN")) {
    pl[0] = LIGHT_TURN;
    if (cmd == "XINHAN TRAI") pl[1] = TURN_LEFT;
    else if (cmd == "XINHAN PHAI") pl[1] = TURN_RIGHT;
    else if (cmd == "XINHAN TAT") pl[1] = TURN_OFF;
    else if (cmd == "XINHAN KHANCAP" || cmd == "XINHAN KHAN CAP") pl[1] = TURN_HAZARD;
    else { print_help(); return; }
    static const char *names[] = { "TAT", "TRAI", "PHAI", "KHAN CAP (2 ben)" };
    if (simple_cmd(T_SET_LIGHT, pl, 2, &r)) reply("Xi nhan: %s", names[pl[1]]);
  } else if (cmd == "TRANGTHAI") {
    if (simple_cmd(T_GET_STATUS, nullptr, 0, &r) && r.len >= 7) {
      static const char *tn[] = { "tat", "trai", "phai", "KHAN CAP" };
      char t[180] = "";
      sappend(t, sizeof(t), "v%u | %ukm/h | troi %s | pha ", r.data[4], r.data[0], r.data[1] ? "TOI" : "sang");
      if (r.len >= 10 && r.data[7] == HEAD_AUTO) sappend(t, sizeof(t), "TU DONG, dang %s", r.data[2] ? "bat" : "tat");
      else sappend(t, sizeof(t), "%s", r.data[2] ? "bat" : "tat");
      sappend(t, sizeof(t), " | xi nhan %s", tn[r.data[3] & 3]);
      if (r.len >= 13) {
        if (r.data[11]) sappend(t, sizeof(t), " | KHAN CAP (phanh gap)");
        else if (r.data[10]) sappend(t, sizeof(t), " | dang phanh");
        if (r.data[12]) sappend(t, sizeof(t), " | QUA TOC DO");
      }
      if (r.len >= 15) {
        if (r.data[13]) sappend(t, sizeof(t), " | cruise %u km/h", (unsigned)r.data[13]);
        if (r.data[14]) sappend(t, sizeof(t), " | VA CHAM");
      }
      if (r.len >= 16 && r.data[15] >= ADAS_BRAKE)
        sappend(t, sizeof(t), " | ADAS dang %s", r.data[15] == ADAS_BRAKE ? "tu phanh" : "tu ne");
      sappend(t, sizeof(t), " | anh sang %u", (unsigned)((r.data[5] << 8) | r.data[6]));
      if (r.len >= 10) sappend(t, sizeof(t), "/nguong %u", (unsigned)((r.data[8] << 8) | r.data[9]));
      reply("%s", t);
    }
  } else if (cmd.startsWith("CRUISE")) {
    String arg = cmd.substring(6);
    arg.trim();
    uint8_t cp[2] = { CRUISE_SET, 0 };
    if (arg == "TAT" || arg == "OFF" || arg == "0") cp[0] = CRUISE_OFF;
    else if (arg == "+") cp[0] = CRUISE_UP;
    else if (arg == "-") cp[0] = CRUISE_DOWN;
    else {
      int v = arg.toInt();
      if (v < (int)CRUISE_MIN_KMH || v > (int)CRUISE_MAX_KMH) {
        reply("Cu phap: CRUISE <20-120> | CRUISE + | CRUISE - | CRUISE TAT");
        return;
      }
      cp[1] = (uint8_t)v;
    }
    TxResult tr = transact(T_CRUISE, cp, 2, &r, CMD_TRIES, CMD_TIMEOUT);
    if (tr == TX_ACK && r.len >= 1 && r.data[0])
      reply("Cruise: giu %u km/h (bien tro chi de chay nhanh hon)", (unsigned)r.data[0]);
    else if (tr == TX_ACK) reply("Cruise: TAT, xe giam toc dan");
    else if (tr == TX_NACK && r.err == E_UNKNOWN_TYPE) reply("ECU v%d chua co cruise control (NAP 3 de co)", query_version());
    else if (tr == TX_NACK && r.err == E_WRONG_STATE) reply("Cruise dang tat: go CRUISE <toc do> truoc");
    else if (tr == TX_NACK) reply("ECU tu choi CRUISE: %s", proto_err_name(r.err));
    else reply("ECU khong tra loi (kiem tra day UART, GND)");
  } else if (cmd == "VACHAM" || cmd == "VA CHAM") {
    uint8_t k = ALERT_CRASH;
    TxResult tr = transact(T_ALERT, &k, 1, &r, CMD_TRIES, CMD_TIMEOUT);
    if (tr == TX_ACK) reply("VA CHAM: ECU bat den khan cap + coi%s", (r.len >= 1 && r.data[0]) ? ", tat cruise" : "");
    else if (tr == TX_NACK && r.err == E_UNKNOWN_TYPE) reply("ECU v%d chua co canh bao va cham (NAP 3 de co)", query_version());
    else if (tr == TX_NACK) reply("ECU tu choi ALERT: %s", proto_err_name(r.err));
    else reply("ECU khong tra loi (kiem tra day UART, GND)");
  } else if (cmd == "HOPDEN" || cmd == "HOP DEN") {
    do_blackbox();
  } else if (cmd == "PHIENBAN") {
    int v = query_version();
    if (v == 0) reply("ECU dang o bootloader (chua co app hop le)");
    else if (v > 0) reply("ECU dang chay v%d", v);
    else reply("ECU khong tra loi");
  } else if (cmd.startsWith("NAP")) {
    String arg = cmd.substring(3);
    arg.trim();
    const fw_image_t *img = nullptr;
    bool corrupt = false, cut = false;
    if (arg == "1" || arg == "2" || arg == "3") img = find_image(("v" + arg).c_str());
    else if (arg == "4" || arg == "TREO") img = find_image("v4-treo");    /* ban moi co loi: treo khi chay */
    else if (arg == "LOI") { img = find_image("v3"); corrupt = true; }   /* v3 tai ve bi hong 1 byte */
    else if (arg == "NGAT") { img = find_image("v3"); cut = true; }      /* mat ket noi giua chung */
    if (img) do_update(img, corrupt, cut);
    else print_help();
  } else if (cmd.startsWith("LOI")) {
    int v = cmd.substring(3).toInt();
    g_err_pct = constrain(v, 0, 50);
    reply("Gia loi: lam hong %d%% goi gui di", g_err_pct);
  } else if (cmd == "DASH 1" || cmd == "DASH 0") {
    bool on = cmd == "DASH 1";
    if (strcmp(src, "BLE") == 0) g_dash_ble = on;
    else g_dash_usb = on;
    reply("Bang dong ho (%s): %s", src, on ? "BAT" : "TAT");
  } else if (cmd == "THONGKE") {
    reply("Gui %lu | gui lai %lu | NACK %lu | timeout %lu | mat %lu",
          (unsigned long)st.sent, (unsigned long)st.retries, (unsigned long)st.nack_crc,
          (unsigned long)st.timeouts, (unsigned long)st.failed);
    glog("GW ", "Gia loi %lu goi | nhan CRC sai %lu | tran buffer %lu",
         (unsigned long)st.injected, (unsigned long)st.rx_bad, (unsigned long)g_rx.overflow);
  } else if (cmd == "I2C") {              /* khong thay MPU6050 thi chi ra day nao sai */
    i2c_check();
  } else {
    print_help();
  }
}

/* ------------------------------------------------------------------ */
/* BLE                                                                 */
/* ------------------------------------------------------------------ */
class ServerCb : public BLEServerCallbacks {
  void onConnect(BLEServer *) override {
    g_connected = true;
    Serial.println("[BLE] Dien thoai da ket noi");
  }
  void onDisconnect(BLEServer *) override {
    g_connected = false;
    g_dash_ble = false;
    Serial.println("[BLE] Mat ket noi, quang ba lai");
    BLEDevice::startAdvertising();
  }
};

class CmdCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    String v = c->getValue();
    CmdMsg m;
    strncpy(m.s, v.c_str(), sizeof(m.s) - 1);
    m.s[sizeof(m.s) - 1] = 0;
    xQueueSend(g_cmd_q, &m, 0);   /* BLE task chi xep hang, loop() moi lam that */
  }
};

static void ble_init()
{
  BLEDevice::init(BLE_NAME);
  BLEDevice::setMTU(185);                      /* cho phep dien thoai thuong luong goi lon */
  BLEServer *srv = BLEDevice::createServer();
  g_server = srv;
  srv->setCallbacks(new ServerCb());
  BLEService *svc = srv->createService(UUID_SERVICE);

  BLECharacteristic *cmd = svc->createCharacteristic(
      UUID_CMD, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  cmd->setCallbacks(new CmdCb());

  g_status = svc->createCharacteristic(
      UUID_STATUS, BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ);
#if defined(CONFIG_BLUEDROID_ENABLED)
  g_status->addDescriptor(new BLE2902());
#endif
  g_status->setValue("ECU-GW san sang");

  svc->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(UUID_SERVICE);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
}

/* ------------------------------------------------------------------ */
void setup()
{
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("=== ECU-GW: bo trung tam ESP32 ===");

  rb_init(&g_rx);
  proto_parser_init(&g_parser);
  g_seq = (uint8_t)(esp_random() & 0xFF);   /* tranh trung SEQ cu cua ECU sau khi ESP32 reset */

  Serial2.setRxBufferSize(1024);
  Serial2.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  Serial2.onReceive(on_uart_rx);
  i2c_begin(MPU_SDA_PIN, MPU_SCL_PIN);

  g_cmd_q = xQueueCreate(8, sizeof(CmdMsg));
  ble_init();
  glog("BLE", "Dang quang ba ten \"%s\". Mo nRF Connect de ket noi.", BLE_NAME);
  char list[120] = "";
  for (int i = 0; i < FW_IMAGE_COUNT; i++)
    sappend(list, sizeof(list), "%s %lu byte  ", FW_IMAGES[i].name, (unsigned long)FW_IMAGES[i].size);
  glog("GW ", "Image co san: %s", list);
  Serial.println("Go HELP trong Serial Monitor (chon Newline) de xem lenh.");
}

void loop()
{
  CmdMsg m;
  if (xQueueReceive(g_cmd_q, &m, 0) == pdTRUE) {
    handle_command(String(m.s), "BLE");
  }

  static String line;
  while (Serial.available()) {            /* lenh go tu Serial Monitor */
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (line.length()) handle_command(line, "USB");
      line = "";
    } else if (line.length() < 60) {
      line += c;
    }
  }

  dash_poll();                            /* dashboard dang mo: hoi trang thai ECU */
  mpu_task();                             /* co MPU6050: gui goc nghieng cho tro choi lai thu */

  proto_frame_t f;                        /* goi ECU tu gui khi ranh */
  while (poll_frame(&f)) handle_unsolicited(&f);
  delay(2);
}
