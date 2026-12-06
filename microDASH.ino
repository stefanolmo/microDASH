/*
 * Waveshare ESP32-S3-Touch-LCD-1.28 (GC9A01 240x240 rotondo)
 * Legge via Modbus TCP da un inverter SolarEdge HD-Wave e mostra in kW:
 *   - produzione (potenza AC inverter)
 *   - energia immessa in rete (EXPORT) o prelevata (IMPORT), dal contatore SolarEdge
 *   - consumo casa = produzione - export
 *
 * Schermata 2 (swipe laterale): irrigazione Rain Bird ESP-RZX con modulo WiFi LNK.
 * Scegli zona e minuti, poi START (avvia la zona) / STOP (ferma l'irrigazione).
 *
 * Schermata 3 (swipe): glicemia da sensore Dexcom G7 con freccia di andamento, letta dal
 * servizio Dexcom Share (API NON ufficiale, la stessa usata da pydexcom/Nightscout).
 * NON usare questi dati per decisioni terapeutiche: puo' avere ritardi o interruzioni.
 * Fai sempre riferimento all'app/ricevitore Dexcom.
 *
 * Prerequisiti:
 *  - Modbus TCP abilitato sull'inverter (SetApp > Commissioning > Site Communication >
 *    Modbus TCP > Enable). Porta di default 1502, Unit ID 1.
 *  - Scheda e inverter sulla stessa rete (IP dell'inverter fisso/riservato sul router).
 *  - Per rete/consumo serve un contatore export/import SolarEdge collegato all'inverter
 *    (Modbus Meter 1, SunSpec model 20x).
 *  - Rain Bird: modulo LNK sulla rete, IP fisso e la password scelta nell'app Rain Bird.
 *  - Dexcom: nell'app Dexcom attiva "Condividi" con almeno un follower (altrimenti Share non e'
 *    attivo). Usa le credenziali del PAZIENTE, non quelle del follower.
 *  - Libreria "GFX Library for Arduino" (moononournation).
 *  - Board: ESP32S3 Dev Module.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <mbedtls/aes.h>
#include <mbedtls/sha256.h>
#include <Arduino_GFX_Library.h>

// ---------- CONFIGURAZIONE ----------
const char *WIFI_SSID     = "yourwifi";
const char *WIFI_PASSWORD = "yourpwd";
const char *INVERTER_IP   = "192.168.1.27";
const uint16_t INVERTER_PORT = 1502;
const uint8_t  MODBUS_UNIT   = 1;
const uint32_t POLL_MS       = 3000;    // non scendere sotto ~1 s

// SunSpec inverter (model 101/102/103): AC Power e relativo scale factor
const uint16_t REG_INV_W    = 40083;    // I_AC_Power (int16, W * 10^SF)
const uint16_t REG_INV_W_SF = 40084;    // I_AC_Power_SF
// SunSpec meter 1 (model 201-204): potenza attiva totale e scale factor
const uint16_t REG_MTR_W    = 40206;    // M_AC_Power
const uint16_t REG_MTR_W_SF = 40210;    // M_AC_Power_SF

// Segno del contatore: +1 se potenza positiva = immissione in rete, -1 se positiva = prelievo.
// Dipende dal verso di montaggio/configurazione del contatore: verificalo sul campo.
const int GRID_EXPORT_SIGN = +1;

// Rain Bird LNK
const char *RAINBIRD_IP       = "192.168.1.250";
const char *RAINBIRD_PASSWORD = "yourpwd";
const bool  RAINBIRD_HTTPS    = false;   // false = HTTP porta 80 (LNK1); true = HTTPS 443 (LNK2/firmware recenti)
const int   RAINBIRD_ZONES    = 6;       // numero di zone della centralina
// Alias delle zone: indice 0 = zona 1, ... Modifica qui i nomi (max 14 caratteri, solo ASCII:
// il font integrato non ha lettere accentate). Una stringa vuota "" = zona non usata:
// non viene mostrata e viene saltata quando si scorre con + e -.
const char *ZONE_ALIAS[RAINBIRD_ZONES] = {
  "SIEPE",   // zona 1
  "PERIMETRO",   // zona 2
  "PORTICO",   // zona 3
  "",   // zona 4
  "",   // zona 5
  "CISTERNA",   // zona 6
};
// Dexcom Share (credenziali in chiaro nello sketch: non condividere il file cosi' com'e')
const char *DEXCOM_USERNAME   = "yourmail";   // username, email o telefono (+39...)
const char *DEXCOM_PASSWORD   = "yourpwd";
const char *DEXCOM_ACCOUNT_ID = "";                  // opzionale: UUID account, se il login con username non funziona
const char *DEXCOM_BASE_URL   = "https://shareous1.dexcom.com/ShareWebServices/Services/";  // Europa/resto del mondo
                                                     // USA: https://share2.dexcom.com/ShareWebServices/Services/
const bool  DEXCOM_VERIFY_TLS = true;                // false = non verifica il certificato (solo se la connessione fallisce)
const int   GLUCOSE_STALE_MIN = 15;                  // oltre questi minuti il valore non viene piu' mostrato
// Soglie colore (mg/dL)
const int GL_URGENT_LOW = 55, GL_LOW = 70, GL_HIGH = 180, GL_VERY_HIGH = 250;
// Durate selezionabili (minuti)
const uint8_t MINUTES_PRESETS[] = {1, 2, 3, 5, 10, 15, 20, 30, 45, 60};
const int     N_PRESETS = sizeof(MINUTES_PRESETS) / sizeof(MINUTES_PRESETS[0]);

// ---------- Pin display e touch ----------
#define PIN_LCD_DC    8
#define PIN_LCD_CS    9
#define PIN_LCD_SCK   10
#define PIN_LCD_MOSI  11
#define PIN_LCD_RST   14
#define PIN_LCD_BL    2
#define PIN_I2C_SDA   6
#define PIN_I2C_SCL   7
#define PIN_TP_INT    5
#define PIN_TP_RST    13
#define CST816_ADDR   0x15

Arduino_DataBus *bus = new Arduino_ESP32SPI(PIN_LCD_DC, PIN_LCD_CS, PIN_LCD_SCK, PIN_LCD_MOSI, GFX_NOT_DEFINED);
Arduino_GFX *gfx = new Arduino_GC9A01(bus, PIN_LCD_RST, 0 /*rotation*/, true /*IPS*/);

#define C_BG     0x0000
#define C_TEXT   0xFFFF
#define C_GREEN  0x07E0
#define C_YELLOW 0xFFE0
#define C_RED    0xF800
#define C_GREY   0x8410
#define C_DIM    0x2104
#define C_ORANGE 0xFD20
#define C_BLUE   0x041F

// Definito qui in alto: il preprocessore Arduino genera i prototipi prima del primo
// codice, quindi i tipi usati nelle firme delle funzioni devono comparire prima.
// Campo di testo che si ridisegna solo se testo o colore cambiano (niente sfarfallio).
struct Field {
  int cx, cy, w, h;
  uint8_t size;
  char last[16];
  uint16_t lastColor;
};

struct TouchData { bool down; int x, y; };

// Ultima lettura Dexcom. trend: 0 none, 1 DoubleUp, 2 SingleUp, 3 FortyFiveUp, 4 Flat,
// 5 FortyFiveDown, 6 SingleDown, 7 DoubleDown, 8/9 non disponibile.
struct Glucose { bool valid; int value; int trend; long epoch; };
enum DxResult { DX_OK, DX_NODATA, DX_LOGIN_FAIL, DX_FAIL };

// Stack piu' grande per il task loop(): le richieste HTTP/cifratura usano parecchio stack.
// ATTENZIONE: la macro definisce una funzione, quindi il preprocessore Arduino genera i prototipi
// prima di questa riga. Deve stare DOPO le struct (Field, TouchData) e prima del resto del codice.
SET_LOOP_TASK_STACK_SIZE(16 * 1024);

// ---------- Modbus TCP (function 0x03) ----------
// Connessione tenuta aperta fra una lettura e l'altra: aprire/chiudere un socket a ogni
// richiesta fa fallire spesso le letture successive (l'inverter accetta poche connessioni).
WiFiClient mb;

bool mbEnsureConnected() {
  if (mb.connected()) return true;
  mb.stop();
  mb.setTimeout(2000);
  return mb.connect(INVERTER_IP, INVERTER_PORT, 2000);
}

bool modbusReadOnce(uint16_t addr, uint16_t qty, uint16_t *out) {
  static uint16_t tid = 0;
  if (!mbEnsureConnected()) return false;
  while (mb.available()) mb.read();                     // scarta risposte vecchie

  tid++;
  uint8_t req[12] = {
    (uint8_t)(tid >> 8), (uint8_t)tid,   // transaction id
    0, 0,                                // protocol id
    0, 6,                                // lunghezza: unit + func + 4 byte
    MODBUS_UNIT, 0x03,
    (uint8_t)(addr >> 8), (uint8_t)addr,
    (uint8_t)(qty >> 8),  (uint8_t)qty
  };
  mb.write(req, sizeof(req));

  uint8_t resp[9 + 2 * 8];               // qty massimo 8 in questo sketch
  size_t expected = 9 + 2 * qty;
  if (expected > sizeof(resp)) return false;

  size_t n = mb.readBytes(resp, expected);
  if (n < 9) return false;
  if (resp[0] != (uint8_t)(tid >> 8) || resp[1] != (uint8_t)tid) return false;
  if (resp[7] & 0x80) return false;                     // eccezione Modbus
  if (resp[7] != 0x03 || resp[8] != 2 * qty || n != expected) return false;

  for (uint16_t i = 0; i < qty; i++) out[i] = (resp[9 + 2 * i] << 8) | resp[10 + 2 * i];
  return true;
}

// Fino a 3 tentativi; a ogni errore chiude il socket e riparte da una connessione nuova.
bool modbusReadHolding(uint16_t addr, uint16_t qty, uint16_t *out) {
  for (int attempt = 0; attempt < 3; attempt++) {
    if (modbusReadOnce(addr, qty, out)) return true;
    mb.stop();
    delay(150);
  }
  return false;
}

// Legge un valore int16 W con scale factor (registri addrW..addrSf) e lo ritorna in kW.
bool readScaledKw(uint16_t addrW, uint16_t addrSf, float &kw) {
  uint16_t qty = addrSf - addrW + 1;
  uint16_t r[8];
  if (qty > 8 || !modbusReadHolding(addrW, qty, r)) return false;
  int16_t w = (int16_t)r[0], sf = (int16_t)r[qty - 1];
  if (w == (int16_t)0x8000 || sf == (int16_t)0x8000) return false;   // non implementato
  kw = w * powf(10.0f, sf) / 1000.0f;
  return true;
}

// ---------- Rain Bird LNK (JSON-RPC cifrato su HTTP/HTTPS, comandi "tunnelSip") ----------
// Cifratura: chiave = SHA256(password); payload = SHA256(json) + IV(16) + AES-256-CBC(json, pad 0x00).
// Stesso protocollo della libreria Python "pyrainbird".
class BufStream : public Stream {
 public:
  uint8_t *buf; size_t cap, len = 0;
  BufStream(uint8_t *b, size_t c) : buf(b), cap(c) {}
  size_t write(uint8_t c) override { if (len < cap) buf[len++] = c; return 1; }
  size_t write(const uint8_t *b, size_t n) override { size_t k = 0; while (k < n) write(b[k++]); return n; }
  int available() override { return 0; }
  int read() override { return -1; }
  int peek() override { return -1; }
};

bool rbPost(const uint8_t *body, size_t blen, uint8_t *resp, size_t cap, size_t &rlen) {
  char url[48];
  snprintf(url, sizeof(url), "%s://%s/stick", RAINBIRD_HTTPS ? "https" : "http", RAINBIRD_IP);
  // I client vanno dichiarati PRIMA di HTTPClient: vengono distrutti in ordine inverso e
  // HTTPClient li usa ancora nel proprio distruttore.
  WiFiClient plain;
  WiFiClientSecure tls;
  HTTPClient http;
  bool begun;
  if (RAINBIRD_HTTPS) { tls.setInsecure(); begun = http.begin(tls, url); }   // certificato autofirmato
  else                { begun = http.begin(plain, url); }
  if (!begun) return false;
  http.setTimeout(5000);
  http.setUserAgent("RainBird/2.0 CFNetwork/811.5.4 Darwin/16.7.0");
  http.addHeader("Content-Type", "application/octet-stream");
  int code = http.POST((uint8_t *)body, blen);
  if (code != 200) { Serial.printf("rainbird HTTP %d\n", code); http.end(); return false; }
  BufStream bs(resp, cap);
  http.writeToStream(&bs);                     // gestisce anche il chunked
  http.end();
  rlen = bs.len;
  return rlen > 0;
}

// Invia un comando SIP (stringa esadecimale) e controlla che la risposta sia un ACK "01".
bool rbSipOnce(const char *hexCmd, int length) {
  static uint8_t payload[256], resp[512], tmp[256];
  static char plain[512];
  char json[200];
  int jl = snprintf(json, sizeof(json),
      "{\"id\": %lu.0, \"jsonrpc\": \"2.0\", \"method\": \"tunnelSip\", \"params\": {\"data\": \"%s\", \"length\": %d}}",
      (unsigned long)(millis() / 1000 + 1700000000UL), hexCmd, length);
  Serial.printf("rainbird -> %s\n", json);
  size_t padded = (jl + 15) & ~15;
  if (48 + padded > sizeof(payload)) return false;

  uint8_t key[32], iv[16];
  mbedtls_sha256((const uint8_t *)RAINBIRD_PASSWORD, strlen(RAINBIRD_PASSWORD), key, 0);
  mbedtls_sha256((const uint8_t *)json, jl, payload, 0);          // [0..31] hash del json in chiaro
  esp_fill_random(iv, 16);
  memcpy(payload + 32, iv, 16);                                    // [32..47] IV
  memset(tmp, 0, padded);
  memcpy(tmp, json, jl);
  mbedtls_aes_context aes;
  mbedtls_aes_init(&aes);
  mbedtls_aes_setkey_enc(&aes, key, 256);
  mbedtls_aes_crypt_cbc(&aes, MBEDTLS_AES_ENCRYPT, padded, iv, tmp, payload + 48);
  mbedtls_aes_free(&aes);

  size_t rlen = 0;
  if (!rbPost(payload, 48 + padded, resp, sizeof(resp), rlen)) return false;
  if (rlen < 64) return false;
  size_t clen = (rlen - 48) & ~15u;
  if (clen == 0 || clen >= sizeof(plain)) return false;

  mbedtls_aes_init(&aes);
  mbedtls_aes_setkey_dec(&aes, key, 256);
  uint8_t ivd[16];
  memcpy(ivd, resp + 32, 16);
  mbedtls_aes_crypt_cbc(&aes, MBEDTLS_AES_DECRYPT, clen, ivd, resp + 48, (uint8_t *)plain);
  mbedtls_aes_free(&aes);
  plain[clen] = 0;
  Serial.printf("rainbird <- %s\n", plain);

  if (!strchr(plain, '{') || strstr(plain, "\"error\"")) return false;   // password errata, busy, ecc.
  const char *d = strstr(plain, "\"data\"");
  if (!d) return false;
  d = strchr(d + 6, '"');                                                 // apertura valore
  return d && d[1] == '0' && d[2] == '1';                                 // ACK = "01.."
}

// Il LNK gestisce una richiesta alla volta e a volte risponde "busy": qualche tentativo.
bool rbSip(const char *hexCmd, int length) {
  for (int i = 0; i < 3; i++) {
    if (rbSipOnce(hexCmd, length)) return true;
    delay(800);
  }
  return false;
}

bool rbStartZone(int zone, int minutes) {          // ManuallyRunStationRequest: 0x39 + zona(4 hex) + minuti(2 hex)
  char cmd[12];
  snprintf(cmd, sizeof(cmd), "39%04X%02X", zone, minutes);
  return rbSip(cmd, 4);
}
bool rbStopAll() {                                  // StopIrrigationRequest: 0x40
  return rbSip("40", 1);
}

// ---------- Dexcom Share (HTTPS + JSON) ----------
// Flusso (come pydexcom): AuthenticatePublisherAccount -> accountId; LoginPublisherAccountById -> sessionId;
// ReadPublisherLatestGlucoseValues -> ultima lettura. Il sessionId si riusa finche' non scade.
const char *DEXCOM_APP_ID = "d89443d2-327c-4a6f-89e5-496bbb0317db";
String dxAccountId, dxSession;
int dxLastCode = 0;                 // ultimo codice HTTP (negativo = errore di connessione/TLS)
String dxLastBody;                  // ultimo corpo di risposta (solo per classificare gli errori)
const char *dxFailMsg = "LOGIN KO"; // motivo mostrato a schermo se il login fallisce

bool dxPost(const char *path, const String &query, const char *body, String &out) {
  WiFiClientSecure tls;                       // dichiarato prima di HTTPClient (ordine di distruzione)
  HTTPClient http;
  if (DEXCOM_VERIFY_TLS) tls.useBuiltinCACertBundle();   // senza questo il core 3.x non ha nessuna CA e rifiuta ogni server
  else                   tls.setInsecure();
  String url = String(DEXCOM_BASE_URL) + path + query;
  if (!http.begin(tls, url)) return false;
  http.setTimeout(10000);
  http.addHeader("Content-Type", "application/json");
  http.addHeader("Accept-Encoding", "application/json");
  int code = http.POST((uint8_t *)body, strlen(body));
  out = http.getString();
  http.end();
  dxLastCode = code;
  dxLastBody = out;
  Serial.printf("dexcom %s -> HTTP %d\n", path, code);       // niente URL/body nel log: contengono token e password
  if (code < 0) {                                            // errore di connessione/TLS: stampa il motivo
    char tlsErr[100] = "";
    tls.lastError(tlsErr, sizeof(tlsErr));
    Serial.printf("dexcom: %s | TLS: %s\n", HTTPClient::errorToString(code).c_str(), tlsErr);
  } else if (code != 200) {
    Serial.printf("dexcom error body: %.120s\n", out.c_str());
  }
  return code == 200;
}

void jsonEscape(const char *in, char *out, size_t cap) {
  size_t o = 0;
  for (; *in && o + 2 < cap; in++) {
    if (*in == '"' || *in == '\\') out[o++] = '\\';
    out[o++] = *in;
  }
  out[o] = 0;
}

String dxUnquote(String s) {
  s.trim();
  if (s.length() >= 2 && s[0] == '"') s = s.substring(1, s.length() - 1);
  return s;
}

bool dxValidUuid(const String &s) {
  return s.length() == 36 && s != "00000000-0000-0000-0000-000000000000";
}

// Traduce l'errore di login in un messaggio breve (max 15 caratteri) per lo schermo.
const char *dxClassify() {
  if (dxLastCode < 0)                                    return "ERRORE TLS/RETE";   // connessione o certificato
  if (dxLastBody.indexOf("MaxAttemptsExceeded") >= 0)    return "LOGIN BLOCCATO";    // troppi tentativi errati
  if (dxLastBody.indexOf("AccountPasswordInvalid") >= 0 ||
      dxLastBody.indexOf("Cannot Authenticate") >= 0)    return "CREDENZIALI KO";
  if (dxLastBody.indexOf("InvalidArgument") >= 0)        return "DATI NON VALIDI";
  if (dxLastCode == 200)                                 return "ATTIVA SHARE";      // login "riuscito" ma sessione nulla
  return "LOGIN KO";
}

bool dxLogin() {
  dxFailMsg = "LOGIN KO";
  char user[96], pass[96], body[320];
  jsonEscape(DEXCOM_USERNAME, user, sizeof(user));
  jsonEscape(DEXCOM_PASSWORD, pass, sizeof(pass));
  String out;

  if (DEXCOM_ACCOUNT_ID[0]) dxAccountId = DEXCOM_ACCOUNT_ID;
  if (!dxValidUuid(dxAccountId)) {
    snprintf(body, sizeof(body), "{\"accountName\":\"%s\",\"password\":\"%s\",\"applicationId\":\"%s\"}", user, pass, DEXCOM_APP_ID);
    if (!dxPost("General/AuthenticatePublisherAccount", "", body, out)) { dxFailMsg = dxClassify(); return false; }
    dxAccountId = dxUnquote(out);
    if (!dxValidUuid(dxAccountId)) { dxFailMsg = dxClassify(); dxAccountId = ""; return false; }
  }
  snprintf(body, sizeof(body), "{\"accountId\":\"%s\",\"password\":\"%s\",\"applicationId\":\"%s\"}", dxAccountId.c_str(), pass, DEXCOM_APP_ID);
  if (!dxPost("General/LoginPublisherAccountById", "", body, out)) { dxFailMsg = dxClassify(); dxAccountId = ""; return false; }
  dxSession = dxUnquote(out);
  if (!dxValidUuid(dxSession)) { dxFailMsg = dxClassify(); dxSession = ""; return false; }   // 000..0 = Share non attivo / nessun follower
  return true;
}

// Ritorna il puntatore al valore dopo  "chiave":  (spazi saltati), o nullptr.
const char *dxFindKey(const char *json, const char *key) {
  char pat[16];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char *p = strstr(json, pat);
  if (!p) return nullptr;
  p += strlen(pat);
  while (*p == ' ' || *p == ':') p++;
  return p;
}

int dxTrendCode(const char *p) {
  if (!p) return 0;
  if (*p != '"') return atoi(p);                      // vecchio formato numerico
  static const char *names[] = {"None", "DoubleUp", "SingleUp", "FortyFiveUp", "Flat",
                                "FortyFiveDown", "SingleDown", "DoubleDown", "NotComputable", "RateOutOfRange"};
  for (int i = 0; i < 10; i++) {
    size_t n = strlen(names[i]);
    if (strncmp(p + 1, names[i], n) == 0 && p[1 + n] == '"') return i;
  }
  return 0;
}

DxResult dxReadLatest(Glucose &g) {
  if (dxSession.isEmpty() && !dxLogin()) return DX_LOGIN_FAIL;
  String out;
  String q = "?sessionId=" + dxSession + "&minutes=1440&maxCount=1";
  if (!dxPost("Publisher/ReadPublisherLatestGlucoseValues", q, "{}", out)) {
    dxSession = "";                                   // sessione scaduta o errore: al prossimo giro nuovo login
    return DX_FAIL;
  }
  const char *v = dxFindKey(out.c_str(), "Value");
  if (!v) return out.indexOf('{') < 0 ? DX_NODATA : DX_FAIL;   // "[]" = nessuna lettura (sensore in avvio)
  g.value = atoi(v);
  g.trend = dxTrendCode(dxFindKey(out.c_str(), "Trend"));
  const char *dt = dxFindKey(out.c_str(), "DT");              // "Date(1700000000000+0100)": ms UTC + offset
  const char *d = dt ? strstr(dt, "Date(") : nullptr;
  g.epoch = d ? (long)(atoll(d + 5) / 1000) : 0;
  g.valid = g.value > 0;
  return g.valid ? DX_OK : DX_FAIL;
}

// ---------- Display ----------
// Layout (240x240 rotondo):
//   y  34  PRODUZIONE
//   y  88  <kW produzione>  (grande)
//   y 120  kW
//   y 150  EXPORT|IMPORT   |   CASA
//   y 185  <kW rete>       |   <kW consumo>
//   y 216  stato / errori
void drawCentered(const char *s, int cx, int cy, uint8_t size, uint16_t color) {
  int16_t x1, y1; uint16_t w, h;
  gfx->setTextSize(size);
  gfx->getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
  gfx->setTextColor(color);
  gfx->setCursor(cx - (int)w / 2 - x1, cy - (int)h / 2 - y1);
  gfx->print(s);
}

Field fProd   = {120,  88, 200, 48, 6, "", 0};
Field fGridLb = { 72, 150,  92, 16, 2, "", 0};
Field fHomeLb = {168, 150,  92, 16, 2, "", 0};
Field fGrid   = { 72, 185,  92, 24, 3, "", 0};
Field fHome   = {168, 185,  92, 24, 3, "", 0};
Field fStatus = {120, 216, 140, 16, 2, "", 0};

void setField(Field &f, const char *text, uint16_t color) {
  if (strcmp(f.last, text) == 0 && f.lastColor == color) return;
  gfx->fillRect(f.cx - f.w / 2, f.cy - f.h / 2, f.w, f.h, C_BG);
  if (text[0]) drawCentered(text, f.cx, f.cy, f.size, color);
  strlcpy(f.last, text, sizeof(f.last));
  f.lastColor = color;
}

void fmtKw(char *buf, size_t n, float kw) {
  snprintf(buf, n, kw < 10.0f ? "%.2f" : "%.1f", kw);
}

void drawStatic() {
  gfx->fillScreen(C_BG);
  drawCentered("PRODUZIONE", 120, 34, 2, C_GREY);
  drawCentered("kW", 120, 120, 2, C_GREY);
  gfx->drawFastHLine(30, 134, 180, C_DIM);
  gfx->drawFastVLine(120, 140, 62, C_DIM);
  setField(fHomeLb, "CASA", C_GREY);
}

void showAll(bool invOk, float prodKw, bool mtrOk, float gridKw /* + = export */) {
  char buf[12];

  if (invOk) { fmtKw(buf, sizeof(buf), prodKw); setField(fProd, buf, prodKw > 0.05f ? C_GREEN : C_GREY); }
  else       { setField(fProd, "--", C_RED); }

  if (mtrOk) {
    bool exporting = gridKw >= 0;
    setField(fGridLb, exporting ? "EXPORT" : "IMPORT", exporting ? C_GREEN : C_ORANGE);
    fmtKw(buf, sizeof(buf), fabsf(gridKw));
    setField(fGrid, buf, C_TEXT);
  } else {
    setField(fGridLb, "RETE", C_GREY);
    setField(fGrid, "--", C_GREY);
  }

  if (invOk && mtrOk) {
    float home = prodKw - gridKw;            // consumo = produzione - immissione
    if (home < 0) home = 0;
    fmtKw(buf, sizeof(buf), home);
    setField(fHome, buf, C_TEXT);
  } else {
    setField(fHome, "--", C_GREY);
  }
}

void showStatus(const char *msg, uint16_t color) { setField(fStatus, msg, color); }

// ---------- Navigazione fra schermate ----------
const int NUM_PAGES = 3;     // 0 = fotovoltaico, 1 = irrigazione, 2 = glicemia
int page = 0;

// Ultimo valore buono del fotovoltaico: se una lettura fallisce lo teniamo a schermo per
// MAX_STALE polling prima di mostrare "--", cosi' un errore transitorio non fa sparire i numeri.
float gProdKw = 0, gGridKw = 0;
int   gInvFails = 99, gMtrFails = 99;
const int MAX_STALE = 3;

void renderSolar() {
  showAll(gInvFails <= MAX_STALE, gProdKw, gMtrFails <= MAX_STALE, gGridKw);
  showStatus(gInvFails > MAX_STALE ? "INVERTER KO" : "", C_RED);
}

void drawDots() {
  for (int i = 0; i < NUM_PAGES; i++) {
    int x = 120 + (int)((i - (NUM_PAGES - 1) / 2.0f) * 16);
    gfx->fillCircle(x, 232, 3, i == page ? C_TEXT : C_DIM);
  }
}

// ---------- Schermata irrigazione ----------
// Layout:  ZONA  [-] n [+]  /  MINUTI  [-] n [+]  /  tasto START (o STOP + tempo residuo)
const int ROW_ZONE_Y = 66, ROW_MIN_Y = 130, BTN_L_X = 45, BTN_R_X = 195, BTN_R = 20;
const int START_X = 55, START_Y = 160, START_W = 130, START_H = 44;

int  irrZone = 6;                // zona di default
int  irrPreset = 3;              // indice in MINUTES_PRESETS (3 = 5 minuti)
bool irrRunning = false;
uint32_t irrEnd = 0;             // millis() di fine irrigazione
uint32_t irrMsgUntil = 0;        // scadenza del messaggio di errore

Field fIAlias = {120, 36, 170, 16, 2, "", 0};
Field fIZone = {120, ROW_ZONE_Y, 90, 40, 5, "", 0};
Field fIVal  = {120, ROW_MIN_Y, 150, 40, 5, "", 0};
Field fIMsg  = {120, 216, 160, 16, 2, "", 0};

// Glicemia: valore a sinistra, freccia di andamento a destra
const int GL_ARROW_X = 188, GL_ARROW_Y = 100;
Field fGVal  = { 88, 100, 130, 60, 7, "", 0};
Field fGUnit = { 88, 142,  90, 16, 2, "", 0};
Field fGAge  = {120, 170, 170, 16, 2, "", 0};
Field fGMsg  = {120, 194, 180, 16, 2, "", 0};

void invalidateFields() {
  Field *all[] = {&fProd, &fGridLb, &fHomeLb, &fGrid, &fHome, &fStatus, &fIAlias, &fIZone, &fIVal, &fIMsg, &fGVal, &fGUnit, &fGAge, &fGMsg};
  for (Field *f : all) { f->last[0] = 0; f->lastColor = 0; }
}

void drawRoundBtn(int cx, int cy, const char *label) {
  gfx->fillCircle(cx, cy, BTN_R, C_BLUE);
  drawCentered(label, cx, cy, 3, C_TEXT);
}

void drawStartButton(const char *label, uint16_t color) {
  gfx->fillRoundRect(START_X, START_Y, START_W, START_H, 12, color);
  drawCentered(label, START_X + START_W / 2, START_Y + START_H / 2, 3, C_TEXT);
}

bool zoneUsed(int z) {
  return z >= 1 && z <= RAINBIRD_ZONES && ZONE_ALIAS[z - 1] && ZONE_ALIAS[z - 1][0];
}

// Prossima zona usata in direzione dir (+1/-1); se non ce ne sono resta dov'e' (nessun wrap-around).
int stepZone(int z, int dir) {
  for (int k = z + dir; k >= 1 && k <= RAINBIRD_ZONES; k += dir)
    if (zoneUsed(k)) return k;
  return z;
}

void updateIrrValues() {
  char buf[12];
  // Il campo valore deve restare fra i due tasti -/+ (che arrivano a x=65 e x=175) quando sono visibili;
  // durante l'irrigazione i tasti non ci sono e serve piu' spazio per "MM:SS".
  fIVal.w = irrRunning ? 160 : 100;
  char alias[16];
  snprintf(alias, sizeof(alias), "%.14s", ZONE_ALIAS[irrZone - 1] ? ZONE_ALIAS[irrZone - 1] : "");
  setField(fIAlias, alias, C_GREY);
  snprintf(buf, sizeof(buf), "%d", irrZone);
  setField(fIZone, buf, C_TEXT);
  if (irrRunning) {
    int32_t left = (int32_t)(irrEnd - millis()) / 1000;
    if (left < 0) left = 0;
    snprintf(buf, sizeof(buf), "%02d:%02d", (int)(left / 60), (int)(left % 60));
    setField(fIVal, buf, C_GREEN);
  } else {
    snprintf(buf, sizeof(buf), "%d", MINUTES_PRESETS[irrPreset]);
    setField(fIVal, buf, C_TEXT);
  }
}

void drawIrrigationPage() {
  invalidateFields();
  gfx->fillScreen(C_BG);
  drawCentered(irrRunning ? "RIMANENTI" : "MINUTI", 120, 100, 2, C_GREY);
  if (!irrRunning) {
    drawRoundBtn(BTN_L_X, ROW_ZONE_Y, "-"); drawRoundBtn(BTN_R_X, ROW_ZONE_Y, "+");
    drawRoundBtn(BTN_L_X, ROW_MIN_Y, "-");  drawRoundBtn(BTN_R_X, ROW_MIN_Y, "+");
    drawStartButton("START", C_GREEN);
  } else {
    drawStartButton("STOP", C_RED);
  }
  updateIrrValues();
  drawDots();
}

void irrMessage(const char *msg) {
  setField(fIMsg, msg, C_RED);
  irrMsgUntil = millis() + 4000;
}

bool inCircle(int cx, int cy, int x, int y) {
  int dx = x - cx, dy = y - cy;
  return dx * dx + dy * dy <= (BTN_R + 8) * (BTN_R + 8);   // +8 px di tolleranza al tocco
}

void irrigationTap(int x, int y) {
  bool onBtn = x >= START_X && x < START_X + START_W && y >= START_Y && y < START_Y + START_H;

  if (irrRunning) {
    if (!onBtn) return;
    drawStartButton("...", C_GREY);
    bool ok = WiFi.status() == WL_CONNECTED && rbStopAll();
    if (ok) irrRunning = false;
    drawIrrigationPage();                        // prima la pagina, poi il messaggio (la pagina lo cancellerebbe)
    if (!ok) irrMessage("ERRORE RAINBIRD");
    return;
  }

  if (inCircle(BTN_L_X, ROW_ZONE_Y, x, y))      { irrZone = stepZone(irrZone, -1); }
  else if (inCircle(BTN_R_X, ROW_ZONE_Y, x, y)) { irrZone = stepZone(irrZone, +1); }
  else if (inCircle(BTN_L_X, ROW_MIN_Y, x, y))  { if (irrPreset > 0) irrPreset--; }
  else if (inCircle(BTN_R_X, ROW_MIN_Y, x, y))  { if (irrPreset < N_PRESETS - 1) irrPreset++; }
  else if (onBtn) {
    drawStartButton("...", C_GREY);                 // la richiesta puo' durare qualche secondo
    int mins = MINUTES_PRESETS[irrPreset];
    bool wifi = WiFi.status() == WL_CONNECTED;
    bool ok = wifi && rbStartZone(irrZone, mins);
    if (ok) {
      irrRunning = true;
      irrEnd = millis() + (uint32_t)mins * 60000UL;
    }
    drawIrrigationPage();
    if (!ok) irrMessage(wifi ? "ERRORE RAINBIRD" : "NO WIFI");
    return;
  }
  updateIrrValues();
}

void irrigationTick() {
  if (irrRunning && (int32_t)(millis() - irrEnd) >= 0) {   // la centralina si ferma da sola
    irrRunning = false;
    drawIrrigationPage();
    return;
  }
  if (irrRunning) updateIrrValues();
  if (irrMsgUntil && (int32_t)(millis() - irrMsgUntil) >= 0) { irrMsgUntil = 0; setField(fIMsg, "", C_RED); }
}

// ---------- Schermata glicemia ----------
Glucose gLast = {false, 0, 0, 0};
uint32_t gNextPoll = 0;               // millis() del prossimo aggiornamento
const char *gMsg = "";                // ultimo errore da mostrare ("" = nessuno)
int  gArrowTrend = -99;               // cache della freccia disegnata
uint16_t gArrowColor = 0;

long nowEpoch() {                     // 0 finche' l'ora NTP non e' sincronizzata
  time_t t = time(nullptr);
  return t > 1700000000L ? (long)t : 0;
}

// Freccia piena che punta nella direzione angle (gradi, 0 = destra, 90 = su).
void drawArrow(int cx, int cy, float angleDeg, int len, uint16_t color) {
  float a = angleDeg * 3.14159265f / 180.0f;
  float dx = cosf(a), dy = -sinf(a);          // asse y dello schermo verso il basso
  float px = -dy, py = dx;                    // perpendicolare
  float tipx = cx + dx * len / 2, tipy = cy + dy * len / 2;
  float tailx = cx - dx * len / 2, taily = cy - dy * len / 2;
  float hl = len * 0.5f, hw = len * 0.34f;    // lunghezza e semi-larghezza della punta
  float bx = tipx - dx * hl, by = tipy - dy * hl;
  float sw = 4.5f;                            // semi-spessore dell'asta
  gfx->fillTriangle(tailx + px * sw, taily + py * sw, tailx - px * sw, taily - py * sw, bx + px * sw, by + py * sw, color);
  gfx->fillTriangle(tailx - px * sw, taily - py * sw, bx - px * sw, by - py * sw, bx + px * sw, by + py * sw, color);
  gfx->fillTriangle(tipx, tipy, bx + px * hw, by + py * hw, bx - px * hw, by - py * hw, color);
}

void setArrow(int trend, uint16_t color) {    // trend < 0 = nessuna freccia
  if (trend == gArrowTrend && color == gArrowColor) return;
  gArrowTrend = trend; gArrowColor = color;
  gfx->fillRect(GL_ARROW_X - 32, GL_ARROW_Y - 44, 64, 88, C_BG);
  if (trend < 0) return;
  switch (trend) {
    case 1: drawArrow(GL_ARROW_X, GL_ARROW_Y - 15, 90, 28, color); drawArrow(GL_ARROW_X, GL_ARROW_Y + 15, 90, 28, color); break;
    case 2: drawArrow(GL_ARROW_X, GL_ARROW_Y, 90, 50, color); break;
    case 3: drawArrow(GL_ARROW_X, GL_ARROW_Y, 45, 50, color); break;
    case 4: drawArrow(GL_ARROW_X, GL_ARROW_Y, 0, 50, color); break;
    case 5: drawArrow(GL_ARROW_X, GL_ARROW_Y, -45, 50, color); break;
    case 6: drawArrow(GL_ARROW_X, GL_ARROW_Y, -90, 50, color); break;
    case 7: drawArrow(GL_ARROW_X, GL_ARROW_Y - 15, -90, 28, color); drawArrow(GL_ARROW_X, GL_ARROW_Y + 15, -90, 28, color); break;
    default: drawCentered("?", GL_ARROW_X, GL_ARROW_Y, 5, color); break;     // andamento non disponibile
  }
}

uint16_t glucoseColor(int v) {
  if (v < GL_URGENT_LOW) return C_RED;
  if (v < GL_LOW)        return C_ORANGE;
  if (v <= GL_HIGH)      return C_GREEN;
  if (v <= GL_VERY_HIGH) return C_YELLOW;
  return C_RED;
}

void renderGlucose() {
  long now = nowEpoch();
  int ageMin = (gLast.valid && now) ? (int)((now - gLast.epoch) / 60) : -1;
  if (ageMin < -1) ageMin = 0;
  bool stale = gLast.valid && ageMin >= GLUCOSE_STALE_MIN;
  bool show = gLast.valid && !stale;

  if (show) {
    char buf[8];
    if (gLast.value <= 40)       strcpy(buf, "LO");        // il sensore non misura sotto 40 / sopra 400
    else if (gLast.value >= 400) strcpy(buf, "HI");
    else snprintf(buf, sizeof(buf), "%d", gLast.value);
    uint16_t c = glucoseColor(gLast.value);
    setField(fGVal, buf, c);
    setArrow(gLast.trend, c);
  } else {
    setField(fGVal, "--", C_GREY);
    setArrow(-1, C_GREY);
  }

  char age[16] = "";
  if (gLast.valid && ageMin >= 0) {
    if (ageMin == 0) strcpy(age, "ADESSO");
    else snprintf(age, sizeof(age), "%d MIN FA", ageMin);
  }
  setField(fGAge, age, ageMin >= 10 ? C_ORANGE : C_GREY);

  bool offline = WiFi.status() != WL_CONNECTED;
  const char *msg = offline ? "NO WIFI" : (gMsg[0] ? gMsg : (stale ? "DATO VECCHIO" : ""));
  setField(fGMsg, msg, offline ? C_YELLOW : C_RED);
}

void drawGlucosePage() {
  invalidateFields();
  gArrowTrend = -99;
  gfx->fillScreen(C_BG);
  drawCentered("GLICEMIA", 120, 34, 2, C_GREY);
  setField(fGUnit, "mg/dL", C_GREY);
  renderGlucose();
  drawDots();
  gNextPoll = millis();               // aggiorna subito all'ingresso nella pagina se la lettura e' vecchia
  if (gLast.valid && nowEpoch() && nowEpoch() - gLast.epoch < 270) gNextPoll = millis() + 5000;
}

// Le letture Dexcom arrivano ogni 5 minuti: si chiede la prossima ~15 s dopo la scadenza dei 5 minuti.
void scheduleNextGlucosePoll() {
  long now = nowEpoch();
  long wait = 60;
  if (gLast.valid && now) {
    wait = gLast.epoch + 315 - now;
    if (wait < 20) wait = 20;
    if (wait > 330) wait = 60;
  }
  gNextPoll = millis() + (uint32_t)wait * 1000UL;
}

void pollGlucose() {
  static uint32_t lastRender = 0;
  if (millis() - lastRender > 500) { lastRender = millis(); renderGlucose(); }

  if (WiFi.status() != WL_CONNECTED) return;
  if ((int32_t)(millis() - gNextPoll) < 0) return;
  if (!nowEpoch()) { gMsg = "SYNC ORA..."; return; }       // l'ora NTP serve per validare il certificato HTTPS
  gMsg = "";

  setField(fGMsg, "AGGIORNO...", C_GREY);                 // la richiesta HTTPS puo' durare qualche secondo
  Glucose g = gLast;
  DxResult r = dxReadLatest(g);
  switch (r) {
    case DX_OK:         gLast = g; gMsg = ""; scheduleNextGlucosePoll(); break;
    case DX_NODATA:     gMsg = "NESSUN DATO";     gNextPoll = millis() + 60000UL; break;
    case DX_LOGIN_FAIL: gMsg = dxFailMsg;        gNextPoll = millis() + 300000UL; break;   // niente tentativi ravvicinati: password errata blocca l'account
    default:            gMsg = "ERRORE DEXCOM";   gNextPoll = millis() + 30000UL; break;
  }
  Serial.printf("glucose: result %d (%s) value %d trend %d\n", (int)r, r == DX_LOGIN_FAIL ? dxFailMsg : "", gLast.value, gLast.trend);
  renderGlucose();
}

void showPage() {
  if (page == 0) {
    invalidateFields();
    drawStatic();
    renderSolar();
    drawDots();
  } else if (page == 1) {
    drawIrrigationPage();
  } else {
    drawGlucosePage();
  }
}

// ---------- Touch CST816S ----------
// (nome diverso da touchRead(): quella e' gia' una funzione del core ESP32)
bool cstRead(TouchData &t) {
  Wire.beginTransmission(CST816_ADDR);
  Wire.write(0x01);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(CST816_ADDR, 6) != 6) return false;
  Wire.read();                       // gesture (non usato)
  uint8_t fingers = Wire.read();
  uint8_t xh = Wire.read(), xl = Wire.read();
  uint8_t yh = Wire.read(), yl = Wire.read();
  t.down = (fingers > 0);
  t.x = ((xh & 0x0F) << 8) | xl;
  t.y = ((yh & 0x0F) << 8) | yl;
  return true;
}

void handleTouch() {
  static bool tracking = false;
  static int sx, sy, lx, ly;
  const int SWIPE_MIN = 40;   // px orizzontali minimi per lo swipe
  const int TAP_MAX   = 15;   // spostamento massimo per considerarlo tap

  TouchData t;
  if (!cstRead(t)) return;
  if (t.down) {
    if (!tracking) { tracking = true; sx = t.x; sy = t.y; }
    lx = t.x; ly = t.y;
  } else if (tracking) {                          // dito sollevato
    tracking = false;
    int dx = lx - sx, dy = ly - sy;
    if (abs(dx) >= SWIPE_MIN && abs(dx) > abs(dy)) {
      int np = page + (dx < 0 ? +1 : -1);         // swipe a sinistra -> pagina successiva
      if (np >= 0 && np < NUM_PAGES) { page = np; showPage(); }
    } else if (abs(dx) <= TAP_MAX && abs(dy) <= TAP_MAX) {
      if (page == 1) irrigationTap(sx, sy);
    }
  }
}

// ---------- Fotovoltaico: polling ----------
void pollSolar() {
  static uint32_t lastPoll = 0;
  static bool wasOffline = true;

  if (WiFi.status() != WL_CONNECTED) {
    showAll(false, 0, false, 0);                 // i campi si ridisegnano solo se cambiano
    showStatus("NO WIFI", C_YELLOW);
    wasOffline = true;
    return;
  }
  if (!wasOffline && millis() - lastPoll < POLL_MS) return;
  wasOffline = false;
  lastPoll = millis();

  float v;
  if (readScaledKw(REG_INV_W, REG_INV_W_SF, v)) { gProdKw = v < 0 ? 0 : v; gInvFails = 0; }
  else if (gInvFails < 99) gInvFails++;
  delay(100);
  if (readScaledKw(REG_MTR_W, REG_MTR_W_SF, v)) { gGridKw = v * GRID_EXPORT_SIGN; gMtrFails = 0; }
  else if (gMtrFails < 99) gMtrFails++;

  Serial.printf("inv %.3f kW (fail %d) | rete %.3f kW +export (fail %d)\n",
                gProdKw, gInvFails, gGridKw, gMtrFails);
  renderSolar();
}

// ---------- Setup / loop ----------
void setup() {
  Serial.begin(115200);
  Serial.printf("reset reason: %d\n", (int)esp_reset_reason());   // 1=power-on, 3=software, 4=panic, 5/6/7=watchdog, 15=brownout
  pinMode(PIN_LCD_BL, OUTPUT);
  digitalWrite(PIN_LCD_BL, HIGH);
  gfx->begin();

  pinMode(PIN_TP_RST, OUTPUT);
  digitalWrite(PIN_TP_RST, LOW);  delay(10);
  digitalWrite(PIN_TP_RST, HIGH); delay(100);
  pinMode(PIN_TP_INT, INPUT);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);

  if (!zoneUsed(irrZone)) {                    // zona di default senza alias: prima zona usata
    int z = stepZone(0, +1);
    irrZone = z >= 1 ? z : 1;
  }
  showPage();
  showStatus("WIFI...", C_YELLOW);

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  configTime(0, 0, "pool.ntp.org", "time.nist.gov");   // ora UTC per calcolare l'eta' della lettura
}

void loop() {
  handleTouch();
  if (page == 0) pollSolar();      // il fotovoltaico si aggiorna solo quando e' visibile
  else if (page == 1) irrigationTick();
  else           pollGlucose();
  delay(10);
}
