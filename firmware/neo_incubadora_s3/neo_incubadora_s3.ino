#include <LovyanGFX.hpp>
#include <Wire.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <DHT.h>
#include <math.h>
#include <string.h>

// ==================== DEBUG TACTIL ====================
// En 1: dibuja una crucecita en la coordenada transformada (px, py) para verificar el tactil
#define DEBUG_TACTIL 0

// ==================== PINES PANTALLA / TACTIL COMPARTIDOS ====================
#define PIN_WR   21
#define PIN_RD   47
#define PIN_RS    9   // DC de pantalla / XM (ADC1) del tactil
#define PIN_CS   10   // CS de pantalla / YP (ADC1) del tactil
#define PIN_RST  11

#define PIN_D0   18   // D0 de pantalla / XP (digital) del tactil
#define PIN_D1   17   // D1 de pantalla / YM (digital) del tactil
#define PIN_D2   14
#define PIN_D3   13
#define PIN_D4   12
#define PIN_D5   46
#define PIN_D6    3
#define PIN_D7    8

#define PIN_XP   PIN_D0
#define PIN_YM   PIN_D1
#define PIN_XM   PIN_RS
#define PIN_YP   PIN_CS

// ==================== CALIBRACION TACTIL (VERTICAL 240x320, ADC 12 bits) ====================
#define TS_MINX     490
#define TS_MAXX     3075
#define TS_MINY     670
#define TS_MAXY     3760

#define MINPRESSURE 1000
#define MAXPRESSURE 3900

#define SWAP_XY     0   // 1 = intercambia ejes X e Y crudos antes de mapear
#define INVERT_X    0   // 1 = invierte eje X en pantalla vertical
#define INVERT_Y    0   // 1 = invierte eje Y en pantalla vertical

#define TOUCH_SAMPLES 7  // Muestras por eje para filtro de mediana

// ==================== PINES DE ACTUADORES (VENTILADOR Y SEGURIDAD) ====================
#define PIN_VENTILADOR    42  // Compuerta MOSFET IRLZ44N (R 100 ohm + pull-down 10k)
#define PIN_CALEFACTOR    40
#define PIN_HUMIDIFICADOR 41
#define PIN_BUZZER         2

// ==================== PWM LEDC VENTILADOR (core ESP32 3.x) ====================
#define FAN_PWM_FREQ 25000  // 25 kHz para evitar ruido audible
#define FAN_PWM_RES      8  // Resolucion 8 bits (0..255)

// ==================== PWM LEDC CALEFACTOR (core ESP32 3.x) ====================
#define HEATER_PWM_FREQ 1000  // 1 kHz para resistencia calefactora (IRLZ44N)
#define HEATER_PWM_RES     8  // Resolucion 8 bits (0..255)

// ==================== CORTE DE SEGURIDAD CALEFACTOR ====================
static const float SEGURIDAD_MAX_DS18_C = 70.0f;
static const float SEGURIDAD_MAX_AHT_C  = 38.0f;

static const uint8_t  KICK_THRESHOLD_PCT = 40;   // Umbral (%) bajo el cual se aplica empujon
static const uint32_t KICK_DURATION_MS   = 500;  // Duracion del empujon al 100 % (ms)
static const uint32_t SERIAL_THROTTLE_MS = 100;  // Maximo 1 reporte cada 100 ms al arrastrar

// ==================== DISPLAY (Hardware probado) ====================
// Configuracion de LovyanGFX para ESP32-S3 + TFT 2.4" ILI9341 (bus paralelo 8 bits)
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ILI9341 _panel_instance;
  lgfx::Bus_Parallel8 _bus_instance;

public:
  LGFX(void) {
    {
      auto cfg = _bus_instance.config();

      // Frecuencia conservadora (8 MHz)
      cfg.freq_write = 8000000;

      // Pines de control (RS = DC)
      cfg.pin_wr = PIN_WR;
      cfg.pin_rd = PIN_RD;
      cfg.pin_rs = PIN_RS;

      // Pines de datos de 8 bits (D0..D7)
      cfg.pin_d0 = PIN_D0;
      cfg.pin_d1 = PIN_D1;
      cfg.pin_d2 = PIN_D2;
      cfg.pin_d3 = PIN_D3;
      cfg.pin_d4 = PIN_D4;
      cfg.pin_d5 = PIN_D5;
      cfg.pin_d6 = PIN_D6;
      cfg.pin_d7 = PIN_D7;

      _bus_instance.config(cfg);
      _panel_instance.setBus(&_bus_instance);
    }

    {
      auto cfg = _panel_instance.config();

      cfg.pin_cs   = PIN_CS;
      cfg.pin_rst  = PIN_RST;
      cfg.pin_busy = -1; // Sin pin busy

      // Resolucion del panel ILI9341
      cfg.panel_width   = 240;
      cfg.panel_height  = 320;
      cfg.memory_width  = 240;
      cfg.memory_height = 320;

      cfg.offset_x        = 0;
      cfg.offset_y        = 0;
      cfg.offset_rotation = 0;

      cfg.readable   = true;
      cfg.invert     = false;
      cfg.rgb_order  = false;
      cfg.dlen_16bit = false;
      cfg.bus_shared = false;

      _panel_instance.config(cfg);
    }

    setPanel(&_panel_instance);
  }

  // Re-adjunta los pines del Bus_Parallel8 en ESP32-S3 tras usarlos como GPIO/ADC.
  void restoreBus(void) {
    _bus_instance.endRead();
  }
};

// ==================== PINES DE SENSORES ====================
#define AHT10_ADDR   0x38
#define I2C_SDA      15
#define I2C_SCL      7
#define ONE_WIRE_BUS 5
#define DHT11_PIN    6
#define MQ135_PIN    4

LGFX tft;
// Sprite unico reutilizable para la zona dinamica de cada tarjeta (sin parpadeo, <10 KB RAM)
LGFX_Sprite spr(&tft);
// Sprites para el panel superpuesto del ventilador (lectura y barra sin parpadeo)
LGFX_Sprite fanReadoutSpr(&tft);
LGFX_Sprite fanSliderSpr(&tft);

OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature ds18b20(&oneWire);
DHT dht(DHT11_PIN, DHT11);

// ==================== PALETA (tema app de bebe) ====================
#define FONDO     0x2010   // morado-noche suave
#define BARRA     0x80B0   // purpura vibrante
#define TARJETA   0x4134   // lavanda oscuro
#define CARRIL    0x2890   // morado oscuro (fondo de la barra)
#define SOMBRA    0x1008   // morado muy oscuro (sombra panel)
#define BLANCO    0xFFFF
#define NEGRO     0x0000
#define GRIS      0xDEFB   // lavanda claro (textos secundarios)
#define CREMA     0xFF35   // melocoton (cara bebe)
#define CACHETE   0xFCBF   // rubor cachetes
#define ROJO      0xF9A6   // coral
#define NARANJA   0xFD48   // mango
#define AMARILLO  0xFF29   // amarillo calido
#define VERDE     0x5FEB   // menta
#define CYAN      0x5FFF   // celeste
#define ROSA      0xFC3D   // rosa chicle
#define VERDE_UN  0x5FEB   // menta (acento escudo)

// ==================== LAYOUT (320x240 horizontal) ====================
const int W = 320;
const int H = 240;
const int MARGEN = 8;
const int CARD_W = (W - MARGEN * 4) / 3; // 96 px
const int CARD_H = 82;
const int ROW1_Y = 48;
const int ROW2_Y = 136;

// Zona dinamica dentro de cada tarjeta (dibujada con sprite)
const int SPR_OFF_X = 4;
const int SPR_OFF_Y = 22;
const int SPR_W     = CARD_W - 8; // 88 px
const int SPR_H     = 55;

const int BAR_X = 3;
const int BAR_Y = 44;
const int BAR_W = SPR_W - 6; // 82 px
const int BAR_H = 8;

// Chips tactiles en el pie (franja inferior y = 218..239)
const int CHIP_H     = 18;
const int CHIP_Y     = H - 20; // 220
const int CHIP_R     = 5;

const int CHIP_HUM_W = 56;
const int CHIP_CAL_W = 62;
const int CHIP_W     = 68;     // Chip Ventilador

const int CHIP_X     = W - 2 - CHIP_W;               // 250
const int CHIP_CAL_X = CHIP_X - 3 - CHIP_CAL_W;      // 185
const int CHIP_HUM_X = CHIP_CAL_X - 3 - CHIP_HUM_W;  // 126

// Chip tactil del buzzer en el encabezado (a la izquierda del escudo UN)
const int CHIP_BUZ_W = 58;
const int CHIP_BUZ_H = CHIP_H;                       // 18
const int CHIP_BUZ_X = 210;
const int CHIP_BUZ_Y = (42 - CHIP_BUZ_H) / 2;        // 12

// Panel superpuesto del ventilador (centrado en 320x240)
const int PANEL_W = 264;
const int PANEL_H = 172;
const int PANEL_X = (W - PANEL_W) / 2;  // 28
const int PANEL_Y = (H - PANEL_H) / 2;  // 34
const int PANEL_R = 12;

// Lectura grande de porcentaje dentro del panel
const int FAN_READOUT_W = 140;
const int FAN_READOUT_H = 34;
const int FAN_READOUT_X = PANEL_X + (PANEL_W - FAN_READOUT_W) / 2; // 90
const int FAN_READOUT_Y = PANEL_Y + 40;                            // 74

// Barra deslizante dentro del panel
const int FAN_SLIDER_X     = PANEL_X + 16;          // 44
const int FAN_SLIDER_Y     = PANEL_Y + 78;          // 112
const int FAN_SLIDER_W     = PANEL_W - 32;          // 232
const int FAN_SLIDER_H     = 38;
const int FAN_TRACK_H      = 14;
const int FAN_KNOB_R       = 14;
const int FAN_SLIDER_PAD_Y = 10;

// Botones del panel ("0%", "100%", "Cerrar")
const int FAN_BTN_Y        = PANEL_Y + 124;         // 158
const int FAN_BTN_H        = 32;
const int FAN_BTN_R        = 8;
const int FAN_BTN_0_X      = PANEL_X + 16;          // 44
const int FAN_BTN_0_W      = 64;
const int FAN_BTN_100_X    = FAN_BTN_0_X + FAN_BTN_0_W + 8;   // 116
const int FAN_BTN_100_W    = 68;
const int FAN_BTN_CLOSE_X  = FAN_BTN_100_X + FAN_BTN_100_W + 8; // 192
const int FAN_BTN_CLOSE_W  = 84;

enum TipoIcono {
  ICONO_BEBE = 0,
  ICONO_TEMP = 1,
  ICONO_GOTA = 2,
  ICONO_AIRE = 3
};

enum ModoTarjeta {
  MODO_NUM = 0,
  MODO_DHT = 1,
  MODO_MQ  = 2
};

// ==================== ESTADO Y ANIMACION DE TARJETAS ====================
uint16_t colorTemp(float t);
uint16_t colorHum(float h);
uint16_t colorBebe(float t);

struct Tarjeta {
  const char* titulo;
  const char* unidad;
  TipoIcono   icono;
  ModoTarjeta modo;
  float minV, maxV;
  uint16_t (*color)(float);
  float objetivo;
  float mostrado;
  bool  tieneDato;
  bool  enError;
  char  subTexto[16];     // ej. "Hum: 62%" o "1.21 V"
  char  estadoTexto[16];  // ej. "Normal", "Elevado", "Alto", "Calentando"
  uint16_t colorFijo;     // usado en MODO_MQ
  char  bufAnt[16];
  char  subAnt[16];
  int   rellenoAnt;
  uint16_t colorAnt;
  bool  errorAnt;
  bool  datoAnt;
  bool  forzarRedibujo;
};

const int NUM_TARJETAS = 6;
Tarjeta cards[NUM_TARJETAS] = {
  {"Temp. Bebe", "C", ICONO_BEBE, MODO_NUM, 30.0f, 42.0f,  colorBebe, 0, 0, false, false, "", "", VERDE, "", "", -1, 0, false, false, true},
  {"Temp. Aire", "C", ICONO_TEMP, MODO_NUM,  0.0f, 50.0f,  colorTemp, 0, 0, false, false, "", "", VERDE, "", "", -1, 0, false, false, true},
  {"Humedad",    "%", ICONO_GOTA, MODO_NUM,  0.0f, 100.0f, colorHum,  0, 0, false, false, "", "", VERDE, "", "", -1, 0, false, false, true},
  {"Entrada",    "C", ICONO_TEMP, MODO_DHT,  0.0f, 50.0f,  colorTemp, 0, 0, false, false, "", "", VERDE, "", "", -1, 0, false, false, true},
  {"Sonda 2",    "C", ICONO_TEMP, MODO_NUM,  0.0f, 50.0f,  colorTemp, 0, 0, false, false, "", "", VERDE, "", "", -1, 0, false, false, true},
  {"Aire",       "",  ICONO_AIRE, MODO_MQ,   0.0f, 1.0f,   nullptr,   0, 0, false, false, "", "Calentando", GRIS, "", "", -1, 0, false, false, true}
};

const float    SUAVIZADO = 0.18f;
const uint16_t ANIM_MS   = 40;
uint32_t tAnim = 0;

// ==================== TIMERS Y ESTADO DE SENSORES ====================
const uint32_t INTERVALO_LECTURA_MS = 500;
const uint32_t INTERVALO_SERIAL_MS  = 2000;
const uint32_t INTERVALO_CSV_MS     = 1000;
const uint32_t INTERVALO_TACTIL_MS  = 35;
uint32_t ultimaLecturaMs = 0;
uint32_t ultimoSerialMs  = 0;
uint32_t ultimoCsvMs     = 0;
uint32_t ultimoTactilMs  = 0;

// DHT11 en GPIO6 (cada 2 s)
const uint32_t INTERVALO_DHT11_MS = 2000;
const uint8_t  DHT11_MAX_FALLOS   = 3;
uint32_t ultimaLecturaDhtMs = 0;
float    dhtUltimaTemp      = 0.0f;
float    dhtUltimaHum       = 0.0f;
bool     dhtTieneValor      = false;
uint8_t  dhtFallosSeguidos  = 0;

// DS18B20 en GPIO5 (dos sondas por direccion ordenada, 11 bits, no bloqueante)
const uint8_t NUM_SONDAS_ESPERADAS = 2;
uint8_t ds18Cantidad = 0;
DeviceAddress ds18Addrs[NUM_SONDAS_ESPERADAS];
bool ds18Valida[NUM_SONDAS_ESPERADAS] = {false, false};
bool ds18ConversionPendiente = false;
float tempDS[NUM_SONDAS_ESPERADAS] = {DEVICE_DISCONNECTED_C, DEVICE_DISCONNECTED_C};
bool  dsOk[NUM_SONDAS_ESPERADAS]   = {false, false};

// AHT10 en I2C (SDA 15, SCL 7)
float tempAHT = 0.0f;
float humAHT  = 0.0f;
bool  ahtOk   = false;

// MQ-135 en GPIO4 (divisor 10k/15k, linea base 30 s)
const float MQ135_DIVISOR_R_ARRIBA = 10.0f;
const float MQ135_DIVISOR_R_ABAJO  = 15.0f;
const float MQ135_FACTOR_ESCALA    = (MQ135_DIVISOR_R_ARRIBA + MQ135_DIVISOR_R_ABAJO) / MQ135_DIVISOR_R_ABAJO; // 25/15
const uint8_t  MQ135_MUESTRAS         = 16;
const uint32_t MQ135_CALENTAMIENTO_MS = 30000;
const float    MQ135_FACTOR_ELEVADO   = 1.15f;
const float    MQ135_FACTOR_ALTO      = 1.50f;

uint32_t mqInicioMs   = 0;
float    mqBaseSumaV  = 0.0f;
uint32_t mqBaseConteo = 0;
float    mqBaseV      = 0.0f;
bool     mqBaseLista  = false;
uint32_t mqGpioMv     = 0;
float    mqAoV        = 0.0f;
const char* mqEstado  = "Calentando";

// ==================== ESTADO DE ACTUADORES Y UI ====================
enum PanelActivo {
  PANEL_NINGUNO    = 0,
  PANEL_VENTILADOR = 1,
  PANEL_CALEFACTOR = 2
};

static uint8_t     fanPct           = 0;
static uint8_t     fanPwm           = 0;
static uint8_t     heaterPct        = 0;
static uint8_t     heaterPwm        = 0;
static bool        humOn            = false;
static bool        buzzerOn         = false;
static bool        kickActive       = false;
static uint32_t    kickEndMs        = 0;

static int         lastLoggedPct    = -1;
static uint32_t    lastFanSerMs     = 0;
static int         lastLoggedHeater = -1;
static uint32_t    lastHeaterSerMs  = 0;
static PanelActivo panelActivo      = PANEL_NINGUNO;

static inline bool hayPanelAbierto() {
  return panelActivo != PANEL_NINGUNO;
}

// ==================== TACTIL RESISTIVO (COPIADO DE PRUEBA + ROTACION 3) ====================
// Ordenamiento por insercion para obtener la mediana de pocas muestras
static int medianSample(int *buf, int n) {
  for (int i = 1; i < n; i++) {
    int key = buf[i];
    int j = i - 1;
    while (j >= 0 && buf[j] > key) {
      buf[j + 1] = buf[j];
      j--;
    }
    buf[j + 1] = key;
  }
  return buf[n / 2];
}

// Lee un canal ADC tomando varias muestras y devolviendo la mediana
static int readAdcMedian(int pin) {
  int samples[TOUCH_SAMPLES];
  for (int i = 0; i < TOUCH_SAMPLES; i++) {
    samples[i] = analogRead(pin);
  }
  return medianSample(samples, TOUCH_SAMPLES);
}

// Restaura los 4 pines compartidos al modo salida digital y re-adjunta Bus_Parallel8
static void restoreDisplayBus(void) {
  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH); // CS inactivo antes de re-adjuntar

  pinMode(PIN_RS, OUTPUT);
  digitalWrite(PIN_RS, HIGH);

  pinMode(PIN_XP, OUTPUT); // D0
  pinMode(PIN_YM, OUTPUT); // D1

  tft.restoreBus();
}

// Lee X, Y, Z crudos del tactil resistivo de 4 hilos (con pantalla en reposo)
static bool readRawTouch(int &rawX, int &rawY, int &rawZ) {
  tft.waitDisplay();
  digitalWrite(PIN_CS, HIGH);

  // 1. Lectura de X: XP=HIGH, XM=LOW, YM en alta impedancia, leer YP (ADC)
  pinMode(PIN_YM, INPUT);
  pinMode(PIN_YP, INPUT);
  pinMode(PIN_XP, OUTPUT);
  pinMode(PIN_XM, OUTPUT);
  digitalWrite(PIN_XP, HIGH);
  digitalWrite(PIN_XM, LOW);
  delayMicroseconds(30);
  rawX = readAdcMedian(PIN_YP);

  // 2. Lectura de Y: YP=HIGH, YM=LOW, XP en alta impedancia, leer XM (ADC)
  pinMode(PIN_XP, INPUT);
  pinMode(PIN_XM, INPUT);
  pinMode(PIN_YP, OUTPUT);
  pinMode(PIN_YM, OUTPUT);
  digitalWrite(PIN_YP, HIGH);
  digitalWrite(PIN_YM, LOW);
  delayMicroseconds(30);
  rawY = readAdcMedian(PIN_XM);

  // 3. Lectura de Z/presion: XP=LOW, YM=HIGH, XM e YP en alta impedancia
  pinMode(PIN_XP, OUTPUT);
  digitalWrite(PIN_XP, LOW);
  pinMode(PIN_YM, OUTPUT);
  digitalWrite(PIN_YM, HIGH);
  pinMode(PIN_XM, INPUT);
  pinMode(PIN_YP, INPUT);
  delayMicroseconds(30);
  int z1 = readAdcMedian(PIN_XM);
  int z2 = readAdcMedian(PIN_YP);

  rawZ = 4095 - (z2 - z1);
  if (rawZ < 0) rawZ = 0;

  // Devolver los pines al bus paralelo de la pantalla
  restoreDisplayBus();

  return (rawZ >= MINPRESSURE && rawZ <= MAXPRESSURE);
}

/*
 * Transformacion del tactil: Vertical (rotacion 0, 240x320) -> Horizontal (rotacion 3, 320x240)
 *
 * Derivacion desde el codigo fuente de LovyanGFX (lgfx/v1/panel/Panel_LCD.hpp y Panel_HasBuffer.inl):
 *   - El panel fisico tiene panel_width = 240, panel_height = 320 y offset_rotation = 0.
 *   - En Panel_LCD::getMadCtl(3), r = 3 aplica: MAD_MV | MAD_MY | MAD_ML (MV=1, MX=0, MY=1).
 *   - En Panel_HasBuffer::_rotate_pos(x, y) para _internal_rotation = 3:
 *       1) (r & 1) == 1  -> swap(x, y)
 *       2) (1<<3) & 0b11000110 == 0 -> x fisico no se invierte: x_phys = y_rot
 *       3) (1<<3) & 0b10011100 != 0 -> y fisico se invierte:    y_phys = 319 - x_rot
 *   - Invirtiendo para obtener (px, py) en rotacion 3 desde (vx, vy) en rotacion 0:
 *       px = 319 - vy   (rango 0..319)
 *       py = vx         (rango 0..239)
 */
static void mapTouchToScreen(int rawX, int rawY, int &px, int &py) {
  int tx = rawX;
  int ty = rawY;

#if SWAP_XY
  int tmp = tx;
  tx = ty;
  ty = tmp;
#endif

  int vx, vy;
#if INVERT_X
  vx = map(tx, TS_MINX, TS_MAXX, 239, 0);
#else
  vx = map(tx, TS_MINX, TS_MAXX, 0, 239);
#endif

#if INVERT_Y
  vy = map(ty, TS_MINY, TS_MAXY, 319, 0);
#else
  vy = map(ty, TS_MINY, TS_MAXY, 0, 319);
#endif

  vx = constrain(vx, 0, 239);
  vy = constrain(vy, 0, 319);

  px = constrain(319 - vy, 0, W - 1);
  py = constrain(vx,       0, H - 1);
}

// ==================== PROTOCOLO AHT10 (I2C A MANO) ====================
bool aht10SoftReset() {
  Wire.beginTransmission(AHT10_ADDR);
  Wire.write(0xBA);
  if (Wire.endTransmission() != 0) return false;
  delay(20);
  return true;
}

bool aht10ReadStatus(uint8_t &status) {
  if (Wire.requestFrom((uint8_t)AHT10_ADDR, (uint8_t)1) != 1) return false;
  status = Wire.read();
  return true;
}

bool aht10Init() {
  Wire.beginTransmission(AHT10_ADDR);
  Wire.write(0xE1);
  Wire.write(0x08);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) return false;
  delay(10);

  uint8_t status = 0;
  if (!aht10ReadStatus(status)) return false;
  return (status & 0x08) != 0;
}

bool aht10Read(float &tempC, float &humPct) {
  uint8_t status = 0;
  if (!aht10ReadStatus(status)) return false;
  if ((status & 0x08) == 0) {
    if (!aht10Init()) return false;
  }

  Wire.beginTransmission(AHT10_ADDR);
  Wire.write(0xAC);
  Wire.write(0x33);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) return false;

  delay(80);
  uint8_t data[6];
  uint32_t t0 = millis();
  while (true) {
    if (Wire.requestFrom((uint8_t)AHT10_ADDR, (uint8_t)6) != 6) return false;
    for (int i = 0; i < 6; i++) data[i] = Wire.read();
    if ((data[0] & 0x80) == 0) break;
    if (millis() - t0 > 150) return false;
    delay(10);
  }

  if ((data[0] & 0x08) == 0) {
    aht10Init();
    return false;
  }

  uint32_t rawHum = ((uint32_t)data[1] << 12) |
                    ((uint32_t)data[2] << 4) |
                    ((uint32_t)data[3] >> 4);
  uint32_t rawTemp = (((uint32_t)data[3] & 0x0F) << 16) |
                     ((uint32_t)data[4] << 8) |
                     (uint32_t)data[5];

  humPct = (rawHum / 1048576.0f) * 100.0f;
  tempC = (rawTemp / 1048576.0f) * 200.0f - 50.0f;
  return true;
}

// ==================== DS18B20 POR DIRECCION ====================
void imprimirDireccionDS18(const DeviceAddress addr) {
  for (uint8_t i = 0; i < 8; i++) {
    if (addr[i] < 16) Serial.print("0");
    Serial.print(addr[i], HEX);
    if (i < 7) Serial.print(":");
  }
}

void ordenarDireccionesDS18(DeviceAddress addrs[], uint8_t count) {
  for (uint8_t i = 0; i < count; i++) {
    for (uint8_t j = i + 1; j < count; j++) {
      if (memcmp(addrs[j], addrs[i], sizeof(DeviceAddress)) < 0) {
        DeviceAddress tmp;
        memcpy(tmp, addrs[i], sizeof(DeviceAddress));
        memcpy(addrs[i], addrs[j], sizeof(DeviceAddress));
        memcpy(addrs[j], tmp, sizeof(DeviceAddress));
      }
    }
  }
}

void iniciarDS18B20(bool imprimirDetalle) {
  ds18b20.begin();
  ds18b20.setResolution(11);
  ds18b20.setWaitForConversion(false);
  ds18Cantidad = ds18b20.getDeviceCount();

  for (uint8_t i = 0; i < NUM_SONDAS_ESPERADAS; i++) {
    ds18Valida[i] = false;
    memset(ds18Addrs[i], 0, sizeof(DeviceAddress));
  }

  DeviceAddress encontradas[8];
  uint8_t nLeidas = 0;
  uint8_t limite = ds18Cantidad < 8 ? ds18Cantidad : 8;
  for (uint8_t i = 0; i < limite; i++) {
    if (ds18b20.getAddress(encontradas[nLeidas], i)) nLeidas++;
  }

  if (nLeidas > 1) ordenarDireccionesDS18(encontradas, nLeidas);

  uint8_t nGuardar = nLeidas < NUM_SONDAS_ESPERADAS ? nLeidas : NUM_SONDAS_ESPERADAS;
  for (uint8_t i = 0; i < nGuardar; i++) {
    memcpy(ds18Addrs[i], encontradas[i], sizeof(DeviceAddress));
    ds18Valida[i] = true;
  }

  if (imprimirDetalle) {
    Serial.print("DS18B20 encontrados en GPIO5: ");
    Serial.println(ds18Cantidad);
    for (uint8_t i = 0; i < NUM_SONDAS_ESPERADAS; i++) {
      Serial.print("  Sonda #");
      Serial.print(i + 1);
      Serial.print(": ");
      if (ds18Valida[i]) {
        imprimirDireccionDS18(ds18Addrs[i]);
        Serial.println();
      } else {
        Serial.println("No detectada");
      }
    }
  }
}

// ==================== DHT11 Y MQ-135 ====================
void actualizarDHT11(uint32_t ahora) {
  if (ahora - ultimaLecturaDhtMs < INTERVALO_DHT11_MS) return;
  ultimaLecturaDhtMs = ahora;

  float t = dht.readTemperature();
  float h = dht.readHumidity();

  if (isnan(t) || isnan(h)) {
    if (dhtFallosSeguidos < 255) dhtFallosSeguidos++;
    return;
  }

  dhtUltimaTemp     = t;
  dhtUltimaHum      = h;
  dhtTieneValor     = true;
  dhtFallosSeguidos = 0;
}

void leerMQ135(uint32_t &vGpioMv, float &vAoV) {
  uint32_t sumaMv = 0;
  for (uint8_t i = 0; i < MQ135_MUESTRAS; i++) {
    sumaMv += analogReadMilliVolts(MQ135_PIN);
  }
  vGpioMv = (sumaMv + (MQ135_MUESTRAS / 2)) / MQ135_MUESTRAS;
  vAoV = (vGpioMv / 1000.0f) * MQ135_FACTOR_ESCALA;
}

void obtenerEstadoMQ135(float vAoV, uint32_t ahora, const char *&etiqueta, uint16_t &colorEstado, float &fracRelativa) {
  float baseRef = 1.0f;
  if (!mqBaseLista) {
    if (ahora - mqInicioMs < MQ135_CALENTAMIENTO_MS) {
      mqBaseSumaV += vAoV;
      mqBaseConteo++;
      baseRef = (mqBaseConteo > 0) ? (mqBaseSumaV / (float)mqBaseConteo) : vAoV;
      if (baseRef < 0.05f) baseRef = 0.05f;
      fracRelativa = vAoV / (2.0f * baseRef);
      etiqueta = "Calentando";
      colorEstado = GRIS;
      return;
    }
    mqBaseV = (mqBaseConteo > 0) ? (mqBaseSumaV / (float)mqBaseConteo) : vAoV;
    if (mqBaseV < 0.05f) mqBaseV = 0.05f;
    mqBaseLista = true;
  }

  fracRelativa = vAoV / (2.0f * mqBaseV);
  if (vAoV < mqBaseV * MQ135_FACTOR_ELEVADO) {
    etiqueta = "Normal";
    colorEstado = VERDE;
  } else if (vAoV < mqBaseV * MQ135_FACTOR_ALTO) {
    etiqueta = "Elevado";
    colorEstado = AMARILLO;
  } else {
    etiqueta = "Alto";
    colorEstado = ROJO;
  }
}

// ==================== COLOR SEGUN VALOR ====================
uint16_t colorTemp(float t) {
  if (t < 15.0f) return CYAN;
  if (t < 25.0f) return VERDE;
  if (t < 30.0f) return AMARILLO;
  if (t < 35.0f) return NARANJA;
  return ROJO;
}

uint16_t colorHum(float h) {
  if (h < 30.0f) return NARANJA;
  if (h < 60.0f) return VERDE;
  return CYAN;
}

// Rango ideal para el bebe: 36.0 - 37.5 C
uint16_t colorBebe(float t) {
  if (t < 36.0f) return CYAN;
  if (t <= 37.5f) return VERDE;
  if (t <= 38.5f) return NARANJA;
  return ROJO;
}

// ==================== COORDENADAS DE TARJETA ====================
void coordTarjeta(int i, int &x, int &y) {
  int col = i % 3;
  int row = i / 3;
  x = MARGEN + col * (CARD_W + MARGEN);
  y = (row == 0) ? ROW1_Y : ROW2_Y;
}

// ==================== ENCABEZADO, ICONO VENTILADOR Y PIE ====================
void dibujarBebe(int cx, int cy) {
  tft.fillCircle(cx, cy, 12, CREMA);                 // cara
  tft.fillCircle(cx, cy - 2, 12, ROSA);              // gorro
  tft.fillRect(cx - 12, cy - 2, 25, 14, CREMA);      // recorta mitad inferior
  tft.fillCircle(cx, cy - 13, 3, BLANCO);            // pompon
  tft.fillCircle(cx - 4, cy + 2, 2, NEGRO);          // ojos
  tft.fillCircle(cx + 4, cy + 2, 2, NEGRO);
  tft.fillCircle(cx - 7, cy + 5, 2, CACHETE);        // cachetes
  tft.fillCircle(cx + 7, cy + 5, 2, CACHETE);
  tft.drawLine(cx - 3, cy + 7, cx, cy + 9, ROJO);    // sonrisa
  tft.drawLine(cx, cy + 9, cx + 3, cy + 7, ROJO);
}

void dibujarEscudoUN(int cx, int cy) {
  tft.fillCircle(cx, cy, 18, BLANCO);        // halo exterior
  tft.fillCircle(cx, cy, 16, VERDE_UN);
  tft.fillCircle(cx, cy, 13, BLANCO);        // anillo blanco
  tft.fillCircle(cx, cy, 10, VERDE_UN);
  tft.fillCircle(cx - 8, cy - 8, 2, BLANCO); // brillo
  tft.setTextColor(BLANCO);
  tft.setTextSize(1);
  tft.setCursor(cx - 6, cy - 4);
  tft.print("UN");
}

// Dibuja icono de ventilador (4 aspas simples + eje central)
void dibujarIconoVentilador(int cx, int cy, int r, uint16_t color, uint16_t colorCentro) {
  int w = (r >= 6) ? 3 : 2;
  tft.fillTriangle(cx, cy, cx - w, cy - r, cx + w, cy - r, color); // arriba
  tft.fillTriangle(cx, cy, cx + r, cy - w, cx + r, cy + w, color); // derecha
  tft.fillTriangle(cx, cy, cx - w, cy + r, cx + w, cy + r, color); // abajo
  tft.fillTriangle(cx, cy, cx - r, cy - w, cx - r, cy + w, color); // izquierda
  tft.fillCircle(cx, cy, (r >= 6) ? 2 : 1, colorCentro);
}

void dibujarIconoBuzzer(int cx, int cy, uint16_t color, bool on) {
  tft.fillRect(cx - 4, cy - 2, 3, 5, color);
  tft.fillTriangle(cx - 2, cy, cx + 2, cy - 4, cx + 2, cy + 4, color);
  if (on) {
    tft.drawFastVLine(cx + 4, cy - 2, 5, color);
  }
}

void dibujarChipBuzzer() {
  uint16_t iconCol = buzzerOn ? AMARILLO : GRIS;
  uint16_t textCol = buzzerOn ? BLANCO : GRIS;

  tft.fillRoundRect(CHIP_BUZ_X, CHIP_BUZ_Y, CHIP_BUZ_W, CHIP_BUZ_H, CHIP_R, TARJETA);
  tft.drawRoundRect(CHIP_BUZ_X, CHIP_BUZ_Y, CHIP_BUZ_W, CHIP_BUZ_H, CHIP_R, FONDO);

  dibujarIconoBuzzer(CHIP_BUZ_X + 7, CHIP_BUZ_Y + CHIP_BUZ_H / 2, iconCol, buzzerOn);

  tft.setTextSize(1);
  tft.setTextColor(textCol);
  tft.setCursor(CHIP_BUZ_X + 13, CHIP_BUZ_Y + 5);
  tft.print(buzzerOn ? "Buz ON" : "Buz OFF");
}

void dibujarEncabezado() {
  tft.fillRect(0, 0, W, 42, BARRA);
  dibujarBebe(24, 23);

  tft.setTextColor(BLANCO);
  tft.setTextSize(2);
  tft.setCursor(44, 6);
  tft.print("NEO");
  tft.setTextSize(1);
  tft.setCursor(44, 26);
  tft.print("Incubadora Portatil");

  dibujarChipBuzzer();
  dibujarEscudoUN(W - 26, 21);
}

void dibujarIconoGota(int cx, int cy, uint16_t color, uint16_t colorBrillo) {
  tft.fillTriangle(cx, cy - 6, cx - 4, cy + 1, cx + 4, cy + 1, color);
  tft.fillCircle(cx, cy + 1, 4, color);
  tft.drawPixel(cx - 1, cy + 1, colorBrillo);
}

// Dibuja icono simple de calor (llama estilizada)
void dibujarIconoCalor(int cx, int cy, int r, uint16_t color, uint16_t colorCentro) {
  int rw = (r >= 6) ? 4 : 3;
  int cyBase = cy + r / 3;
  tft.fillCircle(cx, cyBase, rw, color);
  tft.fillTriangle(cx - rw, cyBase, cx, cy - r, cx + rw, cyBase, color);
  int ri = (r >= 6) ? 2 : 1;
  tft.fillTriangle(cx - ri, cyBase + 1, cx, cy - r / 4, cx + ri, cyBase + 1, colorCentro);
}

void dibujarChipHumidificador() {
  uint16_t iconCol = humOn ? CYAN : GRIS;
  uint16_t textCol = humOn ? BLANCO : GRIS;

  tft.fillRoundRect(CHIP_HUM_X, CHIP_Y, CHIP_HUM_W, CHIP_H, CHIP_R, TARJETA);
  tft.drawRoundRect(CHIP_HUM_X, CHIP_Y, CHIP_HUM_W, CHIP_H, CHIP_R, BARRA);

  dibujarIconoGota(CHIP_HUM_X + 7, CHIP_Y + CHIP_H / 2, iconCol, humOn ? BLANCO : GRIS);

  tft.setTextSize(1);
  tft.setTextColor(textCol);
  tft.setCursor(CHIP_HUM_X + 12, CHIP_Y + 5);
  tft.print(humOn ? "Hum ON" : "Hum OFF");
}

void dibujarChipCalefactor() {
  uint16_t iconCol = (heaterPct > 0) ? NARANJA : GRIS;
  uint16_t textCol = (heaterPct > 0) ? BLANCO : GRIS;

  tft.fillRoundRect(CHIP_CAL_X, CHIP_Y, CHIP_CAL_W, CHIP_H, CHIP_R, TARJETA);
  tft.drawRoundRect(CHIP_CAL_X, CHIP_Y, CHIP_CAL_W, CHIP_H, CHIP_R, BARRA);

  dibujarIconoCalor(CHIP_CAL_X + 7, CHIP_Y + CHIP_H / 2, 4, iconCol, TARJETA);

  char buf[16];
  snprintf(buf, sizeof(buf), "Cal %u%%", heaterPct);
  tft.setTextSize(1);
  tft.setTextColor(textCol);
  tft.setCursor(CHIP_CAL_X + 12, CHIP_Y + 5);
  tft.print(buf);
}

void dibujarChipVentilador() {
  uint16_t iconCol = (fanPct > 0) ? CYAN : GRIS;
  uint16_t textCol = (fanPct > 0) ? BLANCO : GRIS;

  tft.fillRoundRect(CHIP_X, CHIP_Y, CHIP_W, CHIP_H, CHIP_R, TARJETA);
  tft.drawRoundRect(CHIP_X, CHIP_Y, CHIP_W, CHIP_H, CHIP_R, BARRA);

  dibujarIconoVentilador(CHIP_X + 7, CHIP_Y + CHIP_H / 2, 4, iconCol, TARJETA);

  char buf[16];
  snprintf(buf, sizeof(buf), "Vent %u%%", fanPct);
  tft.setTextSize(1);
  tft.setTextColor(textCol);
  tft.setCursor(CHIP_X + 12, CHIP_Y + 5);
  tft.print(buf);
}

void dibujarPie() {
  tft.setTextSize(1);
  tft.setTextColor(VERDE_UN);
  tft.setCursor(4, H - 19);
  tft.print("Universidad Nacional");

  tft.setTextColor(GRIS);
  tft.setCursor(4, H - 10);
  tft.print("Grupo NEO");

  dibujarChipHumidificador();
  dibujarChipCalefactor();
  dibujarChipVentilador();
}

// ==================== ICONOS DE SENSOR ====================
void dibujarIconoSensor(int cx, int cy, TipoIcono tipo) {
  if (tipo == ICONO_TEMP) {
    tft.fillCircle(cx, cy + 4, 4, ROJO);                 // bulbo
    tft.fillRoundRect(cx - 2, cy - 8, 4, 12, 2, GRIS);   // tubo
    tft.fillRect(cx - 1, cy - 2, 2, 6, ROJO);            // mercurio
    tft.drawPixel(cx - 2, cy + 3, BLANCO);
  } else if (tipo == ICONO_GOTA) {
    tft.fillTriangle(cx, cy - 8, cx - 5, cy, cx + 5, cy, CYAN);
    tft.fillCircle(cx, cy + 1, 5, CYAN);
    tft.fillCircle(cx - 2, cy, 1, BLANCO);
  } else if (tipo == ICONO_BEBE) {
    tft.fillCircle(cx, cy, 7, CREMA);
    tft.fillCircle(cx, cy - 6, 2, NARANJA);
    tft.fillCircle(cx - 2, cy - 1, 1, NEGRO);
    tft.fillCircle(cx + 2, cy - 1, 1, NEGRO);
    tft.fillCircle(cx - 4, cy + 2, 1, ROSA);
    tft.fillCircle(cx + 4, cy + 2, 1, ROSA);
    tft.drawLine(cx - 2, cy + 3, cx, cy + 4, NEGRO);
    tft.drawLine(cx, cy + 4, cx + 2, cy + 3, NEGRO);
  } else {
    // Icono de aire / gas (nube estilizada)
    tft.fillCircle(cx - 3, cy + 1, 3, CYAN);
    tft.fillCircle(cx + 1, cy - 1, 4, CYAN);
    tft.fillCircle(cx + 4, cy + 1, 3, CYAN);
    tft.fillRect(cx - 3, cy + 1, 8, 4, CYAN);
  }
}

void dibujarTarjetasBase() {
  for (int i = 0; i < NUM_TARJETAS; i++) {
    int x, y;
    coordTarjeta(i, x, y);
    tft.fillRoundRect(x, y, CARD_W, CARD_H, 8, TARJETA);
    tft.drawRoundRect(x, y, CARD_W, CARD_H, 8, BARRA);

    tft.setTextColor(GRIS);
    tft.setTextSize(1);
    tft.setCursor(x + 7, y + 7);
    tft.print(cards[i].titulo);

    dibujarIconoSensor(x + CARD_W - 13, y + 12, cards[i].icono);

    // Carril inicial de la barra
    tft.fillRoundRect(x + SPR_OFF_X + BAR_X, y + SPR_OFF_Y + BAR_Y, BAR_W, BAR_H, 3, CARRIL);
  }
}

// ==================== CONTROL DE OBJETIVOS Y ANIMACION ====================
void fijarObjetivo(int i, float v) {
  cards[i].enError = false;
  cards[i].objetivo = v;
  if (!cards[i].tieneDato) {
    cards[i].mostrado = v;
    cards[i].tieneDato = true;
  }
}

void marcarError(int i) {
  cards[i].enError = true;
}

void dibujarTarjetaSprite(int i) {
  Tarjeta &c = cards[i];

  char buf[16] = "";
  uint16_t color = GRIS;
  int relleno = 0;

  if (c.enError) {
    strcpy(buf, "Sin sensor");
    color = ROJO;
    relleno = 0;
  } else if (!c.tieneDato) {
    strcpy(buf, "--");
    color = GRIS;
    relleno = 0;
  } else {
    if (c.modo == MODO_MQ) {
      strncpy(buf, c.estadoTexto, sizeof(buf) - 1);
      color = c.colorFijo;
    } else {
      if (c.mostrado >= 100.0f || c.mostrado <= -10.0f) {
        snprintf(buf, sizeof(buf), "%.0f", c.mostrado);
      } else {
        snprintf(buf, sizeof(buf), "%.1f", c.mostrado);
      }
      color = c.color(c.mostrado);
    }

    float frac = (c.mostrado - c.minV) / (c.maxV - c.minV);
    if (frac < 0.0f) frac = 0.0f;
    if (frac > 1.0f) frac = 1.0f;
    relleno = (int)(BAR_W * frac);
  }

  // Solo repintar si algo cambio respecto al fotograma anterior
  if (!c.forzarRedibujo &&
      strcmp(buf, c.bufAnt) == 0 &&
      strcmp(c.subTexto, c.subAnt) == 0 &&
      relleno == c.rellenoAnt &&
      color == c.colorAnt &&
      c.enError == c.errorAnt &&
      c.tieneDato == c.datoAnt) {
    return;
  }

  spr.fillSprite(TARJETA);
  spr.setTextDatum(TL_DATUM);

  if (c.enError) {
    spr.setTextSize(1);
    spr.setTextColor(ROJO);
    int wTxt = strlen(buf) * 6;
    spr.setCursor((SPR_W - wTxt) / 2, 18);
    spr.print(buf);
  } else if (!c.tieneDato) {
    spr.setTextSize(3);
    spr.setTextColor(GRIS);
    int wTxt = strlen(buf) * 18;
    spr.setCursor((SPR_W - wTxt) / 2, 8);
    spr.print(buf);
  } else if (c.modo == MODO_MQ) {
    // Estado grande/mediano centrado + V_AO pequeno debajo
    int len = strlen(buf);
    if (len <= 7) {
      spr.setTextSize(2);
      int wTxt = len * 12;
      spr.setTextColor(color);
      spr.setCursor((SPR_W - wTxt) / 2, 6);
      spr.print(buf);
    } else {
      spr.setTextSize(1);
      int wTxt = len * 6;
      spr.setTextColor(color);
      spr.setCursor((SPR_W - wTxt) / 2, 10);
      spr.print(buf);
    }

    spr.setTextSize(1);
    spr.setTextColor(GRIS);
    int wSub = strlen(c.subTexto) * 6;
    spr.setCursor((SPR_W - wSub) / 2, 31);
    spr.print(c.subTexto);
  } else {
    // MODO_NUM o MODO_DHT: numero grande + unidad (+ subtitulo en MODO_DHT)
    int yNum = (c.modo == MODO_DHT) ? 2 : 8;
    int wNum = strlen(buf) * 18;
    bool esGrado = (strcmp(c.unidad, "C") == 0);
    int wUnit = esGrado ? 11 : (strlen(c.unidad) * 6);
    int gap = 2;
    int xIni = (SPR_W - (wNum + gap + wUnit)) / 2;
    if (xIni < 0) xIni = 0;

    spr.setTextSize(3);
    spr.setTextColor(color);
    spr.setCursor(xIni, yNum);
    spr.print(buf);

    int xU = xIni + wNum + gap;
    if (esGrado) {
      spr.drawCircle(xU + 2, yNum + 3, 2, color);
      spr.setTextSize(1);
      spr.setTextColor(GRIS);
      spr.setCursor(xU + 5, yNum + 14);
      spr.print("C");
    } else {
      spr.setTextSize(1);
      spr.setTextColor(GRIS);
      spr.setCursor(xU, yNum + 14);
      spr.print(c.unidad);
    }

    if (c.modo == MODO_DHT && c.subTexto[0] != '\0') {
      spr.setTextSize(1);
      spr.setTextColor(GRIS);
      int wSub = strlen(c.subTexto) * 6;
      spr.setCursor((SPR_W - wSub) / 2, 31);
      spr.print(c.subTexto);
    }
  }

  // Barra de progreso dentro del sprite
  spr.fillRoundRect(BAR_X, BAR_Y, BAR_W, BAR_H, 3, CARRIL);
  if (relleno > 0) {
    spr.fillRoundRect(BAR_X, BAR_Y, relleno, BAR_H, 3, color);
  }

  int x, y;
  coordTarjeta(i, x, y);
  spr.pushSprite(x + SPR_OFF_X, y + SPR_OFF_Y);

  strcpy(c.bufAnt, buf);
  strcpy(c.subAnt, c.subTexto);
  c.rellenoAnt = relleno;
  c.colorAnt = color;
  c.errorAnt = c.enError;
  c.datoAnt = c.tieneDato;
  c.forzarRedibujo = false;
}

void animarTarjeta(int i) {
  Tarjeta &c = cards[i];
  if (c.tieneDato && !c.enError) {
    float d = c.objetivo - c.mostrado;
    if (fabs(d) < 0.02f) c.mostrado = c.objetivo;
    else                 c.mostrado += d * SUAVIZADO;
  }
  if (!hayPanelAbierto()) {
    dibujarTarjetaSprite(i);
  }
}

void dibujarPantallaPrincipal() {
  tft.fillScreen(FONDO);
  dibujarEncabezado();
  dibujarTarjetasBase();
  dibujarPie();
  for (int i = 0; i < NUM_TARJETAS; i++) {
    cards[i].forzarRedibujo = true;
    dibujarTarjetaSprite(i);
  }
}

// ==================== PANEL SUPERPUESTO (VENTILADOR / CALEFACTOR) ====================
static uint8_t panelPctActual() {
  return (panelActivo == PANEL_CALEFACTOR) ? heaterPct : fanPct;
}

static uint16_t panelColorAcento() {
  return (panelActivo == PANEL_CALEFACTOR) ? NARANJA : CYAN;
}

static void dibujarPanelReadout() {
  uint8_t pct = panelPctActual();
  uint16_t accent = panelColorAcento();

  fanReadoutSpr.fillSprite(TARJETA);
  fanReadoutSpr.setTextDatum(TL_DATUM);

  char pctBuf[8];
  snprintf(pctBuf, sizeof(pctBuf), "%u%%", pct);
  int wTxt = strlen(pctBuf) * 24; // textSize 4 -> 24 px por caracter
  fanReadoutSpr.setTextSize(4);
  fanReadoutSpr.setTextColor(pct == 0 ? GRIS : accent);
  fanReadoutSpr.setCursor((FAN_READOUT_W - wTxt) / 2, 1);
  fanReadoutSpr.print(pctBuf);

  fanReadoutSpr.pushSprite(FAN_READOUT_X, FAN_READOUT_Y);
}

static void dibujarPanelSlider() {
  uint8_t pct = panelPctActual();
  uint16_t accent = panelColorAcento();

  fanSliderSpr.fillSprite(TARJETA);

  const int trackY   = (FAN_SLIDER_H - FAN_TRACK_H) / 2;
  const int trackR   = FAN_TRACK_H / 2;
  const int knobMinX = FAN_KNOB_R;
  const int knobMaxX = FAN_SLIDER_W - 1 - FAN_KNOB_R;
  const int knobX    = knobMinX + ((int)pct * (knobMaxX - knobMinX) + 50) / 100;
  const int knobY    = FAN_SLIDER_H / 2;

  // Carril oscuro con borde de la paleta
  fanSliderSpr.fillRoundRect(0, trackY, FAN_SLIDER_W, FAN_TRACK_H, trackR, CARRIL);
  fanSliderSpr.drawRoundRect(0, trackY, FAN_SLIDER_W, FAN_TRACK_H, trackR, BARRA);

  // Relleno con color de acento proporcional al porcentaje
  if (pct > 0) {
    int fillW = knobX;
    if (fillW > 0) {
      fanSliderSpr.fillRoundRect(0, trackY, fillW, FAN_TRACK_H, trackR, accent);
    }
  }

  // Perilla redonda
  fanSliderSpr.fillCircle(knobX, knobY, FAN_KNOB_R, BLANCO);
  fanSliderSpr.drawCircle(knobX, knobY, FAN_KNOB_R, GRIS);
  fanSliderSpr.fillCircle(knobX, knobY, 5, pct == 0 ? BARRA : accent);

  fanSliderSpr.pushSprite(FAN_SLIDER_X, FAN_SLIDER_Y);
}

static void dibujarPanelBotones() {
  tft.setTextDatum(TL_DATUM);

  // Boton "0%"
  tft.fillRoundRect(FAN_BTN_0_X, FAN_BTN_Y, FAN_BTN_0_W, FAN_BTN_H, FAN_BTN_R, CARRIL);
  tft.drawRoundRect(FAN_BTN_0_X, FAN_BTN_Y, FAN_BTN_0_W, FAN_BTN_H, FAN_BTN_R, ROJO);
  tft.setTextSize(2);
  tft.setTextColor(BLANCO);
  tft.setCursor(FAN_BTN_0_X + (FAN_BTN_0_W - 24) / 2, FAN_BTN_Y + 8);
  tft.print("0%");

  // Boton "100%"
  tft.fillRoundRect(FAN_BTN_100_X, FAN_BTN_Y, FAN_BTN_100_W, FAN_BTN_H, FAN_BTN_R, CARRIL);
  tft.drawRoundRect(FAN_BTN_100_X, FAN_BTN_Y, FAN_BTN_100_W, FAN_BTN_H, FAN_BTN_R, VERDE);
  tft.setTextColor(BLANCO);
  tft.setCursor(FAN_BTN_100_X + (FAN_BTN_100_W - 48) / 2, FAN_BTN_Y + 8);
  tft.print("100%");

  // Boton "Cerrar"
  tft.fillRoundRect(FAN_BTN_CLOSE_X, FAN_BTN_Y, FAN_BTN_CLOSE_W, FAN_BTN_H, FAN_BTN_R, BARRA);
  tft.drawRoundRect(FAN_BTN_CLOSE_X, FAN_BTN_Y, FAN_BTN_CLOSE_W, FAN_BTN_H, FAN_BTN_R, GRIS);
  tft.setTextColor(BLANCO);
  tft.setCursor(FAN_BTN_CLOSE_X + (FAN_BTN_CLOSE_W - 72) / 2, FAN_BTN_Y + 8);
  tft.print("Cerrar");
}

static void abrirPanel(PanelActivo tipo) {
  if (tipo == PANEL_NINGUNO || hayPanelAbierto()) return;
  panelActivo = tipo;

  // Sombra + tarjeta grande redondeada centrada
  tft.fillRoundRect(PANEL_X + 4, PANEL_Y + 4, PANEL_W, PANEL_H, PANEL_R, SOMBRA);
  tft.fillRoundRect(PANEL_X, PANEL_Y, PANEL_W, PANEL_H, PANEL_R, TARJETA);
  tft.drawRoundRect(PANEL_X, PANEL_Y, PANEL_W, PANEL_H, PANEL_R, BARRA);
  tft.drawRoundRect(PANEL_X + 1, PANEL_Y + 1, PANEL_W - 2, PANEL_H - 2, PANEL_R - 1, BARRA);

  // Titulo con icono
  if (panelActivo == PANEL_CALEFACTOR) {
    dibujarIconoCalor(PANEL_X + 22, PANEL_Y + 19, 7, NARANJA, TARJETA);
  } else {
    dibujarIconoVentilador(PANEL_X + 22, PANEL_Y + 19, 7, CYAN, TARJETA);
  }
  tft.setTextSize(2);
  tft.setTextColor(BLANCO);
  tft.setCursor(PANEL_X + 36, PANEL_Y + 12);
  tft.print(panelActivo == PANEL_CALEFACTOR ? "Calefactor" : "Ventilador");
  tft.drawFastHLine(PANEL_X + 14, PANEL_Y + 34, PANEL_W - 28, BARRA);

  dibujarPanelReadout();
  dibujarPanelSlider();
  dibujarPanelBotones();
}

static void cerrarPanel() {
  panelActivo = PANEL_NINGUNO;
  dibujarPantallaPrincipal();
}

// ==================== CONTROL DE ACTUADORES (PWM) ====================
static uint8_t pctToPwm(uint8_t pct) {
  if (pct == 0) return 0;
  return (uint8_t)((pct * 255 + 50) / 100);
}

static void logFanChange(const char *origen, bool forceLog) {
  if ((int)fanPct == lastLoggedPct) return;

  uint32_t now = millis();
  if (!forceLog && (now - lastFanSerMs) < SERIAL_THROTTLE_MS) return;

  lastFanSerMs  = now;
  lastLoggedPct = fanPct;
  Serial.printf("[%s] Ventilador: %u%% (PWM %u/255)\n", origen, fanPct, fanPwm);
}

static void setFanPercent(uint8_t newPct, const char *origen, bool dragging) {
  newPct = constrain(newPct, 0, 100);
  if (newPct == fanPct) return;

  uint8_t prevPct = fanPct;
  fanPct = newPct;
  fanPwm = pctToPwm(fanPct);

  // Empujon de arranque: si pasa de 0 % a menos del umbral, aplicar 100 % durante 500 ms
  if (prevPct == 0 && fanPct > 0 && fanPct < KICK_THRESHOLD_PCT) {
    kickActive = true;
    kickEndMs  = millis() + KICK_DURATION_MS;
    ledcWrite(PIN_VENTILADOR, 255);
  } else if (fanPct == 0 || fanPct >= KICK_THRESHOLD_PCT) {
    kickActive = false;
    ledcWrite(PIN_VENTILADOR, fanPwm);
  } else if (!kickActive) {
    ledcWrite(PIN_VENTILADOR, fanPwm);
  }

  if (panelActivo == PANEL_VENTILADOR) {
    dibujarPanelReadout();
    dibujarPanelSlider();
  } else if (!hayPanelAbierto()) {
    dibujarChipVentilador();
  }
  logFanChange(origen, !dragging);
}

static void logHeaterChange(const char *origen, bool forceLog) {
  if ((int)heaterPct == lastLoggedHeater) return;

  uint32_t now = millis();
  if (!forceLog && (now - lastHeaterSerMs) < SERIAL_THROTTLE_MS) return;

  lastHeaterSerMs  = now;
  lastLoggedHeater = heaterPct;
  Serial.printf("[%s] Calefactor: %u%% (PWM %u/255)\n", origen, heaterPct, heaterPwm);
}

static void setHeaterPercent(uint8_t newPct, const char *origen, bool dragging) {
  newPct = constrain(newPct, 0, 100);
  if (newPct == heaterPct) return;

  heaterPct = newPct;
  heaterPwm = pctToPwm(heaterPct);
  ledcWrite(PIN_CALEFACTOR, heaterPwm);

  if (panelActivo == PANEL_CALEFACTOR) {
    dibujarPanelReadout();
    dibujarPanelSlider();
  } else if (!hayPanelAbierto()) {
    dibujarChipCalefactor();
  }
  logHeaterChange(origen, !dragging);
}

static void setHumidifier(bool on, const char *origen) {
  if (on == humOn) return;
  humOn = on;
  digitalWrite(PIN_HUMIDIFICADOR, humOn ? HIGH : LOW);
  if (!hayPanelAbierto()) {
    dibujarChipHumidificador();
  }
  Serial.printf("[%s] Humidificador: %s\n", origen, humOn ? "ON" : "OFF");
}

static void setBuzzer(bool on, const char *origen) {
  if (on == buzzerOn) return;
  buzzerOn = on;
  digitalWrite(PIN_BUZZER, buzzerOn ? HIGH : LOW);
  if (!hayPanelAbierto()) {
    dibujarChipBuzzer();
  }
  Serial.printf("[%s] Buzzer: %s\n", origen, buzzerOn ? "ON" : "OFF");
}

static uint8_t sliderXToPercent(int px) {
  const int trackStart = FAN_SLIDER_X + FAN_KNOB_R;
  const int trackEnd   = FAN_SLIDER_X + FAN_SLIDER_W - 1 - FAN_KNOB_R;
  int clamped = constrain(px, trackStart, trackEnd);
  int span = trackEnd - trackStart;
  return (uint8_t)(((clamped - trackStart) * 100 + span / 2) / span);
}

// ==================== SERIAL ENTRADA ("v NN", "r NN", "h 1/0", "b 1/0" + Enter) ====================
static bool parseBinaryArg(const char *p, bool &outOn) {
  while (*p == ' ' || *p == '\t') p++;
  if (*p != '0' && *p != '1') return false;
  outOn = (*p == '1');
  p++;
  while (*p == ' ' || *p == '\t') p++;
  return (*p == '\0');
}

static bool parsePercentArg(const char *p, uint8_t &outPct) {
  while (*p == ' ' || *p == '\t') p++;
  if (*p == '\0') return false;

  int val = 0;
  while (*p != '\0') {
    if (*p >= '0' && *p <= '9') {
      val = val * 10 + (*p - '0');
      if (val > 100) return false;
    } else if (*p == ' ' || *p == '\t') {
      while (*p == ' ' || *p == '\t') p++;
      return (*p == '\0');
    } else {
      return false;
    }
    p++;
  }
  outPct = (uint8_t)val;
  return true;
}

static void handleSerialInput(void) {
  static char buf[24];
  static uint8_t idx = 0;

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (idx == 0) continue;
      buf[idx] = '\0';
      idx = 0;

      char *p = buf;
      while (*p == ' ' || *p == '\t') p++;

      if (*p == 'v' || *p == 'V') {
        uint8_t val = 0;
        if (parsePercentArg(p + 1, val)) {
          setFanPercent(val, "Serial", false);
        } else {
          Serial.println("[Serial] Formato invalido. Usa: v NN (0..100)");
        }
      } else if (*p == 'r' || *p == 'R') {
        uint8_t val = 0;
        if (parsePercentArg(p + 1, val)) {
          setHeaterPercent(val, "Serial", false);
        } else {
          Serial.println("[Serial] Formato invalido. Usa: r NN (0..100)");
        }
      } else if (*p == 'h' || *p == 'H') {
        bool on = false;
        if (parseBinaryArg(p + 1, on)) {
          setHumidifier(on, "Serial");
        } else {
          Serial.println("[Serial] Formato invalido. Usa: h 0 o h 1");
        }
      } else if (*p == 'b' || *p == 'B') {
        bool on = false;
        if (parseBinaryArg(p + 1, on)) {
          setBuzzer(on, "Serial");
        } else {
          Serial.println("[Serial] Formato invalido. Usa: b 0 o b 1");
        }
      } else {
        Serial.println("[Serial] Comando desconocido. Usa: v NN, r NN, h 0/1 o b 0/1");
      }
    } else if (idx < sizeof(buf) - 1) {
      buf[idx++] = c;
    }
  }
}

// ==================== TACTIL EN LOOP (NO BLOQUEANTE, ~35 ms) ====================
static void aplicarPorcentajePanel(uint8_t pct, const char *origen, bool dragging) {
  if (panelActivo == PANEL_CALEFACTOR) {
    setHeaterPercent(pct, origen, dragging);
  } else if (panelActivo == PANEL_VENTILADOR) {
    setFanPercent(pct, origen, dragging);
  }
}

static void actualizarTactil(uint32_t ahora) {
  if (ahora - ultimoTactilMs < INTERVALO_TACTIL_MS) return;
  ultimoTactilMs = ahora;

  static bool    touchHeld    = false;
  static bool    draggingBar  = false;
  static uint8_t releaseCount = 0;

  int rawX = 0, rawY = 0, rawZ = 0;
  bool touched = readRawTouch(rawX, rawY, rawZ);

  if (touched) {
    releaseCount = 0;

    int px = 0, py = 0;
    mapTouchToScreen(rawX, rawY, px, py);

#if DEBUG_TACTIL
    tft.drawFastHLine(px - 6, py, 13, ROSA);
    tft.drawFastVLine(px, py - 6, 13, ROSA);
#endif

    if (!touchHeld) {
      touchHeld = true;

      if (!hayPanelAbierto()) {
        if (py >= (CHIP_Y - 6) && py <= H) {
          if (px >= (CHIP_X - 1) && px <= W) {
            abrirPanel(PANEL_VENTILADOR);
          } else if (px >= (CHIP_CAL_X - 1) && px < (CHIP_X - 1)) {
            abrirPanel(PANEL_CALEFACTOR);
          } else if (px >= (CHIP_HUM_X - 2) && px < (CHIP_CAL_X - 1)) {
            setHumidifier(!humOn, "Tactil");
          }
        } else if (py >= 0 && py <= 42 &&
                   px >= (CHIP_BUZ_X - 4) && px <= (CHIP_BUZ_X + CHIP_BUZ_W + 4)) {
          setBuzzer(!buzzerOn, "Tactil");
        }
      } else {
        bool inSlider = (px >= FAN_SLIDER_X && px <= (FAN_SLIDER_X + FAN_SLIDER_W) &&
                         py >= (FAN_SLIDER_Y - FAN_SLIDER_PAD_Y) &&
                         py <= (FAN_SLIDER_Y + FAN_SLIDER_H + FAN_SLIDER_PAD_Y));
        if (inSlider) {
          draggingBar = true;
          aplicarPorcentajePanel(sliderXToPercent(px), "Barra", true);
        } else if (py >= FAN_BTN_Y && py <= (FAN_BTN_Y + FAN_BTN_H)) {
          if (px >= FAN_BTN_0_X && px <= (FAN_BTN_0_X + FAN_BTN_0_W)) {
            aplicarPorcentajePanel(0, "Boton 0%", false);
          } else if (px >= FAN_BTN_100_X && px <= (FAN_BTN_100_X + FAN_BTN_100_W)) {
            aplicarPorcentajePanel(100, "Boton 100%", false);
          } else if (px >= FAN_BTN_CLOSE_X && px <= (FAN_BTN_CLOSE_X + FAN_BTN_CLOSE_W)) {
            cerrarPanel();
          }
        }
      }
    } else if (hayPanelAbierto() && draggingBar) {
      aplicarPorcentajePanel(sliderXToPercent(px), "Barra", true);
    }
  } else if (touchHeld) {
    if (++releaseCount >= 2) {
      if (draggingBar) {
        if (panelActivo == PANEL_CALEFACTOR) {
          logHeaterChange("Barra", true);
        } else if (panelActivo == PANEL_VENTILADOR) {
          logFanChange("Barra", true);
        }
      }
      touchHeld    = false;
      draggingBar  = false;
      releaseCount = 0;
    }
  }
}

// ==================== SERIAL CADA 2 S ====================
void imprimirSerial() {
  if (ahtOk) {
    Serial.print("Temp AHT10: ");
    Serial.print(tempAHT, 1);
    Serial.print(" C | Humedad AHT10: ");
    Serial.print(humAHT, 1);
    Serial.print(" %");
  } else {
    Serial.print("AHT10: sin respuesta (0x38)");
  }

  if (dhtFallosSeguidos >= DHT11_MAX_FALLOS) {
    Serial.print(" | DHT11: sin respuesta (GPIO6)");
  } else if (dhtTieneValor) {
    Serial.print(" | Temp DHT11: ");
    Serial.print(dhtUltimaTemp, 1);
    Serial.print(" C | Humedad DHT11: ");
    Serial.print(dhtUltimaHum, 1);
    Serial.print(" %");
  } else {
    Serial.print(" | DHT11: esperando");
  }

  for (uint8_t i = 0; i < NUM_SONDAS_ESPERADAS; i++) {
    Serial.print(" | DS18B20 #");
    Serial.print(i + 1);
    Serial.print(": ");
    if (dsOk[i]) {
      Serial.print(tempDS[i], 1);
      Serial.print(" C");
    } else {
      Serial.print("Desconectada");
    }
  }

  Serial.print(" | MQ-135: ");
  Serial.print(mqAoV, 2);
  Serial.print(" V (");
  Serial.print(mqGpioMv);
  Serial.print(" mV GPIO4, ");
  Serial.print(mqEstado);
  Serial.print(") | Cal: ");
  Serial.print(heaterPct);
  Serial.print("% | Vent: ");
  Serial.print(fanPct);
  Serial.println("%");
}

static void imprimirCsvCalefactor(uint32_t ahora) {
  Serial.print(ahora);
  Serial.print(",");
  Serial.print(heaterPct);
  Serial.print(",");
  if (ahtOk) Serial.print(tempAHT, 2);
  else       Serial.print("nan");
  Serial.print(",");
  if (dsOk[0]) Serial.print(tempDS[0], 2);
  else         Serial.print("nan");
  Serial.print(",");
  if (dsOk[1]) Serial.print(tempDS[1], 2);
  else         Serial.print("nan");
  Serial.print(",");
  Serial.println(fanPct);
}

// ==================== SETUP / LOOP ====================
void setup() {
  // SEGURIDAD: apagar otros actuadores antes de cualquier otra configuracion
  pinMode(PIN_CALEFACTOR, OUTPUT);
  digitalWrite(PIN_CALEFACTOR, LOW);
  pinMode(PIN_HUMIDIFICADOR, OUTPUT);
  digitalWrite(PIN_HUMIDIFICADOR, LOW);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);

  // Configurar PWM del ventilador y del calefactor apagados al arrancar
  ledcAttach(PIN_VENTILADOR, FAN_PWM_FREQ, FAN_PWM_RES);
  ledcWrite(PIN_VENTILADOR, 0);
  ledcAttach(PIN_CALEFACTOR, HEATER_PWM_FREQ, HEATER_PWM_RES);
  ledcWrite(PIN_CALEFACTOR, 0);

  Serial.begin(115200);
  Serial.setTxTimeoutMs(0); // No bloquear si no hay monitor serie abierto

  // Resolucion ADC 12 bits para tactil + atenuacion 11 dB en GPIO4 para MQ-135
  analogReadResolution(12);
  analogSetPinAttenuation(MQ135_PIN, ADC_11db);

  // Inicializar pantalla en horizontal 320x240 (rotacion 3) y sprites
  tft.init();
  tft.setRotation(3);
  spr.setColorDepth(16);
  spr.createSprite(SPR_W, SPR_H);
  fanReadoutSpr.setColorDepth(16);
  fanReadoutSpr.createSprite(FAN_READOUT_W, FAN_READOUT_H);
  fanSliderSpr.setColorDepth(16);
  fanSliderSpr.createSprite(FAN_SLIDER_W, FAN_SLIDER_H);

  dibujarPantallaPrincipal();

  // Inicializar I2C y sensor AHT10
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  if (!aht10Init()) {
    Serial.println("AHT10 no responde en 0x38 — reintentando...");
    aht10SoftReset();
    aht10Init();
  }

  // Inicializar DHT11 en GPIO6
  dht.begin();

  // Inicializar bus 1-Wire y DS18B20 (11 bits, no bloqueante)
  iniciarDS18B20(true);
  if (ds18Cantidad > 0) {
    ds18b20.requestTemperatures();
    ds18ConversionPendiente = true;
  }
  if (!ds18Valida[0]) marcarError(0);
  if (!ds18Valida[1]) marcarError(4);

  for (int i = 0; i < NUM_TARJETAS; i++) {
    dibujarTarjetaSprite(i);
  }

  mqInicioMs         = millis();
  ultimaLecturaMs    = mqInicioMs;
  ultimaLecturaDhtMs = mqInicioMs;
  ultimoSerialMs     = mqInicioMs;
  ultimoCsvMs        = mqInicioMs;
  ultimoTactilMs     = mqInicioMs;
  tAnim              = mqInicioMs;
}

void loop() {
  uint32_t ahora = millis();

  // Finalizar empujon de arranque del ventilador al cumplirse el tiempo
  if (kickActive && (int32_t)(ahora - kickEndMs) >= 0) {
    kickActive = false;
    ledcWrite(PIN_VENTILADOR, fanPwm);
  }

  // Comandos Serial ("v NN" + Enter)
  handleSerialInput();

  // Lectura tactil cada ~35 ms (no frena la animacion)
  actualizarTactil(ahora);

  // Lectura independiente del DHT11 cada 2 s
  actualizarDHT11(ahora);

  // Lectura de sensores cada 500 ms (sigue activa aunque el panel este abierto)
  if (ahora - ultimaLecturaMs >= INTERVALO_LECTURA_MS) {
    ultimaLecturaMs = ahora;

    // 1. AHT10 -> Temp. Aire (tarjeta 1) y Humedad (tarjeta 2)
    ahtOk = aht10Read(tempAHT, humAHT);
    if (ahtOk) {
      fijarObjetivo(1, tempAHT);
      fijarObjetivo(2, humAHT);
    } else {
      marcarError(1);
      marcarError(2);
      aht10SoftReset();
      aht10Init();
    }

    // 2. DHT11 -> Entrada (tarjeta 3)
    if (dhtFallosSeguidos >= DHT11_MAX_FALLOS) {
      marcarError(3);
    } else if (dhtTieneValor) {
      snprintf(cards[3].subTexto, sizeof(cards[3].subTexto), "Hum: %.0f%%", dhtUltimaHum);
      fijarObjetivo(3, dhtUltimaTemp);
    }

    // 3. DS18B20 por direccion -> Temp. Bebe #1 (tarjeta 0) y Sonda 2 #2 (tarjeta 4)
    const int idxTarjetaDS[NUM_SONDAS_ESPERADAS] = {0, 4};
    bool algunaFallo = false;
    for (uint8_t i = 0; i < NUM_SONDAS_ESPERADAS; i++) {
      dsOk[i] = false;
      tempDS[i] = DEVICE_DISCONNECTED_C;
      if (ds18Valida[i] && ds18ConversionPendiente) {
        tempDS[i] = ds18b20.getTempC(ds18Addrs[i]);
        if (tempDS[i] != DEVICE_DISCONNECTED_C) {
          dsOk[i] = true;
          fijarObjetivo(idxTarjetaDS[i], tempDS[i]);
        } else {
          algunaFallo = true;
          marcarError(idxTarjetaDS[i]);
        }
      } else {
        marcarError(idxTarjetaDS[i]);
      }
    }

    if (algunaFallo || ds18Cantidad != NUM_SONDAS_ESPERADAS) {
      uint8_t cantidadPrevia = ds18Cantidad;
      iniciarDS18B20(false);
      if (ds18Cantidad != cantidadPrevia) {
        Serial.print("Cambio en sondas DS18B20 (");
        Serial.print(cantidadPrevia);
        Serial.print(" -> ");
        Serial.print(ds18Cantidad);
        Serial.println(")");
      }
    }

    if (ds18Cantidad > 0) {
      ds18b20.requestTemperatures();
      ds18ConversionPendiente = true;
    } else {
      ds18ConversionPendiente = false;
    }

    // 4. MQ-135 -> Aire (tarjeta 5)
    leerMQ135(mqGpioMv, mqAoV);
    uint16_t mqColor = GRIS;
    float mqFrac = 0.0f;
    obtenerEstadoMQ135(mqAoV, ahora, mqEstado, mqColor, mqFrac);
    strncpy(cards[5].estadoTexto, mqEstado, sizeof(cards[5].estadoTexto) - 1);
    snprintf(cards[5].subTexto, sizeof(cards[5].subTexto), "%.2f V", mqAoV);
    cards[5].colorFijo = mqColor;
    fijarObjetivo(5, mqFrac);

    // 5. Unico corte de seguridad del calefactor (no es control en lazo cerrado)
    if (heaterPct > 0) {
      if (ahtOk && tempAHT > SEGURIDAD_MAX_AHT_C) {
        Serial.printf("[Seguridad] Corte calefactor -> 0%%: AHT10 = %.1f C (> %.1f C)\n",
                      tempAHT, SEGURIDAD_MAX_AHT_C);
        setHeaterPercent(0, "Seguridad", false);
      } else {
        for (uint8_t i = 0; i < NUM_SONDAS_ESPERADAS; i++) {
          if (dsOk[i] && tempDS[i] > SEGURIDAD_MAX_DS18_C) {
            Serial.printf("[Seguridad] Corte calefactor -> 0%%: DS18B20 #%u = %.1f C (> %.1f C)\n",
                          i + 1, tempDS[i], SEGURIDAD_MAX_DS18_C);
            setHeaterPercent(0, "Seguridad", false);
            break;
          }
        }
      }
    }
  }

  // Animacion suave cada 40 ms (no redibuja tarjetas si el panel esta abierto)
  if (ahora - tAnim >= ANIM_MS) {
    tAnim = ahora;
    for (int i = 0; i < NUM_TARJETAS; i++) {
      animarTarjeta(i);
    }
  }

  // Registro CSV cada 1 s mientras el calefactor este > 0 % (prueba escalon)
  if (heaterPct > 0 && (ahora - ultimoCsvMs >= INTERVALO_CSV_MS)) {
    ultimoCsvMs = ahora;
    imprimirCsvCalefactor(ahora);
  }

  // Reporte por Serial cada 2 s
  if (ahora - ultimoSerialMs >= INTERVALO_SERIAL_MS) {
    ultimoSerialMs = ahora;
    imprimirSerial();
  }
}
