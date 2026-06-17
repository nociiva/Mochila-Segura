
#include "Arduino.h"
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ── Pines ─────────────────────────────────────────────────────
#define PIN_MC38          26
#define PIN_IR_RECEPTOR   27
#define PIN_IR_EMISOR     25

// ── IR: parámetros NEC ────────────────────────────────────────
// Portadora 38kHz → semi-periodo = 13µs
#define IR_T              560      // unidad NEC en µs
#define IR_HDR_MARK       9000     // cabecera marca  (16T)
#define IR_HDR_SPACE      4500     // cabecera espacio (8T)
#define IR_BIT_MARK       560      // marca de bit    (1T)
#define IR_ONE_SPACE      1690     // espacio bit '1' (3T)
#define IR_ZERO_SPACE     560      // espacio bit '0' (1T)
#define IR_STOP_MARK      560      // marca de parada
#define IR_INTERVAL_MS    110      // intervalo entre tramas NEC (~9 fps)

// Dirección y comando NEC arbitrarios (identifican el emisor)
#define NEC_ADDR          0x00
#define NEC_CMD           0xA5

// ── Debounce ──────────────────────────────────────────────────
#define DEBOUNCE_MS       80

// ── Timeout IR: si no se recibe trama en X ms → ABIERTO ───────
// Debe ser mayor que IR_INTERVAL_MS con margen
#define IR_TIMEOUT_MS     350

// ── Re-advertising BLE ────────────────────────────────────────
#define RECONECTAR_MS     5000

// ── BLE UUIDs ─────────────────────────────────────────────────
#define SERVICE_UUID        "12345678-1234-1234-1234-123456789012"
#define CHARACTERISTIC_UUID "abcdefab-cdef-abcd-efab-cdefabcdefab"

// ── Estados ───────────────────────────────────────────────────
enum EstadoSistema { SEGURO, ALERTA };
EstadoSistema estadoActual   = SEGURO;
EstadoSistema estadoAnterior = SEGURO;

// ── Sensores ──────────────────────────────────────────────────
bool mc38_abierto      = false;
bool ir_abierto        = false;
bool mc38_raw_anterior = false;
unsigned long t_ultimo_mc38 = 0;

// Control IR por timeout (más robusto que leer flanco)
volatile unsigned long t_ultima_recepcion_ir = 0;
volatile bool ir_recibido_alguna_vez         = false;

// ── BLE ───────────────────────────────────────────────────────
BLEServer*         pServer         = nullptr;
BLECharacteristic* pCharacteristic = nullptr;
bool clienteConectado    = false;
bool pendienteReadvertise = false;
unsigned long t_reconectar = 0;

// ── Temporización IR emisión ──────────────────────────────────
unsigned long t_ir_emision = 0;

// ── Prototipos ────────────────────────────────────────────────
void  iniciarAdvertising();
void  emitirMarca(uint16_t us);
void  emitirEspacio(uint16_t us);
void  emitirTramaNEC(uint8_t addr, uint8_t cmd);
void  leerMC38();
void  leerIR();
void  actualizarEstado();
void  enviarBLE(const char* msg);
void  modoSeguro();
void  modoAlerta();

// ── Callback TSOP (interrupción por flanco de bajada) ─────────
void IRAM_ATTR onIRRecibido() {
  // El TSOP pone LOW cuando detecta portadora → haz presente
  t_ultima_recepcion_ir = millis();
  ir_recibido_alguna_vez = true;
}

// ─────────────────────────────────────────────────────────────
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override {
    clienteConectado     = true;
    pendienteReadvertise = false;
    Serial.println("[BLE] Cliente conectado");
  }
  void onDisconnect(BLEServer*) override {
    clienteConectado     = false;
    pendienteReadvertise = true;
    t_reconectar         = millis();
    Serial.println("[BLE] Cliente desconectado");
  }
};

// ─────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== Sistema Seguridad Mochila v3.0 BLE ===");

  // Pines sensores
  pinMode(PIN_MC38,        INPUT_PULLUP);
  pinMode(PIN_IR_RECEPTOR, INPUT);       
  pinMode(PIN_IR_EMISOR,   OUTPUT);
  digitalWrite(PIN_IR_EMISOR, LOW);


  attachInterrupt(digitalPinToInterrupt(PIN_IR_RECEPTOR),
                  onIRRecibido, FALLING);

  mc38_raw_anterior = digitalRead(PIN_MC38);
  mc38_abierto      = (mc38_raw_anterior == HIGH);

  BLEDevice::init("Mochila_Segura");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  BLEService* pService = pServer->createService(SERVICE_UUID);
  pCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID,
    BLECharacteristic::PROPERTY_NOTIFY |
    BLECharacteristic::PROPERTY_READ
  );
  pCharacteristic->addDescriptor(new BLE2902());
  pService->start();
  iniciarAdvertising();

  t_ir_emision          = millis();
  t_ultima_recepcion_ir = millis(); // evitar alerta falsa al arranque
  Serial.println("[BLE] Listo — esperando cliente...");
}

// ─────────────────────────────────────────────────────────────
void loop() {
  unsigned long ahora = millis();

  if (pendienteReadvertise && (ahora - t_reconectar >= RECONECTAR_MS)) {
    pendienteReadvertise = false;
    iniciarAdvertising();
  }

  if (ahora - t_ir_emision >= IR_INTERVAL_MS) {
    t_ir_emision = ahora;
    emitirTramaNEC(NEC_ADDR, NEC_CMD);
  }

  leerMC38();
  leerIR();
  actualizarEstado();
}


void emitirMarca(uint16_t us) {
  unsigned long fin = micros() + us;
  while (micros() < fin) {
    digitalWrite(PIN_IR_EMISOR, HIGH);
    delayMicroseconds(9);   // ~13µs periodo, ajustado por overhead
    digitalWrite(PIN_IR_EMISOR, LOW);
    delayMicroseconds(4);
  }
}


void emitirEspacio(uint16_t us) {
  digitalWrite(PIN_IR_EMISOR, LOW);
  delayMicroseconds(us);
}


void emitirTramaNEC(uint8_t addr, uint8_t cmd) {
  // Cabecera
  emitirMarca(IR_HDR_MARK);
  emitirEspacio(IR_HDR_SPACE);

  // 4 bytes: addr, ~addr, cmd, ~cmd
  uint8_t bytes[4] = { addr, (uint8_t)~addr, cmd, (uint8_t)~cmd };

  for (int b = 0; b < 4; b++) {
    for (int bit = 0; bit < 8; bit++) {
      emitirMarca(IR_BIT_MARK);
      if (bytes[b] & (1 << bit)) {
        emitirEspacio(IR_ONE_SPACE);
      } else {
        emitirEspacio(IR_ZERO_SPACE);
      }
    }
  }

  // Parada
  emitirMarca(IR_STOP_MARK);
  emitirEspacio(0);
}

void leerMC38() {
  bool raw = digitalRead(PIN_MC38);

  if (raw != mc38_raw_anterior) {
    mc38_raw_anterior = raw;
    t_ultimo_mc38     = millis();
  }

  if ((millis() - t_ultimo_mc38) >= DEBOUNCE_MS) {
    bool nuevo = (raw == HIGH);
    if (nuevo != mc38_abierto) {
      mc38_abierto = nuevo;
      Serial.print("[MC-38] ");
      Serial.println(mc38_abierto ? "ABIERTO" : "CERRADO");
    }
  }
}

// ─────────────────────────────────────────────────────────────
//  IR: si no llega señal en IR_TIMEOUT_MS → haz interrumpido
//  La interrupción actualiza t_ultima_recepcion_ir cada vez
//  que el TSOP detecta portadora (flanco de bajada).
// ─────────────────────────────────────────────────────────────
void leerIR() {
  if (!ir_recibido_alguna_vez) return; // esperar primera trama

  unsigned long ultima = t_ultima_recepcion_ir; // copia atómica
  bool timeout = (millis() - ultima) > IR_TIMEOUT_MS;

  if (timeout != ir_abierto) {
    ir_abierto = timeout;
    Serial.print("[IR]    ");
    Serial.println(ir_abierto ? "ABIERTO (haz interrumpido)" : "CERRADO (haz activo)");
  }
}

// ─────────────────────────────────────────────────────────────
void actualizarEstado() {
  estadoActual = (mc38_abierto || ir_abierto) ? ALERTA : SEGURO;

  if (estadoActual != estadoAnterior) {
    estadoAnterior = estadoActual;
    (estadoActual == ALERTA) ? modoAlerta() : modoSeguro();
  }
}

// ─────────────────────────────────────────────────────────────
void enviarBLE(const char* msg) {
  if (!clienteConectado) {
    Serial.print("[BLE] Sin cliente — mensaje perdido: ");
    Serial.println(msg);
    return;
  }
  pCharacteristic->setValue((uint8_t*)msg, strlen(msg));
  pCharacteristic->notify();
  Serial.print("[BLE] Enviado: ");
  Serial.println(msg);
}

// ─────────────────────────────────────────────────────────────
void modoSeguro() {
  Serial.println(">>> MODO SEGURO <<<");
  enviarBLE("SEGURO");
}

// ─────────────────────────────────────────────────────────────
void modoAlerta() {
  Serial.println("!!! MODO ALERTA !!!");
  Serial.print("    MC-38: ");
  Serial.print(mc38_abierto ? "ABIERTO" : "cerrado");
  Serial.print("  |  IR: ");
  Serial.println(ir_abierto ? "ABIERTO" : "cerrado");

  if (mc38_abierto && ir_abierto) {
    enviarBLE("ALERTA:AMBOS");
  } else if (mc38_abierto) {
    enviarBLE("ALERTA:MC38");
  } else {
    enviarBLE("ALERTA:IR");
  }
}

// ─────────────────────────────────────────────────────────────
void iniciarAdvertising() {
  BLEAdvertising* pAdv = BLEDevice::getAdvertising();
  pAdv->addServiceUUID(SERVICE_UUID);
  pAdv->setScanResponse(true);
  pAdv->setMinPreferred(0x06);
  BLEDevice::startAdvertising();
  Serial.println("[BLE] Advertising activo");
}
