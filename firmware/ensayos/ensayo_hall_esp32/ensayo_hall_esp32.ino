// =============================================================================
// ENSAYO HALL ESP32 - prueba del sensor Hall SS49E conectado al ESP32
// J2 - Pressure Sensitive Stylus | Taller de Proyecto II - UNLP
//
// Sirve para verificar que el Hall esta bien conectado y para ver cuanto cambia
// la tension al acercar el iman, antes de usar lapiz_orientacion o lapiz_wifi.
// Lee el Hall con el mismo filtro y los mismos umbrales de contacto que esos dos
// firmwares, asi que lo que se ve aca es lo que va a hacer el lapiz.
// (La version para el Arduino Uno es ensayos/ensayo_hall, con el sensor en A0.)
//
// Conexion (SS49E con la cara plana de frente, patas abajo):
//   1 VCC -> 3V3     2 GND -> GND     3 OUT -> GPIO 34
//
// Uso: cargar (placa ESP32 Dev Module), abrir el Monitor Serie o el Serial
// Plotter a 115200 y dejar el iman LEJOS los primeros 2 s (mide la base).
//   - Al arrancar dice si el sensor parece bien conectado.
//   - Despues manda 20 lineas por segundo:
//       mV:1652 delta:+2 max:160 on:20 off:12 toca:0 presion:1
//     mV     tension de salida filtrada (sin iman ~1650 mV, la mitad de 3,3 V)
//     delta  diferencia con la base: crece al acercar el iman (con un polo sube,
//            con el otro baja; para el contacto se usa el valor absoluto)
//     max    mayor |delta| desde el arranque (o desde la tecla r)
//     on/off umbrales del contacto en lapiz_orientacion y lapiz_wifi
//     toca   1 si con esos umbrales el lapiz estaria tocando
//     presion 0..100 % como en el firmware final (base = punta suelta al arrancar)
//   Teclas (en el Monitor Serie, Enter): b = volver a medir la base (iman lejos),
//   r = reiniciar el maximo.
// =============================================================================
#include <Arduino.h>

#define HALL_PIN           34       // ADC1: el mismo pin que lapiz_orientacion y lapiz_wifi
#define HALL_ALFA          0.30f    // filtro EMA (igual que el firmware final)
#define HALL_PICO_MV       300.0f   // descarte de picos sueltos
#define HALL_PICO_CICLOS   2
#define HALL_ON_MV         20.0f    // |delta| para empezar a tocar (~12 % de presion)
#define HALL_OFF_MV        12.0f    // |delta| para dejar de tocar (~7 %)
#define PRESION_100_MV     165.0f   // |delta| con la punta apretada a fondo (100 %)
#define HALL_BASE_MUESTRAS 100
#define PERIODO_MS         10       // lectura a 100 Hz, como el firmware final
#define INFORME_MS         50       // una linea cada 50 ms (20 por segundo)

static float hallFilt = 0, hallValido = 0, hallBase = 0, maxDelta = 0;
static uint8_t hallPicos = 0;
static bool hallInit = false, toca = false;

float hallLeer() {
    float mv = (float)analogReadMilliVolts(HALL_PIN);
    if (!hallInit) { hallValido = hallFilt = mv; hallPicos = 0; hallInit = true; }
    if (fabsf(mv - hallValido) > HALL_PICO_MV) {
        if (++hallPicos >= HALL_PICO_CICLOS) { hallValido = mv; hallPicos = 0; }
    } else { hallValido = mv; hallPicos = 0; }
    hallFilt = HALL_ALFA * hallValido + (1.0f - HALL_ALFA) * hallFilt;
    return hallFilt;
}

// mide la base con el iman lejos y dice si la conexion parece correcta
void medirBase() {
    Serial.println("# Midiendo la base: dejar el iman LEJOS del sensor...");
    delay(500);
    double s = 0;
    float mn = 1e9, mx = -1e9;
    for (int k = 0; k < HALL_BASE_MUESTRAS; k++) {
        float mv = analogReadMilliVolts(HALL_PIN);
        s += mv; mn = min(mn, mv); mx = max(mx, mv);
        delay(10);
    }
    hallBase = s / HALL_BASE_MUESTRAS;
    hallInit = false; toca = false; maxDelta = 0;

    Serial.printf("# Base: %.0f mV (ruido pico a pico %.0f mV)\n", hallBase, mx - mn);
    if (hallBase < 300)
        Serial.println("# MAL: la salida esta cerca de 0 V. Revisar OUT -> GPIO 34 y que VCC llegue a 3V3.");
    else if (hallBase > 3000)
        Serial.println("# MAL: la salida esta cerca de 3,3 V. Revisar que VCC y OUT no esten invertidos.");
    else if (hallBase < 1200 || hallBase > 2100)
        Serial.println("# Dudoso: sin iman deberia dar ~1650 mV. Iman demasiado cerca o alimentacion distinta de 3,3 V?");
    else
        Serial.println("# OK: la base es la esperada (~1650 mV). Acercar el iman: delta tiene que cambiar.");
    if (mx - mn > 60)
        Serial.println("# Aviso: mucho ruido. Revisar cables flojos o el GND.");
}

void setup() {
    Serial.begin(115200);
    delay(300);
    analogSetPinAttenuation(HALL_PIN, ADC_11db);   // rango 0 - 3,1 V aprox.
    Serial.println();
    Serial.println("# Ensayo Hall SS49E en GPIO 34. Teclas: b = medir base, r = reiniciar maximo");
    medirBase();
}

void loop() {
    static uint32_t tLectura = millis(), tInforme = millis();

    if (Serial.available()) {
        char c = Serial.read();
        if (c == 'b' || c == 'B') medirBase();
        if (c == 'r' || c == 'R') maxDelta = 0;
    }

    if (millis() - tLectura < PERIODO_MS) return;
    tLectura += PERIODO_MS;

    float mv = hallLeer();
    float delta = mv - hallBase;
    float d = fabsf(delta);
    if (d > maxDelta) maxDelta = d;
    if (!toca && d > HALL_ON_MV) toca = true;
    else if (toca && d < HALL_OFF_MV) toca = false;

    if (millis() - tInforme >= INFORME_MS) {
        tInforme += INFORME_MS;
        Serial.printf("mV:%.0f delta:%+.0f max:%.0f on:%.0f off:%.0f toca:%d presion:%.0f\n",
                      mv, delta, maxDelta, HALL_ON_MV, HALL_OFF_MV, toca ? 1 : 0,
                      constrain(d / PRESION_100_MV * 100.0f, 0.0f, 100.0f));
    }
}
