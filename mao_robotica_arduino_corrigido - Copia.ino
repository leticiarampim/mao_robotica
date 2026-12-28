#include <Servo.h>
#include <string.h>

// SERVOS //
// D8  -> Servo 1
// D9  -> Servo 2
// D10 -> Servo 3
// D11 -> Servo 4
// D12 -> Servo 5

// POTENCIÔMETROS //
// A0 -> Servo 1
// A1 -> Servo 2
// A2 -> Servo 3
// A3 -> Servo 4
// A4 -> Servo 5
// A5 -> Potenciômetro mestre (precisa estar LIGADO: 5V / A5 / GND)

const byte NUM_SERVOS = 5;

const byte PINOS_SERVO[NUM_SERVOS] = { 8, 9, 10, 11, 12 };
Servo servos[NUM_SERVOS];

const byte PINOS_POT[NUM_SERVOS] = { A0, A1, A2, A3, A4 };
const byte PINO_POT_MESTRE = A5;

// LIMITES DOS SERVOS
const int ANGULO_MINIMO = 0;
const int ANGULO_MAXIMO = 180;

// ============================================================
// SENTIDO DE ROTAÇÃO (NÃO INVERTIDO)
// ============================================================
// pot no mínimo  (leitura ~0)    -> 0 graus
// pot no máximo  (leitura ~1023) -> 180 graus
// Igual ao original: map(valor, 0, 1023, 0, ANGULO_MAXIMO).
// Só mudei os extremos de leitura para o pot realmente chegar
// em 0 e 180 (veja LEITURA_MIN / LEITURA_MAX).
// ============================================================

// ============================================================
// SENTIDO DO GESTO (comandos SERVO e ANG vindos da página)
// ============================================================
// true  -> mão aberta = 0 graus, mão fechada = 180 graus
// false -> mão aberta = 180 graus, mão fechada = 0 graus
// Afeta SÓ o modo gesto. Os potenciômetros continuam como antes
// (pot no mínimo = 0, pot no máximo = 180).
// ============================================================

const bool INVERTER_GESTO = true;

// Faixa útil da leitura do pot. Potenciômetros reais quase nunca
// chegam em 0 e 1023 exatos; usar 0..1023 faz o servo parar
// antes do fim (parece "girar pouco").
const int LEITURA_MIN = 10;
const int LEITURA_MAX = 1013;

// ATUALIZAÇÃO DOS POTENCIÔMETROS
const unsigned long INTERVALO_POT = 30;
unsigned long ultimoPot = 0;

// Mudança mínima (em graus) para mandar novo comando ao servo.
// 2 evita tremedeira por ruído (que gasta corrente e derruba a
// alimentação). Nos extremos (0 e 180) qualquer mudança passa.
const int PASSO_MINIMO = 2;

// Pequeno atraso entre servos para suavizar pico de corrente
const byte ATRASO_ENTRE_SERVOS_MS = 3;

int ultimosAngulos[NUM_SERVOS] = { -1, -1, -1, -1, -1 };

enum ModoControle { MODO_GESTO, MODO_POT };
ModoControle modoAtual = MODO_GESTO;

// SERIAL
const byte TAMANHO_BUFFER = 40;
char bufferSerial[TAMANHO_BUFFER];
byte posicaoBuffer = 0;

// ============================================================
// POTENCIÔMETRO MESTRE
// ============================================================
// Se o A5 NÃO estiver ligado (pino flutuando), a leitura vaga e o
// modo mestre liga sozinho, ignorando os 5 potenciômetros.
// Se não usa o mestre, deixe HABILITAR_MESTRE = false.
// ============================================================

const bool HABILITAR_MESTRE = true;

int posicaoInicialA5 = 512;
bool mestreDisponivel = false;   // definido no setup (testa se o A5 está estável)
bool mestreAtivo = false;

const int LIMITE_MESTRE_ENTRA = 140;
const int LIMITE_MESTRE_SAI   = 80;

// precisa ficar acima do limite por alguns ciclos seguidos
const byte CICLOS_PARA_ENTRAR = 3;
byte ciclosAcima = 0;

// FILTRO
const byte NUM_LEITURAS_FILTRO = 4;

// ============================================================
// DEBUG: imprime as leituras brutas dos potenciômetros
// (aparece como "RX POTS,..." no log da página). Ponha false
// quando terminar de testar. Deixe false no uso normal para reduzir tráfego serial.
// ============================================================

const bool DEBUG_POT = false;
const unsigned long INTERVALO_DEBUG = 500;
unsigned long ultimoDebug = 0;


// ============================================================
// SETUP
// ============================================================

void setup() {

  Serial.begin(115200);

  bufferSerial[0] = '\0';
  posicaoBuffer = 0;

  for (byte i = 0; i < NUM_SERVOS; i++) {
    servos[i].attach(PINOS_SERVO[i], 500, 2400);
    servos[i].write(ANGULO_MINIMO);
    ultimosAngulos[i] = ANGULO_MINIMO;
    delay(ATRASO_ENTRE_SERVOS_MS * 10);
  }

  delay(500);

  // Calibrar A5 e verificar se está estável (ligado de verdade)
  long somaA5 = 0;
  int minA5 = 1023;
  int maxA5 = 0;

  for (byte i = 0; i < 30; i++) {
    int v = lerPotFiltrado(PINO_POT_MESTRE);
    somaA5 += v;
    if (v < minA5) minA5 = v;
    if (v > maxA5) maxA5 = v;
    delay(5);
  }

  posicaoInicialA5 = somaA5 / 30;

  mestreDisponivel = HABILITAR_MESTRE && ((maxA5 - minA5) <= 30);

  mestreAtivo = false;
  ciclosAcima = 0;

  Serial.print("A5_INICIAL=");
  Serial.println(posicaoInicialA5);

  if (HABILITAR_MESTRE && !mestreDisponivel) {
    Serial.println("AVISO:A5_INSTAVEL_MESTRE_DESLIGADO");
  }

  Serial.println("ARDUINO_PRONTO");
}


// ============================================================
// LOOP
// ============================================================

void loop() {

  lerSerial();

  if (modoAtual == MODO_POT) {

    unsigned long agora = millis();

    if (agora - ultimoPot >= INTERVALO_POT) {
      ultimoPot = agora;
      atualizarPotenciometros();
    }

    if (DEBUG_POT && (agora - ultimoDebug >= INTERVALO_DEBUG)) {
      ultimoDebug = agora;
      imprimirDebug();
    }
  }
}


// ============================================================
// SERIAL
// ============================================================

void lerSerial() {

  while (Serial.available() > 0) {

    char c = Serial.read();

    if (c == '\n') {
      bufferSerial[posicaoBuffer] = '\0';
      if (posicaoBuffer > 0) {
        processarComando(bufferSerial);
      }
      posicaoBuffer = 0;
      continue;
    }

    if (c == '\r') {
      continue;
    }

    if (posicaoBuffer < TAMANHO_BUFFER - 1) {
      bufferSerial[posicaoBuffer] = c;
      posicaoBuffer++;
    }
    else {
      posicaoBuffer = 0;
      while (Serial.available() > 0 && Serial.read() != '\n') {
        // descarta o resto da linha
      }
    }
  }
}


// ============================================================
// COMANDOS
// ============================================================

void processarComando(char *comando) {

  if (strcmp(comando, "GESTO") == 0) {
    modoAtual = MODO_GESTO;
    mestreAtivo = false;
    ciclosAcima = 0;
    Serial.println("OK:GESTO");
    return;
  }

  if (strcmp(comando, "POT") == 0) {
    modoAtual = MODO_POT;
    mestreAtivo = false;
    ciclosAcima = 0;
    ultimoPot = 0;
    Serial.println("OK:POT");
    return;
  }

  if (strncmp(comando, "SERVO,", 6) == 0) {
    processarServos(comando + 6);
    return;
  }

  if (strncmp(comando, "ANG,", 4) == 0) {
    processarAngulos(comando + 4);
    return;
  }

  Serial.print("ERRO:COMANDO:");
  Serial.println(comando);
}


void processarServos(char *dados) {

  int estados[NUM_SERVOS];
  byte quantidade = 0;

  char *token = strtok(dados, ",");

  while (token != NULL && quantidade < NUM_SERVOS) {

    if (strcmp(token, "0") == 0) {
      estados[quantidade] = 0;
    }
    else if (strcmp(token, "1") == 0) {
      estados[quantidade] = 1;
    }
    else {
      Serial.print("ERRO:SERVO_VALOR:");
      Serial.println(token);
      return;
    }

    quantidade++;
    token = strtok(NULL, ",");
  }

  if (quantidade != NUM_SERVOS || token != NULL) {
    Serial.println("ERRO:SERVO_QUANTIDADE");
    return;
  }

  for (byte i = 0; i < NUM_SERVOS; i++) {
    int angulo = (estados[i] == 1) ? ANGULO_MAXIMO : ANGULO_MINIMO;
    if (INVERTER_GESTO) {
      angulo = ANGULO_MINIMO + ANGULO_MAXIMO - angulo;
    }
    if (angulo != ultimosAngulos[i]) {
      moverServo(i, angulo);
    }
  }

  Serial.print("OK:SERVO,");
  for (byte i = 0; i < NUM_SERVOS; i++) {
    if (i > 0) Serial.print(",");
    Serial.print(estados[i]);
  }
  Serial.println();
}


void processarAngulos(char *dados) {

  int angulos[NUM_SERVOS];
  byte quantidade = 0;

  char *token = strtok(dados, ",");

  while (token != NULL && quantidade < NUM_SERVOS) {

    int valor = atoi(token);

    if (valor < ANGULO_MINIMO || valor > ANGULO_MAXIMO) {
      Serial.print("ERRO:ANGULO:");
      Serial.println(valor);
      return;
    }

    angulos[quantidade] = valor;
    quantidade++;
    token = strtok(NULL, ",");
  }

  if (quantidade != NUM_SERVOS || token != NULL) {
    Serial.println("ERRO:ANGULO_QUANTIDADE");
    return;
  }

  for (byte i = 0; i < NUM_SERVOS; i++) {
    int alvo = angulos[i];
    if (INVERTER_GESTO) {
      alvo = ANGULO_MINIMO + ANGULO_MAXIMO - alvo;
    }
    if (alvo != ultimosAngulos[i]) {
      moverServo(i, alvo);
    }
  }

  Serial.print("OK:ANG,");
  for (byte i = 0; i < NUM_SERVOS; i++) {
    if (i > 0) Serial.print(",");
    Serial.print(angulos[i]);
  }
  Serial.println();
}


// ============================================================
// FUNÇÕES AUXILIARES
// ============================================================

// Escreve no servo, guarda o ângulo e espera um pouquinho
// para os 5 servos não arrancarem exatamente juntos.
void moverServo(byte i, int angulo) {
  servos[i].write(angulo);
  ultimosAngulos[i] = angulo;
  delay(ATRASO_ENTRE_SERVOS_MS);
}


// Leitura filtrada. A primeira leitura depois de trocar de pino
// no ADC costuma vir contaminada pelo pino anterior, por isso
// é descartada.
int lerPotFiltrado(byte pino) {

  analogRead(pino);          // descarta
  delayMicroseconds(100);

  long soma = 0;

  for (byte i = 0; i < NUM_LEITURAS_FILTRO; i++) {
    soma += analogRead(pino);
  }

  return soma / NUM_LEITURAS_FILTRO;
}


// Converte leitura -> ângulo (sentido original: pot sobe, ângulo sobe)
int leituraParaAngulo(int valor) {

  int angulo = map(
    valor,
    LEITURA_MIN,
    LEITURA_MAX,
    ANGULO_MINIMO,
    ANGULO_MAXIMO
  );

  return constrain(angulo, ANGULO_MINIMO, ANGULO_MAXIMO);
}


// Decide se vale a pena mandar o novo ângulo
bool deveAtualizar(byte i, int angulo) {

  int diferenca = abs(angulo - ultimosAngulos[i]);

  if (diferenca == 0) return false;
  if (diferenca >= PASSO_MINIMO) return true;

  // Mudança pequena só passa se chegou num extremo
  return (angulo == ANGULO_MINIMO || angulo == ANGULO_MAXIMO);
}


void imprimirDebug() {

  Serial.print("POTS");

  for (byte i = 0; i < NUM_SERVOS; i++) {
    Serial.print(",");
    Serial.print(lerPotFiltrado(PINOS_POT[i]));
  }

  Serial.print(",A5=");
  Serial.print(lerPotFiltrado(PINO_POT_MESTRE));
  Serial.print(",MESTRE=");
  Serial.println(mestreAtivo ? 1 : 0);
}


// ============================================================
// ATUALIZAR POTENCIÔMETROS
// ============================================================

void atualizarPotenciometros() {

  // ----------------------------------------------------------
  // Mestre (só se o A5 estiver ligado e estável)
  // ----------------------------------------------------------

  if (mestreDisponivel) {

    int valorA5 = lerPotFiltrado(PINO_POT_MESTRE);
    int distanciaA5 = abs(valorA5 - posicaoInicialA5);

    if (!mestreAtivo) {

      if (distanciaA5 > LIMITE_MESTRE_ENTRA) {
        ciclosAcima++;
        if (ciclosAcima >= CICLOS_PARA_ENTRAR) {
          mestreAtivo = true;
          ciclosAcima = 0;
        }
      }
      else {
        ciclosAcima = 0;
      }
    }
    else if (distanciaA5 < LIMITE_MESTRE_SAI) {
      mestreAtivo = false;
    }

    if (mestreAtivo) {

      int anguloMestre = leituraParaAngulo(valorA5);

      for (byte i = 0; i < NUM_SERVOS; i++) {
        if (deveAtualizar(i, anguloMestre)) {
          moverServo(i, anguloMestre);
        }
      }

      return;
    }
  }

  // ----------------------------------------------------------
  // Modo individual
  // ----------------------------------------------------------

  for (byte i = 0; i < NUM_SERVOS; i++) {

    int valor = lerPotFiltrado(PINOS_POT[i]);
    int angulo = leituraParaAngulo(valor);

    if (deveAtualizar(i, angulo)) {
      moverServo(i, angulo);
    }
  }
}
