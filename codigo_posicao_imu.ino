#include "FastIMU.h"
#include <Wire.h>
#include <math.h>
#define PERFORM_CALIBRATION

MPU6050 IMU; //Trocar para o nome do seu sensor, verificar se a biblioteca suporta o sensor 

calData calib = { 0 }; //Variável para armazenar os dados de calibração
AccelData accelData;    
GyroData gyroData;

// Constantes para conversão e filtragem
const float G_TO_MS2 = 9.80665;
const float GRAVITY_MS2 = 9.80665;
const float ACCEL_DEADZONE_MS2 = 0.08;

// Variáveis para integração
float velX = 0.0;
float velY = 0.0;
float velZ = 0.0;

float posX = 0.0;
float posY = 0.0;
float posZ = 0.0;

unsigned long lastMicros = 0; // Unsigned long serve para armazenar valores inteiros e positivos, no caso o tempo

void setup() {
  Wire.begin(); // Inicializa comunicação I2C
  Wire.setClock(400000); //400khz clock
  Serial.begin(115200); // Inicializa comunicação serial entre o microcontrolador e o computador
  
  // Aguarda a conexão serial
  while (!Serial) {
    ;
  }

  int err = IMU.init(calib, IMU_ADDRESS);

  // Inicializa o sensor IMU  
  if (err != 0) {
    Serial.print("Error initializing IMU: ");
    Serial.println(err);
    while (true) {
      ;
    }
  }
  
  // Realiza a calibração do sensor
  #ifdef PERFORM_CALIBRATION
    Serial.println("Iniciando calibração");
    delay(5000);

    Serial.println("Mantenha o sensor parado.");
    delay(5000);

    IMU.calibrateAccelGyro(&calib);
    Serial.println("Calibração concluida!");

    delay(5000);
    IMU.init(calib, IMU_ADDRESS);
  #endif

  // Armazena o tempo inicial para cálculo do delta time
  lastMicros = micros();

  Serial.println("ax\tay\taz\tvx\tvy\tvz\tpx\tpy\tpz");
}

void loop() {
  // Calcula o delta time (dt) em segundos
  unsigned long nowMicros = micros();
  float dt = (nowMicros - lastMicros) * 1e-6;
  lastMicros = nowMicros;

  // Verifica se o delta time é válido (entre 0 e 100 ms)
  if (dt <= 0.0 || dt > 0.1) {
    return;
  }

  // Atualiza os dados do sensor
  IMU.update();

  // Lê os dados de aceleração
  IMU.getAccel(&accelData);

  // Converte os dados de aceleração para m/s² e aplica a correção de gravidade no eixo Z
  float ax = accelData.accelX * G_TO_MS2;
  float ay = accelData.accelY * G_TO_MS2;
  float az = (accelData.accelZ * G_TO_MS2) - GRAVITY_MS2;

  // Aplica filtragem de valores pequenos para reduzir o ruído
  if (fabs(ax) < ACCEL_DEADZONE_MS2) ax = 0.0;
  if (fabs(ay) < ACCEL_DEADZONE_MS2) ay = 0.0;
  if (fabs(az) < ACCEL_DEADZONE_MS2) az = 0.0;

  // Integração para obter velocidade e posição
  velX += ax * dt;
  velY += ay * dt;
  velZ += az * dt;

  // Integração para obter posição
  posX += velX * dt;
  posY += velY * dt;
  posZ += velZ * dt;

  // Imprime os dados no formato tabulado
  Serial.print(ax, 4);
  Serial.print("\t");

  Serial.print(ay, 4);
  Serial.print("\t");

  Serial.print(az, 4);
  Serial.print("\t");

  Serial.print(velX, 4);
  Serial.print("\t");

  Serial.print(velY, 4);
  Serial.print("\t");

  Serial.print(velZ, 4);
  Serial.print("\t");

  Serial.print(posX, 4);
  Serial.print("\t");

  Serial.print(posY, 4);
  Serial.print("\t");

  Serial.print(posZ, 4);
  Serial.print("\t");

  Serial.println();
}
