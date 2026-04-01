#include "FastIMU.h"
#include <Wire.h>
#include <math.h>
#define PERFORM_CALIBRATION

MPU6050 IMU; //Trocar para o nome do seu sensor, verificar se a biblioteca suporta o sensor 

calData calib = { 0 }; //Variável para armazenar os dados de calibração
AccelData accelData;    
GyroData gyroData;

// Constantes para conversão e filtragem
const float GYRO_DEADZONE_DPS = 0.15;

// Variáveis para integração
float angleX = 0.0;
float angleY = 0.0;
float angleZ = 0.0;

unsigned long lastMicros = 0;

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

  lastMicros = micros();

  Serial.println("gx\tgy\tgz\tdAngX\tdAngY\tdAngZ\tangX\tangY\tangZ");
}

void loop() {
  // Delta de tempo para integracao numerica
  unsigned long nowMicros = micros();
  float dt = (nowMicros - lastMicros) * 1e-6;
  lastMicros = nowMicros;

  // Ignora intervalos invalidos (ex.: overflow ou atraso grande)
  if (dt <= 0.0 || dt > 0.1) {
    return;
  }

  // Atualiza os dados do sensor
  IMU.update();

  // Lê os dados de velocidade ângular
  IMU.getGyro(&gyroData);

  // Copia os dados de velocidade angular para variáveis locais
  float gx = gyroData.gyroX;
  float gy = gyroData.gyroY;
  float gz = gyroData.gyroZ;

  // Deadzone para reduzir drift quando o sensor esta parado
  if (fabs(gx) < GYRO_DEADZONE_DPS) gx = 0.0;
  if (fabs(gy) < GYRO_DEADZONE_DPS) gy = 0.0;
  if (fabs(gz) < GYRO_DEADZONE_DPS) gz = 0.0;

  // Integracao de Euler: dAng = w * dt, deslocamento no dt
  angleX += gx * dt;
  angleY += gy * dt;
  angleZ += gz * dt;

  // Imprime os dados no formato tabulado
  Serial.print(gx, 4);
  Serial.print("\t");

  Serial.print(gy, 4);
  Serial.print("\t");

  Serial.print(gz, 4);
  Serial.print("\t");

  Serial.print(angleX, 4);
  Serial.print("\t");

  Serial.print(angleY, 4);
  Serial.print("\t");

  Serial.print(angleZ, 4);
  Serial.print("\t");

  Serial.println();
}
