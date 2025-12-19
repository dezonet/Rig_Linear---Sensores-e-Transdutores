#include <BMI160Gen.h>
#include <Wire.h>
#include <I2Cdev.h>
#include <MPU6050.h>
#include <VL53L0X.h>

// --- CONFIGURAÇÃO DE ALVO E CALIBRAÇÃO ---
int progDist = 140; // Distância alvo final a partir do anteparo (mm)
#define DIST_ZEROING 18 // Distância limite para "zerar" (mm)
#define OFFSET_CORRECAO_MM 33 // Offset de calibração do VL53L0X (mm)
#define MARGEM_PARADA_MM 2.0 // Margem de erro/histerese sugerida para o Encoder (mm)

// --- ESTADOS DA MÁQUINA DE MOVIMENTO ---
enum State {
    STATE_HOMING,
    STATE_MOVING_TO_TARGET,
    STATE_TARGET_REACHED, 
    STATE_FINALIZED       
};

State currentState = STATE_HOMING;

// --- DEFINIÇÕES DE HARDWARE ---
VL53L0X sensor;
MPU6050 mpu(0x69);
const int i2c_addr_bmi = 0x68;

// Motor A (H-Bridge L298N)
int motor1Pin1 = 16;
int motor1Pin2 = 17;
int enable1Pin = 4;

// Configuração PWM
const int freqMotor = 30000;
const int pwmChannel = 0;
const int resolution = 8;
int dutyCycle = 165; // Velocidade do motor (0 a 255)

// --- VARIÁVEIS DE SENSORES E LOG ---
// IMUs
int16_t ax_mpu, ay_mpu, az_mpu;
int ax_bmi, ay_bmi, az_bmi;

// Encoder Hall (AS5040)
int encoder = 34;
double rawEncoder = 0;
double distancemmEncoder = 0; // Deslocamento acumulado (distHall)
double analog0 = 0;
double analog1 = 0;
unsigned long currentTime = 0;
unsigned long readInterval = 5000;
bool readEnc = true;

// (NÃO TIRAR, NÃO COMENTAR, NÃO PERGUNTE)
double rawZeroingOffset = 0.0; 

// Aquisição de Dados (Log a 100 Hz)
int freq = 100; // Hz
int TAcq = 1000000/freq;
unsigned long timeStart = 0;
bool header = true;


// -------------------------------------------------------------------
// FUNÇÕES DE SETUP
// -------------------------------------------------------------------

void setupEncoder(){
    pinMode(encoder, INPUT);
}

void setupVL53() {
    if (!sensor.init()) {
        Serial.println("VL53L0X init failed");
        while(1){ delay(1000); }
    }
    sensor.setTimeout(500);
    sensor.startContinuous();
}


void setupBMI(){
    if (!BMI160.begin(BMI160GenClass::I2C_MODE, i2c_addr_bmi)) {
        Serial.println("BMI160 initialization failed!");
        while (1);
    }
}

void setupMPU(){
    mpu.initialize();
    if(mpu.testConnection() == false){
        Serial.println("MPU6050 connection failed");
        while(1);
    }
}

void setupMotor(){
    pinMode(motor1Pin1, OUTPUT);
    pinMode(motor1Pin2, OUTPUT);
    pinMode(enable1Pin, OUTPUT);
    ledcAttachChannel(enable1Pin, freqMotor, resolution, pwmChannel);
}


// -------------------------------------------------------------------
// FUNÇÕES DE LEITURA
// -------------------------------------------------------------------

void readMPUaccel(){mpu.getAcceleration(&ax_mpu, &ay_mpu, &az_mpu);}
void readBMIaccel(){ BMI160.readAccelerometer(ax_bmi, ay_bmi, az_bmi); }

void readEncoderDistance(){

    if (readEnc){
      for (int i = 1; i <= 100; ++i) {
        analog0 = analogRead(encoder) + analog0;
      }
      analog0 = analog0/100;
      readEnc = false;
    }

    if(micros() - currentTime >= readInterval){
        
        for (int i = 1; i <= 100; ++i) {
          analog1 = analogRead(encoder) + analog1;
        }
        analog1 = analog1/100;
        currentTime = micros();
        distancemmEncoder = distancemmEncoder + abs(analog0 - analog1)*0.0117;
        rawEncoder = analog1;
        readEnc = true; 
    }  
}

void stopVL53() {
    sensor.stopContinuous();
}


// -------------------------------------------------------------------
// FUNÇÕES DO MOTOR
// -------------------------------------------------------------------

void motorStop(){
    digitalWrite(motor1Pin1, LOW);
    digitalWrite(motor1Pin2, LOW);
}

void motorLeft() {
    // Afasta do anteparo
    digitalWrite(motor1Pin1, HIGH);
    digitalWrite(motor1Pin2, LOW);
    ledcWrite(enable1Pin, dutyCycle);
}

void motorRight() {
    // Aproxima do anteparo
    digitalWrite(motor1Pin1, LOW);
    digitalWrite(motor1Pin2, HIGH);
    ledcWrite(enable1Pin, dutyCycle);
}


// -------------------------------------------------------------------
// FUNÇÕES DE IMPRESSÃO
// -------------------------------------------------------------------

void printVL53(int16_t corrected_dist){
    Serial.print(corrected_dist);
    Serial.print(";");
}

void printEncoder(){
    Serial.print(rawEncoder); Serial.print(";");
    Serial.print(distancemmEncoder); Serial.print(";");
}

void printMPU(){
    Serial.print(ax_mpu); Serial.print(";");
    Serial.print(ay_mpu); Serial.print(";");
    Serial.print(az_mpu); Serial.print(";");
}

void printBMI(){
    Serial.print(ax_bmi); Serial.print(";");
    Serial.print(ay_bmi); Serial.print(";");
    Serial.print(az_bmi); Serial.print(";");
}


// -------------------------------------------------------------------
// SETUP E LOOP PRINCIPAL
// -------------------------------------------------------------------

void setup() {

    delay(5000); //Retirar depois e substituir por um botão físico ou algo do tipo, só está aqui pra dar tempo de capturar os dados

    Serial.begin(115200);

    while (! Serial) {
        delay(1);
    }

    #if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
        Wire.begin();
        Wire.setClock(400000);
    #endif

    setupEncoder();
    setupVL53();
    setupBMI();
    setupMPU();
    setupMotor();

}


void loop() {

    // Distância que o Encoder deve registrar devido a diferência entre endStop e anteparo, exemplo: 98mm (progDist) - 18mm (DIST_ZEROING) = 80mm
    const double required_travel_distance = progDist - DIST_ZEROING; 
    
    int16_t dist_corrigida_mm = 0; 

    // 2. Máquina de Estados (Lógica de Movimento)
    switch (currentState) {

        case STATE_HOMING: { 
            // Leitura VL53L0X
            uint16_t distance_bruta_mm = sensor.readRangeContinuousMillimeters();
            dist_corrigida_mm = distance_bruta_mm - OFFSET_CORRECAO_MM;
            if (dist_corrigida_mm < 0) { dist_corrigida_mm = 0; }
            
            // CONTROLADO PELO VL53L0X (APROXIMAÇÃO)
            if (dist_corrigida_mm > 0 && dist_corrigida_mm <= DIST_ZEROING) {

                motorStop();
                readEncoderDistance(); 
                distancemmEncoder = 0.0; // Garante que distHall comece em 0
                timeStart = micros(); // Garante que o timer de 100Hz comece imediatamente
                Serial.println("Zeroing completo (VL53L0X). Movendo para alvo (Controlado pelo Encoder)."); //Facilita o tratamento
                currentState = STATE_MOVING_TO_TARGET;
                header = true;
            } else {
                motorRight();
            }
            break;
        } 

        case STATE_MOVING_TO_TARGET: // Controlado pelo encoder (alta freq.)    

            // Condição de movimento: O deslocamento acumulado ainda não atingiu o alvo
            if (distancemmEncoder < required_travel_distance) {
                motorLeft();
            } else {
                motorStop();

                // Leitura final síncrona dos sensores IMU/Encoder no momento da parada
                readEncoderDistance();
                readMPUaccel();
                readBMIaccel();

                Serial.println("Alvo de deslocamento atingido. Iniciando histerese de parada.");

                currentState = STATE_TARGET_REACHED;
            }
            break;

        case STATE_TARGET_REACHED: { 
            // ESTADO DE HISTERESE (Zona Morta)
            motorStop();
            
            // 1. Forçar Leitura VL53L0X (Para o LOG FINAL - Resolve o problema 3)
            uint16_t dist_final_bruta = sensor.readRangeContinuousMillimeters();
            int16_t dist_final_corrigida = dist_final_bruta - OFFSET_CORRECAO_MM;
            if (dist_final_corrigida < 0) { dist_final_corrigida = 0; }
            
            // 2. Checagem de Histerese (Se recuar demais, aciona motor por um ciclo)
            if (distancemmEncoder < (required_travel_distance - MARGEM_PARADA_MM)) {
                motorLeft();
                Serial.println("Alerta: Encoder recuou muito. Pequeno toque para frente.");
            } else {

                // --- LOG FINAL E DESLIGAMENTO ---
                Serial.println("Motor estabilizado. Gerando log final e desligando VL53L0X.");

                // Impressão da Linha Final do Log
                Serial.print(millis()); Serial.print(";");
                readMPUaccel(); 
                readBMIaccel();
                printMPU();
                printBMI();
                printEncoder();
                printVL53(dist_final_corrigida); // Este é o valor final correto do VL53L0X
                Serial.println(" ");

                stopVL53(); 

                currentState = STATE_FINALIZED; 
            }
            break;
        } 

        case STATE_FINALIZED:
            motorStop();
            break;
    }

    // 3. Aquisição de Dados (Síncrona a 100Hz)
    if (currentState == STATE_MOVING_TO_TARGET) {

        // TEMPORIZADOR DE 10ms (100 Hz)
        if (micros() - timeStart >= TAcq) {
            timeStart = micros();

            // --- LEITURA SÍNCRONA DE 100 Hz (Encoder e IMUs) ---
            readEncoderDistance();
            readMPUaccel();
            readBMIaccel();

            // --- LOG ---
            if (header) {
                Serial.println("t;ax_mpu;ay_mpu;az_mpu;ax_bmi;ay_bmi;az_bmi;rawHall;distHall;distVL53");
                header = false;
            }

            Serial.print(millis()); Serial.print(";");
            printMPU();
            printBMI();
            printEncoder();
            
            // Imprime 0 na coluna do VL53L0X
            printVL53(0); 
            Serial.println(" ");
        }
    }
}