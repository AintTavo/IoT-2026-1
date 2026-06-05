// Libterias principales para el funcionamiento
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <esp32-hal-ledc.h>
#include <Arduino.h>
#include <math.h>

// --------------------------- Variables y constantes ---------------------------------------------

// Constante para trabajo maximo del PWM
#define MAX_DUTY      8181
#define MIN_DUTY      0

#define MIN_OUTPUT    -200
#define MAX_OUTPUT    200

// Facilidad de entendimiento hacia que lado esta dando el giro
#define CLOCKWISE     0
#define NO_CLOCKWISE  1

// Facilidad de entendimiento de los modos
#define POS           0
#define RPS           1

// Pines para el cotnrol del motor
const u_int8_t ena_pin = 2;  // Para señal de PWM para el motor A
const u_int8_t in1_pin = 0;  // Pin de control 1
const u_int8_t in2_pin = 4;  // Pin de control 2

// Pines para la adquisicion de valores del encoder
const u_int8_t encoder_a = 19;
const u_int8_t encoder_b = 18;

// Constantes para uso de ledc
const int ledc_res =      13;
const int ledc_channel =  0;
const int ledc_freq =     4000;

// Variables para manejo de interrupciones
volatile int lastState =        0;
volatile long int position =    0;
volatile u_int32_t contPulse =  0;

// Variables para el control del motor
volatile int vMode =       0;
volatile float vKp =       0;
volatile float vDesired =  0;

// Configuración para red
const char* ssid =      "iPhone";
const char* password =  "1234567890";

// Configuración para MQTT
const char* mqtt_server =   "172.20.10.3";
const int mqtt_port =       1883;
const char* mqtt_top_sub =  "test/esp/nextValues";
const char* mqtt_top_pub =  "test/esp/actualValues";

// Configuración de PubSubClient
WiFiClient espClient;
PubSubClient client(espClient);

// Configuración para manejo de archivos JSON
JsonDocument docInput;
JsonDocument docOutput;



// ------------------------------------ Funciones IRAM --------------------------------------------

// Equivalente a digitarRead(), pero seguro de ocupar en funciones IRAM
inline bool IRAM_ATTR pin_getLevel(uint8_t pin){
  return (REG_READ(GPIO_IN_REG) >> pin) & 1;
}

// Interupcción asociadada al encoder A
void IRAM_ATTR encA_isrHandler(){
  bool state_A = pin_getLevel(encoder_a);
  bool state_B = pin_getLevel(encoder_b);

  if (state_A == state_B){
    lastState = NO_CLOCKWISE;
    position --;
  }
  else{
    lastState = CLOCKWISE;
    position++;
  }

  contPulse++;
  return;
}

// Interrupcción asociada al encoder B
void IRAM_ATTR encB_isrHandler(){
  bool state_A = pin_getLevel(encoder_a);
  bool state_B = pin_getLevel(encoder_b);

  if(state_A == state_B){
    lastState = CLOCKWISE;
    position++;
  }
  else{
    lastState = NO_CLOCKWISE;
    position--;
  }

  contPulse++;
  return;
}



// -------------------------------------- Prototipos para Tareas ----------------------------------

void vTask_motorSystem(void *pvParameters);
void vTask_mqttComunication(void *pvParameters);

// -------------------------------------- Prototipo de funciones ----------------------------------

void setup_Wifi();
void setup_MQTT();
void reconnect();
void callback(char* topic, byte* payload, unsigned int length);


// ------------------------------------------- Configuración --------------------------------------

void setup() {

  // Inicializacion del serial
  Serial.begin(115200);
  delay(10);
  Serial.println("Inicialización");
  Serial.println("\tSerial configuradado en 115200 correctamente");

  // Inicialización de los pines
  pinMode(in1_pin, OUTPUT);
  pinMode(in2_pin, OUTPUT);
  pinMode(encoder_a, INPUT);
  pinMode(encoder_b, INPUT);
  Serial.println("\tPines configurados correctamente");

  // Asociación de pines a interrupciones
  attachInterrupt(
    encoder_a,
    encA_isrHandler,
    RISING
  );

  attachInterrupt(
    encoder_b,
    encB_isrHandler,
    RISING
  );
  Serial.println("\tInterrupciones configuradas correctamente");

  // Asociación de pin a canal de PWM por ledc
  ledcAttach(ena_pin, ledc_freq, ledc_res);
  Serial.println("\tPin PWM configurado correctamente");

  // Configuracion inalambrica
  setup_WiFi();
  delay(10);

  // Connexion con el broker
  setup_MQTT();

  // Tareas asociadas a un nucleo especifico
  // Tarea principal
  xTaskCreatePinnedToCore(
    vTask_motorSystem,
    "motorSystem",
    4096,
    NULL,
    1,
    NULL,
    1
  );
  Serial.println("\tTarea del motor creada correctamente");

  // Tarea comunicacion
  xTaskCreatePinnedToCore(
    vTask_mqttComunication,
    "MQTT Comunication",
    4096,
    NULL,
    1,
    NULL,
    0
  );
  Serial.println("\tTarea de comunicacion creada correctamente");
  delay(10);
}



// ---------------------------------------- Tareas principales del sistema ------------------------

void loop() {
  // Mata la tarea de loop
  vTaskDelay(portMAX_DELAY);
}


void vTask_motorSystem(void *pvParameters){
  // Variables recibidas dentro de proceso motor
  int mode = 0;
  float kp = 0;
  float desired = 0;

  // Variables para calculo de revoluciones
  uint32_t lastTime = 0;
  uint32_t currentTime = 0;
  uint32_t tmpPulse = 0;
  float rps = 0;

  // Variables de salida
  float output = 0;
  int duty = 0;
  int lastDuty = 0;
  
  // Variables extra para control proporcional
  float error = 0;  
  int currentDuty = 0;
  
  // Varaible para maquina de estados para comunicacion a MQTT
  uint32_t lastComTime = 0;

  for(;;){
    currentTime = millis();
    // Obtencion de revoluciones hechas desde el segundo anterior
    if(currentTime - lastTime >= 50){
      lastTime = currentTime;
      uint32_t pulsePerSec = (contPulse - tmpPulse) * 20;
      tmpPulse = contPulse;
      rps = pulsePerSec / 45.0;
    }

    // Actualización en caso de tener un cambio en sus variables
    if (mode != vMode)
      mode = vMode;
    if (kp != vKp)
      kp = vKp;
    if (desired != vDesired)
      desired = vDesired;

    switch(mode){
      // <<<<< Modo POS >>>>>
      case 0 :
        // Control proporcional
        error = desired - (float)position;
        output = kp * error;

        // Ajuste de pines de giro
        if(output > 0){
          digitalWrite(in1_pin, HIGH);
          digitalWrite(in2_pin, LOW);
          duty = output;
        }
        else if (output < 0){
          digitalWrite(in1_pin, LOW);
          digitalWrite(in2_pin, HIGH);
          duty = - output;
        }
        else{
          digitalWrite(in1_pin, LOW);
          digitalWrite(in2_pin, LOW);
          duty = 0;
        }

        // Ajuste de pontencia del motor
        duty = ( duty > MAX_DUTY) ? MAX_DUTY : ( ( duty < MIN_DUTY ) ? MIN_DUTY : duty );
        ledcWrite(ena_pin, duty);

        break;
      // <<<<< Modo RPS >>>>>
      case 1:
        // Giro continuo hacia un solo lado
        digitalWrite(in1_pin, HIGH);
        digitalWrite(in2_pin, LOW);

        // Control proporcional de velocidad
        error = (float)(desired - rps);
        output = kp * error;
        output = ( output >= MAX_OUTPUT ) ? MAX_OUTPUT : ( (output <= MIN_OUTPUT) ? MIN_OUTPUT : output );

        // Ajuste a potencia del motor
        duty = lastDuty + output;
        duty = ( duty >= MAX_DUTY ) ? MAX_DUTY : ( ( duty <= MIN_DUTY ) ? MIN_DUTY : duty );

        Serial.printf("Error : %f\tOutput : %f\tDuty : %d\n", error, output, duty);
        ledcWrite(ena_pin, duty);
        lastDuty = duty;
        break;
      // <<<<< Frenado total >>>>>
      default:
        digitalWrite(in1_pin, HIGH);
        digitalWrite(in2_pin, HIGH);
        ledcWrite(ena_pin, 0);
        break;
    }

    // Salida del sistema a MQTT cada 2 segundos
    if((currentTime - lastComTime >= 2000) && client.connected()){
      lastComTime = currentTime;
      docOutput["mode"] = mode;
      docOutput["kp"] = kp;
      docOutput["actual"] = (mode == 0) ? ((float) position) : (rps);
      docOutput["desired"] = desired;

      size_t length = measureJson(docOutput);
      char msg[length + 1]; 
      serializeJson(docOutput, msg, sizeof(msg));
      client.publish(mqtt_top_pub, msg);
    }
    vTaskDelay(10);
  }
}

void vTask_mqttComunication(void *pvParameters){
  for(;;){
    if(!client.connected()){
      reconnect();
    }
    client.loop();
    vTaskDelay(10);
  }
}

// --------------------------------------------- Funciones extra ----------------------------------
// Configuración y conexión a la red WiFi
void setup_WiFi(){
  Serial.print("\tConectando a ");
  Serial.print(ssid);
  
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED){
    delay(500);
    Serial.print(".");
  }

  Serial.println();
  Serial.print("\tWiFi conectado\n\tDirección IP: ");
  Serial.println(WiFi.localIP());
}

// Configuracion y conexión con broker MQTT
void setup_MQTT(){
  client.setServer(mqtt_server, mqtt_port);
  client.setCallback(callback);
}

// Funcion de reconectado al broker MQTT
void reconnect(){
  while(!client.connected()){
    Serial.print("Intentando conexión MQTT...");
    String clientId = "ESP32Client-" + String(random(0xffff), HEX);
    if(client.connect(clientId.c_str())){
      Serial.println("conectado");
      client.subscribe(mqtt_top_sub);
    }
    else{
      Serial.print("falló, rc=");
      Serial.print(client.state());
      Serial.println(" intentando en 5 segundos");
      delay(5000);
    }
  }
}

void callback(char* topic, byte* payload, unsigned int length){
  // Salida a consola
  Serial.print("Mensje recibido en [ ");
  Serial.print(topic);
  Serial.print(" ] de ");
  Serial.print(length);
  Serial.println(" : {");

  // Conversion Bytes a Json
  deserializeJson(docInput, payload);

  // Obtencion de datos del Json
  vMode = docInput["mode"];
  vKp = docInput["kp"];
  vDesired = docInput["desired"];


  // Salida a consola
  Serial.print("mode : ");
  Serial.println(vMode);
  Serial.print("kp : ");
  Serial.println(vKp);
  Serial.print("desired : ");
  Serial.println(vDesired);
}

