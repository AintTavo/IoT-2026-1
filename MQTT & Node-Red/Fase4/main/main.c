// ------------------------------- Librerias genericas de C -----------------------------------------------------------
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>

// ------------------------------- Librerias de la ESP 32 -------------------------------------------------------------
// FreeRTOS
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

// Hardware drivers ESP32
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/ledc.h"

// Sockets
#include "soc/soc_caps.h"
#include "soc/gpio_reg.h"

// Control de errores de la ESP32
#include "esp_log.h"
#include "esp_err.h"

// Etc
#include "esp_timer.h"

// ------------------------------- Constantes de puertos y parametros -------------------------------------------------
// UART
#define TX_PIN          GPIO_NUM_1
#define RX_PIN          GPIO_NUM_3
#define UART_PORT       UART_NUM_0
#define BUF_SIZE        (1024 * 2)

// ENCODER
#define ENCODER_A_PIN   GPIO_NUM_19
#define ENCODER_B_PIN   GPIO_NUM_18

// OutPut to L298N
#define IN1_PIN         GPIO_NUM_0
#define IN2_PIN         GPIO_NUM_4

// LEDC
#define LEDC_TIMER      LEDC_TIMER_0
#define LEDC_MODE       LEDC_LOW_SPEED_MODE
#define LEDC_OUTPUT_IO  (2)
#define LEDC_CHANNEL    LEDC_CHANNEL_0
#define LEDC_DUTY_RES   LEDC_TIMER_13_BIT
#define LEDC_MAX_DUTY   (8181)
#define LEDC_FREQUENCY  (4000)

// Giro del motor
#define CLOCKWISE       (0)
#define NO_CLOCKWISE    (1)

// ------------------------------- Definicion de tipos ----------------------------------------------------------------
// Definicion de Byte
typedef uint8_t byte;

// Definicion para la conversion de float a bytes y viceversa
typedef union{
    float inFloat;
    byte inBytes[4];
} FloatAndBytes;

// ------------------------------- Variables globales -----------------------------------------------------------------
// Lectura y traducción desde el UART
int inDataFlag = 0;                             // Bandera para saber que se esta dentro de un dato
int secureFlag = 0;                             // Indica si es seguro leer el dato
int segmentData = 0;                            // Indica el segmento del dato en el que se está en ese momento

// Variables para conversión y lectura desde el serial
uint8_t modeSerial =          0x00;             // Modo de operacion por defecto en POS
FloatAndBytes kpSerial =      {.inFloat = 1.0}; // Ganancia Proporcional por defecto
FloatAndBytes desiredSerial = {.inFloat = 0.0}; // Valor deseado por defecto

// ------------------------------ Variables globales para las interrupciones del sistema ------------------------------
volatile int lastState = 0;                     // Bandera para ver hacia donde va el giro
volatile long int position = 0;                 // Posición actual del motor
volatile uint32_t contPulse = 0;                // Contador de pulso que ha tenido el motor

// ------------------------------- Prototipos de funciones ------------------------------------------------------------
// Tasks FreeRTOS
void vTask_SerialIn(void *pvParameters);
void vTask_PrincSystem(void *pvParameters);

// Configuracion
static void setupSerial(void);
static void setupGPIO(void);
static void setupLedc(void);
static void setupISR(void);

// Traducción y comunicación con la esp32
static void assignTranslateUART(const byte tmpByte);
static void defaultSwitch(const byte tmpByte);

// ------------------------------- Funciónes de IRAM ------------------------------------------------------------------
// Funciín de segura para IRAM para obtener el valor de un pin
int IRAM_ATTR pin_getLevel(gpio_num_t pin){
    return (REG_READ(GPIO_IN_REG) >> pin) & 1;
}

// Manejador de las interrupciones del encoder A
void IRAM_ATTR enc_A_isr_handler(void* arg){
    // Obtención de los valores de los dos pines
    int stateA = pin_getLevel(ENCODER_A_PIN);
    int stateB = pin_getLevel(ENCODER_B_PIN);

    // Comparación de los dos estados para determinar cual encoder llego primero
    if(stateA == stateB){
        lastState = NO_CLOCKWISE;
        position--;
    }
    else{
        lastState = CLOCKWISE;
        position++;
    }

    contPulse++;
}

void IRAM_ATTR enc_B_isr_handler(void* arg){
    // Obtención de los valores de los dos pines
    int stateA = pin_getLevel(ENCODER_A_PIN);
    int stateB = pin_getLevel(ENCODER_B_PIN);

    // Comparación de los dos estados para determinar cual encoder llego primero
    if(stateA == stateB){
        lastState = CLOCKWISE;
        position++;
    }
    else{
        lastState = NO_CLOCKWISE;
        position--;
    }
    contPulse++;
}

// ------------------------------- Función principal ------------------------------------------------------------------
void app_main(void){
    // Configuraciones iniciales
    setupSerial();
    setupGPIO();
    setupLedc();
    setupISR();

    // Basic pin estandard
    ESP_ERROR_CHECK(gpio_set_level(IN1_PIN, 0));
    ESP_ERROR_CHECK(gpio_set_level(IN2_PIN, 0));
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, 0));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_MODE, LEDC_CHANNEL));
    // Creación de tareas de VTask FreeRTOS
    // Tarea de control proporcional y salida de datos por UART
    xTaskCreatePinnedToCore(
        vTask_PrincSystem,
        "Principal System",
        4096,
        NULL,
        1,
        NULL,
        1
    );

    // Tarea de recepción de datos por UART
    xTaskCreatePinnedToCore(
        vTask_SerialIn,
        "Serial In",
        4096,
        NULL,
        1,
        NULL,
        1
    );
    return;
}

// ------------------------------- Funciones VTask FreeRTOS -----------------------------------------------------------
void vTask_SerialIn(void *pvParameters){
    size_t bufferedDataLen;
    while(1){
        ESP_ERROR_CHECK(uart_get_buffered_data_len(UART_PORT, &bufferedDataLen));
        if(bufferedDataLen > 1){
            byte* data = (byte*)malloc(BUF_SIZE);
            if (data == NULL){
                free(data);
                continue;
            }

            int len = uart_read_bytes(UART_PORT, data, BUF_SIZE, 100/portTICK_PERIOD_MS);
            for (int i = 0 ; i < len ; i++){
                assignTranslateUART(data[i]);
            }
            free(data);
        }
        vTaskDelay(50 / portTICK_PERIOD_MS);
    }
}

void vTask_PrincSystem(void *pvParameters){
    byte mode = 0xff;
    uint32_t lastTime = 0;
    uint32_t currentTime = 0;
    uint32_t tmpPulse = 0;
    float rps = 0;
    float desired = 3.0;
    float kp = 1.0;
    float error = 0;
    float output = 0;
    int duty = 0;
    int i = 0;

    while(1){
        currentTime = esp_timer_get_time() / 1000;
        if( currentTime - lastTime  >= 1000){
            lastTime = currentTime;
            uint32_t pulsePerSec = contPulse - tmpPulse;
            tmpPulse = contPulse;
            rps = pulsePerSec/45;
        }

        if (secureFlag == 1){
            mode = modeSerial;
            kp = kpSerial.inFloat;
            desired = desiredSerial.inFloat;
        }

        switch (mode) {
            case 0x00 :
                // Control proporcional
                error = (float)(desired - position);
                output = kp * error;

                duty = (int)output;
                duty = (duty >= LEDC_MAX_DUTY) ? LEDC_MAX_DUTY : ((duty <= -LEDC_MAX_DUTY) ? -LEDC_MAX_DUTY : (duty));

                if (duty > 0) {
                    ESP_ERROR_CHECK(gpio_set_level(IN1_PIN, 0));
                    ESP_ERROR_CHECK(gpio_set_level(IN2_PIN, 1));
                    ESP_ERROR_CHECK(ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, duty));
                }
                else if (duty < 0){
                    ESP_ERROR_CHECK(gpio_set_level(IN1_PIN, 1));
                    ESP_ERROR_CHECK(gpio_set_level(IN2_PIN, 0));
                    ESP_ERROR_CHECK(ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, -duty));
                }
                else{
                    ESP_ERROR_CHECK(gpio_set_level(IN1_PIN, 0));
                    ESP_ERROR_CHECK(gpio_set_level(IN2_PIN, 0));
                    ESP_ERROR_CHECK(ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, 0));
                }
                ESP_ERROR_CHECK(ledc_update_duty(LEDC_MODE, LEDC_CHANNEL));
                break;
            case 0xFF :
                ESP_ERROR_CHECK(gpio_set_level(IN1_PIN, 1));
                ESP_ERROR_CHECK(gpio_set_level(IN2_PIN, 0));

                error = (float)(desired - rps);
                output = kp * error;

                duty = ledc_get_duty(LEDC_MODE, LEDC_CHANNEL) + output;
                duty = (duty > LEDC_MAX_DUTY) ? LEDC_MAX_DUTY : ((duty < 0) ? 0 : duty);
                ESP_ERROR_CHECK(ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, duty));
                ESP_ERROR_CHECK(ledc_update_duty(LEDC_MODE, LEDC_CHANNEL));

                break;
            default:
                ESP_ERROR_CHECK(gpio_set_level(IN1_PIN, 1));
                ESP_ERROR_CHECK(gpio_set_level(IN2_PIN, 1));
                ESP_ERROR_CHECK(ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, 0));
                ESP_ERROR_CHECK(ledc_update_duty(LEDC_MODE, LEDC_CHANNEL));
                break;
        }


        FloatAndBytes desiredValue = {
            .inFloat = desired
        };
        FloatAndBytes actualValue = {
            .inFloat = (mode == 0x00) ? ((float) position) : (rps)
        };
        uint8_t start_byte = 0x03;
        uint8_t final_byte = 0xFC;

        uart_write_bytes(UART_PORT,(const void *) &start_byte, 1);
        
        for( i = 0 ; i < 4 ; i++ )
            uart_write_bytes(UART_PORT, (const void*) &actualValue.inBytes[i], 1);
        for( i = 0 ; i < 4 ; i++ )
            uart_write_bytes(UART_PORT, (const void*) &desiredValue.inBytes[i], 1);
        uart_write_bytes(UART_PORT,(const void *) &mode, 1);
        for( i = 0 ; i < 4 ; i++ )
            uart_write_bytes(UART_PORT, (const void*) &kpSerial.inBytes[i], 1);

        uart_write_bytes(UART_PORT,(const void *) &final_byte, 1);
        vTaskDelay(10);
    }
}

// ------------------------------- Funciones de configuración ---------------------------------------------------------
static void setupSerial(void){
    const int uart_buffer_size = BUF_SIZE;
    QueueHandle_t uart_queue;

    const uart_port_t uart_num = UART_NUM_0;
    const int uart_baud_rate = 115200;
    const int uart_tx_pin = TX_PIN;
    const int uart_rx_pin = RX_PIN;
    const int uart_rts_pin = UART_PIN_NO_CHANGE;
    const int uart_cts_pin = UART_PIN_NO_CHANGE;

    uart_config_t uart_config = {
        .baud_rate = uart_baud_rate,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .source_clk = UART_SCLK_DEFAULT
    };

    ESP_ERROR_CHECK(uart_driver_install(uart_num, uart_buffer_size, uart_buffer_size, 10, &uart_queue, 0));
    ESP_ERROR_CHECK(uart_param_config(uart_num, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(uart_num, uart_tx_pin, uart_rx_pin, uart_rts_pin, uart_cts_pin));

    return;
}

static void setupGPIO(void){
    // ------------------------------- Configuracion de pines de input -------------------------------
    // Configuración del pin del encoder A
    gpio_config_t encA_pin_config = {
        .pin_bit_mask = (1ULL << ENCODER_A_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_POSEDGE
    };

    // Configuración del pin del encoder B
    gpio_config_t encB_pin_config = {
        .pin_bit_mask = (1ULL << ENCODER_B_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_POSEDGE
    };

    // ------------------------------- Configuracion de pines de output -------------------------------
    // Configuración del pin IN1 del L298N
    gpio_config_t in1_pin_config = {
        .pin_bit_mask = (1ULL << IN1_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    // Configuración del pin IN2 del L298N
    gpio_config_t in2_pin_config = {
        .pin_bit_mask = (1ULL << IN2_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    
    // ------------------------------- Instalación de pines ---------------------------------------------
    // Pines de input
    ESP_ERROR_CHECK(gpio_config(&encA_pin_config));
    ESP_ERROR_CHECK(gpio_config(&encB_pin_config));

    // Pines de output
    ESP_ERROR_CHECK(gpio_config(&in1_pin_config));
    ESP_ERROR_CHECK(gpio_config(&in2_pin_config));
    return;
}

static void setupLedc(void){
    // Configuracion del timer del ledc
    // Definición de configuración del timer
    ledc_timer_config_t ledc_timer = {
        .speed_mode         = LEDC_MODE,
        .duty_resolution    = LEDC_DUTY_RES,
        .timer_num          = LEDC_TIMER,
        .freq_hz            = LEDC_FREQUENCY,
        .clk_cfg            = LEDC_AUTO_CLK
    };
    // Instalación de la configuración de timer
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    // Configuración del canal del ledc
    // Definición de configuración del canal
    ledc_channel_config_t ledc_channel = {
        .speed_mode         = LEDC_MODE,
        .channel            = LEDC_CHANNEL,
        .timer_sel          = LEDC_TIMER,
        .intr_type          = LEDC_INTR_DISABLE,
        .gpio_num           = LEDC_OUTPUT_IO,
        .duty               = 0,
        .hpoint             = 0
    };
    // Instalación de la configuración del canal
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));

}

static void setupISR(void){
    // Instalación del servicio de manejo de interrupciones
    ESP_ERROR_CHECK(gpio_install_isr_service(0));

    ESP_ERROR_CHECK(gpio_isr_handler_add(ENCODER_A_PIN, enc_A_isr_handler, (void*) ENCODER_A_PIN));
    ESP_ERROR_CHECK(gpio_isr_handler_add(ENCODER_B_PIN, enc_B_isr_handler, (void*) ENCODER_B_PIN));
}

static void assignTranslateUART(const byte tmpByte){
    switch (tmpByte){
        case 0x03 :
            if (inDataFlag == 0 && segmentData == 0){
                segmentData = 1;
                inDataFlag = 1;
                secureFlag = 0;
            }
            else{
                defaultSwitch(tmpByte);
            }
            break;

        case 0xFC :
            if (inDataFlag == 1 && segmentData == 10){
                inDataFlag = 0;
                segmentData = 0;
                secureFlag = 1;
            }
            else{
                defaultSwitch(tmpByte);
            }
            break;
        default :
            defaultSwitch(tmpByte);
            break;
    }
}

static void defaultSwitch(const byte tmpByte){
    if(inDataFlag == 1){
        if(segmentData == 1){
            modeSerial = tmpByte;
            segmentData++;
        }
        else if (segmentData >= 2 && segmentData <= 5){
            kpSerial.inBytes[segmentData - 2] = tmpByte;
            segmentData++;
        }
        else if (segmentData >= 6 && segmentData <= 9){
            desiredSerial.inBytes[segmentData - 6] = tmpByte;
            segmentData++;
        }
        else{
            segmentData = 0;
        }
    }
}