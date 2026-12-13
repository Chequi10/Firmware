/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2023 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "jetson_watchdog.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "interface.h"
#include "printscreen.h"
#include "encoder.h"
#include "valve_controller.h"
#include "control_types.h"
#include "imu_types.h"
#include "jetson_tx.h"
#include "fault_types.h"
#include "imu_can.h"
#include "control_config.h"
#include "speed_sensor.h"



/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LED_RATE_MS 50
/*
 * ============================================================
 * MODO SIMULACIÓN DE ALTURA
 * ============================================================
 *
 * 1 = simular encoders y movimiento de los cuerpos.
 * 0 = utilizar hardware real.
 */
#define SIMULATE_HEIGHT_CONTROL 0
#define ENABLE_CAN1 1  // CAN1 activo
#define ENABLE_VALVE_CAN_TX 1  // 0: no transmitir a válvulas
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
interface stm32_interface;
//printer imprime;
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart3_rx;
DMA_HandleTypeDef hdma_usart3_tx;

osThreadId Tarea_1Handle;
osThreadId Tarea_2Handle;
osThreadId Tarea_3Handle;
/* USER CODE BEGIN PV */

extern "C" {
    TIM_HandleTypeDef htim1;
    TIM_HandleTypeDef htim2;
    TIM_HandleTypeDef htim3;
    TIM_HandleTypeDef htim4;
    TIM_HandleTypeDef htim5;
    TIM_HandleTypeDef htim8;
}
Encoder encoder1(&htim2, 32);
Encoder encoder2(&htim5, 32);
Encoder encoder3(&htim3, 16);
Encoder encoder4(&htim4, 16);
Encoder encoder5(&htim8, 16);
Encoder encoder6(&htim1, 16);

constexpr uint8_t VALVE_MODULE_COUNT = 1;

ValveController valveModule1(&hcan1, 0x21);

ValveController* valveModules[VALVE_MODULE_COUNT] =
{
    &valveModule1
};

constexpr uint8_t ENCODER_COUNT = 6;

Encoder* encoders[ENCODER_COUNT] =
{
    &encoder1,
    &encoder2,
    &encoder3,
    &encoder4,
    &encoder5,
    &encoder6
};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
static void MX_CAN2_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM8_Init(void);
static void MX_DMA_Init(void);
void StartTask01(void const *argument);
void StartTask02(void const *argument);
void StartTask03(void const *argument);


/* USER CODE BEGIN PFP */
TaskHandle_t task_handle_jetson_serial_rx;

TaskHandle_t task_handle_encoder;
TaskHandle_t task_handle_can1_axiomatic_tx;
TaskHandle_t task_handle_can1_axiomatic_rx;
TaskHandle_t task_handle_jetson_telemetry_tx;
TaskHandle_t task_handle_jetson_serial_tx;
TaskHandle_t task_handle_height_control;
TaskHandle_t task_handle_imu_watchdog;
TaskHandle_t task_handle_body_fault_monitor;

SemaphoreHandle_t BinarySemaphoreHandle_SERIAL;

QueueHandle_t AxiomaticRxQueueHandle;
QueueHandle_t JetsonRxQueueHandle;
QueueHandle_t JetsonTxQueueHandle;
void setBodyValveCommand(uint8_t body, int16_t command);
int16_t getBodyValveCommand(uint8_t body);
static bool interpolateEncoderHeight(
    uint8_t body,
    int64_t encoderPosition,
    float &heightMm
);


#define JETSON_DMA_RX_BUFFER_SIZE 256

uint8_t jetson_dma_rx_buffer[JETSON_DMA_RX_BUFFER_SIZE];


/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
CAN_TxHeaderTypeDef TxHeader;
CAN_TxHeaderTypeDef TxHeader2;
CAN_RxHeaderTypeDef RxHeader;
CAN_RxHeaderTypeDef RxHeader2;
CAN_FilterTypeDef sFilterConfig;

uint32_t TxMailbox;
uint8_t TxData[1];
uint8_t ant;
volatile int64_t encoder_position[ENCODER_COUNT] = {0};
volatile int32_t encoder_delta[ENCODER_COUNT] = {0};
volatile int8_t encoder_direction[ENCODER_COUNT] = {0};

/*
 * Sensores inductivos de límite de recorrido.
 *
 * Índice 0..5 = cuerpos 1..6.
 *
 * false = sensor libre
 * true  = sensor activo
 */
volatile bool lower_limit_active[ENCODER_COUNT] =
{
    false, false, false,
    false, false, false
};

volatile bool upper_limit_active[ENCODER_COUNT] =
{
    false, false, false,
    false, false, false
};

volatile bool encoder_referenced[ENCODER_COUNT] =
{
    false, false, false,
    false, false, false
};

/*
 * Conteo bruto del encoder en el momento de encontrar
 * el sensor inferior. Es el origen de la posición relativa.
 */
volatile int64_t encoder_reference_offset[ENCODER_COUNT] =
{
    0, 0, 0, 0, 0, 0
};

/*
 * Máximo de recorrido relativo configurado desde la GUI.
 *
 * Un valor válido bloquea solamente la SUBIDA cuando
 * el encoder alcanza el recorrido máximo calibrado.
 */
volatile uint32_t encoder_maximum_count[ENCODER_COUNT] =
{
    0, 0, 0, 0, 0, 0
};

volatile bool encoder_maximum_valid[ENCODER_COUNT] =
{
    false, false, false,
    false, false, false
};

volatile float encoder_height_mm[ENCODER_COUNT] =
{
    400.0f,
    300.0f,
    200.0f,
    470.0f,
    800.0f,
    300.0f
};
volatile uint16_t target_height_mm[ENCODER_COUNT] = {0};
volatile uint32_t jetson_telemetry_tx_count = 0;
volatile uint32_t jetson_valve_tx_count = 0;
volatile uint32_t jetson_diagnostic_tx_count = 0;
volatile uint32_t jetson_stm32_state_tx_count = 0;
volatile uint32_t jetson_uart_error_count = 0;

volatile uint32_t jetson_rx_queue_dropped = 0;
volatile uint32_t jetson_valid_packet_count = 0;

volatile uint32_t jetson_watchdog_trip_count = 0;
volatile TickType_t jetson_last_watchdog_elapsed = 0;
volatile TickType_t jetson_max_packet_gap = 0;

volatile uint32_t jetson_dma_event_count = 0;
volatile uint32_t jetson_dma_byte_count = 0;
volatile uint16_t jetson_dma_last_size = 0;


volatile uint32_t jetson_tx_queue_dropped = 0;
volatile uint32_t jetson_tx_dma_errors = 0;

volatile TickType_t target_timeout_elapsed_debug[6] = {0};

volatile TickType_t target_last_update_tick[BODY_COUNT] =
{
    0, 0, 0, 0, 0, 0
};


volatile uint32_t jetson_clear_fault_count = 0;

volatile uint32_t body_faults[6] =
{
    0, 0, 0, 0, 0, 0
};

/*
 * Supervisión de movimiento de los cuerpos.
 *
 * Solo se espera movimiento cuando la orden
 * de válvula supera MOVE_COMMAND_THRESHOLD.
 */
constexpr int16_t MOVE_COMMAND_THRESHOLD = 100;

/*
 * Movimiento mínimo que consideramos real.
 * Después se ajustará en la máquina.
 */
constexpr float MIN_BODY_MOVEMENT_MM = 2.0f;

/*
 * Tiempo máximo durante el cual podemos mandar
 * movimiento sin observar desplazamiento.
 */
const TickType_t NO_MOVEMENT_TIMEOUT =
    pdMS_TO_TICKS(1000);

volatile uint32_t system_faults = 0;

volatile ImuState_t imu_state =
{
    0.0f,  // roll
    0.0f,  // pitch
    0.0f,  // yaw

    0.0f,  // gyro x
    0.0f,  // gyro y
    0.0f,  // gyro z

    0.0f,  // accel x
    0.0f,  // accel y
    0.0f,  // accel z

    false, // valid
    0      // timestamp
};

ImuCan imuCan(
    &hcan1,
    &imu_state
);
const TickType_t IMU_TIMEOUT =
    pdMS_TO_TICKS(500);


/*
 * Cantidad de heartbeats válidos recibidos
 * desde la PC / Jetson.
 */
volatile uint32_t jetson_heartbeat_count = 0;



constexpr uint8_t VALVE_COUNT = 6;
volatile uint32_t axiomatic_rx_dropped = 0;

/* Diagnóstico CAN1 */
volatile uint32_t can_rx_count = 0;

/* Diagnóstico AX020800 */
volatile uint32_t ax020800_rx_count = 0;
volatile uint32_t ax020800_tx_count = 0;
volatile uint32_t ax020800_tx_errors = 0;
volatile uint16_t ax020800_out1_debug = 0;
volatile uint16_t ax020800_out2_debug = 0;
volatile uint32_t ax020800_last_rx_tick = 0;

/* Corrientes AX020800 - PGN 0xFF01 */
volatile uint16_t ax020800_current_1_raw = 0;
volatile uint16_t ax020800_current_2_raw = 0;
volatile uint16_t ax020800_current_3_raw = 0;
volatile uint16_t ax020800_current_4_raw = 0;
volatile uint16_t ax020800_current_5_raw = 0;
volatile uint16_t ax020800_current_6_raw = 0;

volatile uint32_t ax020800_current_ff02_rx_count = 0;
volatile uint32_t ax020800_current_ff02_last_tick = 0;
volatile uint32_t ax020800_current_rx_count = 0;
volatile uint32_t ax020800_current_last_tick = 0;


volatile uint32_t can_rx_f013 = 0;
volatile uint32_t can_rx_f029 = 0;
volatile uint32_t can_last_id = 0;
volatile uint32_t can_last_pgn = 0;

volatile uint32_t can_address_claim_count = 0;
volatile uint32_t can_address_claim_id = 0;
volatile uint64_t can_address_claim_name = 0;

/*
 * Registro automático de módulos Axiomatic J1939.
 * Fabricante identificado en AX060900: 162.
 */
constexpr uint8_t AXIOMATIC_MAX_MODULES = 16;
constexpr uint16_t AXIOMATIC_MANUFACTURER = 162;
constexpr TickType_t AXIOMATIC_TIMEOUT = pdMS_TO_TICKS(3000);

struct AxiomaticDevice
{
    uint64_t name;
    uint8_t sourceAddress;
    TickType_t lastSeen;
    bool identified;
};

static AxiomaticDevice axiomaticDevices[AXIOMATIC_MAX_MODULES] = {};

volatile uint8_t axiomatic_modules_detected = 0;

/*
 * ========================================================
 * J1939 - Dirección propia de la STM32
 * ========================================================
 *
 * Dirección preferida: 0x21.
 *
 * La transmisión operativa permanece bloqueada hasta
 * completar el procedimiento Address Claim.
 *
 * El NAME J1939 se definirá antes de habilitar
 * el anuncio de dirección.
 */
constexpr uint8_t STM32_J1939_PREFERRED_ADDRESS = 0x21;

enum class J1939AddressState : uint8_t
{
    NO_ADDRESS,
    CLAIMING,
    CLAIMED,
    CONFLICT
};

static volatile J1939AddressState stm32J1939AddressState =
    J1939AddressState::NO_ADDRESS;

/*
 * NAME J1939 provisional para STM32 Hagie.
 * Dirección preferida: 0x21.
 */
static uint64_t stm32J1939Name = 0x8000000000000021ULL;

static TickType_t stm32J1939ClaimTick = 0;

static bool stm32J1939CanTransmit()
{
    return stm32J1939AddressState ==
        J1939AddressState::CLAIMED;
}



static void updateAxiomaticCount(TickType_t now)
{
    uint8_t count = 0;

    for (auto &device : axiomaticDevices)
    {
        if (device.identified &&
            (now - device.lastSeen) < AXIOMATIC_TIMEOUT)
        {
            count++;
        }
    }

    axiomatic_modules_detected = count;
}

static void registerAxiomaticFrame(
    uint32_t pgn,
    uint8_t sourceAddress,
    const uint8_t *data,
    uint8_t dlc)
{
    TickType_t now = xTaskGetTickCount();

    if (pgn == 0xEE00 && dlc == 8)
    {
        uint64_t name = 0;

        for (uint8_t i = 0; i < 8; i++)
            name |= uint64_t(data[i]) << (8 * i);

        uint16_t manufacturer =
            (name >> 21) & 0x7FF;

        if (manufacturer == AXIOMATIC_MANUFACTURER)
        {
            AxiomaticDevice *slot = nullptr;

            for (auto &device : axiomaticDevices)
            {
                if (device.identified &&
                    device.name == name)
                {
                    slot = &device;
                    break;
                }
            }

            if (!slot)
            {
                for (auto &device : axiomaticDevices)
                {
                    if (!device.identified ||
                        (now - device.lastSeen) >= AXIOMATIC_TIMEOUT)
                    {
                        slot = &device;
                        break;
                    }
                }
            }

            if (slot)
            {
                slot->name = name;
                slot->sourceAddress = sourceAddress;
                slot->lastSeen = now;
                slot->identified = true;
            }
        }
    }
    else
    {
        for (auto &device : axiomaticDevices)
        {
            if (device.identified &&
                device.sourceAddress == sourceAddress)
            {
                device.lastSeen = now;
                break;
            }
        }
    }

    updateAxiomaticCount(now);
}

/*
 * Detectar si otro equipo reclama la dirección
 * reservada para la STM32.
 *
 * Esta comprobación es pasiva: no transmite CAN.
 */
/*
 * Diagnóstico de solicitudes J1939 Address Claim.
 */
static volatile uint32_t stm32J1939ClaimRequestCount = 0;

static void monitorJ1939AddressRequest(
    uint32_t pgn,
    uint8_t sourceAddress,
    uint8_t destinationAddress,
    const uint8_t *data,
    uint8_t dlc)
{
    (void)sourceAddress;

    if (pgn != 0xEA00 || dlc != 3)
    {
        return;
    }

    /*
     * PGN solicitado: 0x00EE00.
     */
    if (data[0] != 0x00 ||
        data[1] != 0xEE ||
        data[2] != 0x00)
    {
        return;
    }

    /*
     * Solicitud global o dirigida a 0x21.
     */
    if (destinationAddress == 0xFF ||
        destinationAddress ==
            STM32_J1939_PREFERRED_ADDRESS)
    {
        stm32J1939ClaimRequestCount++;
    }
}

static volatile uint32_t stm32J1939AddressConflictCount = 0;
static volatile uint64_t stm32J1939ConflictingName = 0;

static volatile bool stm32J1939AddressOccupied = false;

static void monitorJ1939AddressClaim(
    uint32_t pgn,
    uint8_t sourceAddress,
    const uint8_t *data,
    uint8_t dlc)
{
    if (pgn != 0xEE00 ||
        dlc != 8 ||
        sourceAddress != STM32_J1939_PREFERRED_ADDRESS)
    {
        return;
    }

    uint64_t receivedName = 0;

    for (uint8_t i = 0; i < 8; i++)
    {
        receivedName |= uint64_t(data[i]) << (8 * i);
    }

    stm32J1939ConflictingName = receivedName;
    stm32J1939AddressConflictCount++;

    /*
     * Modo conservador:
     * si otro equipo anuncia 0x21,
     * no utilizamos esa dirección.
     */
    stm32J1939AddressOccupied = true;

    stm32J1939AddressState =
        J1939AddressState::CONFLICT;
}


/*
 * Watchdog de comunicación con la Jetson.
 */
volatile TickType_t jetson_last_valid_packet_tick = 0;
volatile bool jetson_connection_ok = false;

const TickType_t JETSON_WATCHDOG_TIMEOUT =
    pdMS_TO_TICKS(500);

const TickType_t TARGET_TIMEOUT =
    pdMS_TO_TICKS(1000);
typedef struct
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
} CanRxFrame_t;



typedef struct
{
    int16_t command;
    bool enabled;
} ValveCommand_t;

volatile ValveCommand_t valve_command[VALVE_COUNT] = {};

volatile uint32_t body_control_generation[VALVE_COUNT] = {};




/*
 * Modo de control de cada cuerpo.
 *
 * MANUAL:
 *   la Jetson manda directamente el comando de válvula con 'B'.
 *
 * AUTO:
 *   la Jetson manda altura objetivo con 'D' y la STM32
 *   controla la válvula usando el encoder.
 */
volatile BodyControlMode_t body_control_mode[VALVE_COUNT] =
{
    BODY_CONTROL_MANUAL,
    BODY_CONTROL_MANUAL,
    BODY_CONTROL_MANUAL,
    BODY_CONTROL_MANUAL,
    BODY_CONTROL_MANUAL,
    BODY_CONTROL_MANUAL
};





typedef struct {
	//  keys_ButtonState_t state;   //variables

	TickType_t time_down; //timestamp of the last High to Low transition of the key
	TickType_t time_up;	//timestamp of the last Low to High transition of the key
	TickType_t time_diff;	    //variables
} t_key_data;

t_key_data keys_data;
/* Contador de mensajes de SYNC enviados por canal 1. */

char sync_counter;

// PD2 / EXTI2. One rising edge is one pulse.
// ISR does no UART transfer, floating point, or RTOS calls.
static volatile uint64_t speed_total_pulses = 0;
static volatile uint32_t speed_last_pulse_ms = 0;
static volatile uint32_t speed_period_ms = 0;
static volatile bool speed_seen_pulse = false;
static volatile bool speed_period_valid = false;

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    if (pin != SPEED_SENSOR_Pin) return;
    const uint32_t now = HAL_GetTick();
    if (speed_seen_pulse)
    {
        const uint32_t elapsed = now - speed_last_pulse_ms;
        if (elapsed >= SpeedPulseEstimator::STOP_TIMEOUT_MS)
            speed_period_valid = false;
        else if (elapsed != 0)
        {
            speed_period_ms = elapsed;
            speed_period_valid = true;
        }
    }
    speed_last_pulse_ms = now;
    speed_seen_pulse = true;
    ++speed_total_pulses;
}

SpeedPulseSnapshot SpeedSensorSnapshot()
{
    SpeedPulseSnapshot s;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s.total_pulses = speed_total_pulses;
    s.last_pulse_ms = speed_last_pulse_ms;
    s.period_ms = speed_period_ms;
    s.seen_pulse = speed_seen_pulse;
    s.period_valid = speed_period_valid;
    s.uptime_ms = HAL_GetTick();
    __set_PRIMASK(primask);
    return s;
}

void Task_jetson_telemetry_tx(void *taskParmPtr)
{
    (void)taskParmPtr;

    while (1)
    {
        /*
         * OPCODE 'E':
         * alturas actuales de los 6 encoders.
         */
        stm32_interface.send_encoder_state();
        jetson_telemetry_tx_count++;

        /*
         * OPCODE 'M':
         * posición bruta acumulada de los
         * 6 encoders, en pulsos.
         */
        stm32_interface.send_encoder_raw_state();

        /*
         * OPCODE 'O':
         * posición relativa de los 6 encoders
         * respecto del HOMING actual.
         */
        stm32_interface.send_encoder_relative_state();

        /*
         * OPCODE 'N':
         * estado de los 12 sensores de límite.
         *
         * 6 inferiores + 6 superiores.
         */
        stm32_interface.send_limit_sensor_state();

        /*
         * OPCODE 'F':
         * comandos actuales de los 6 cuerpos.
         */
        stm32_interface.send_valve_state();
        jetson_valve_tx_count++;

        stm32_interface.send_diagnostic_state();
        jetson_diagnostic_tx_count++;

        /*
         * OPCODE 'H':
         * estado general de la STM32.
         */
        stm32_interface.send_stm32_state();
        jetson_stm32_state_tx_count++;

        stm32_interface.send_imu_state();
        stm32_interface.send_speed_pulse_state();

        /*
         * Telemetría a 10 Hz.
         */
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void Task_jetson_serial_rx(void *taskParmPtr)
{
    (void)taskParmPtr;

    uint8_t byte;

    while (1)
    {
        if (xQueueReceive(
                JetsonRxQueueHandle,
                &byte,
                portMAX_DELAY) == pdPASS)
        {
        	stm32_interface.serial_feed_byte(byte);
        }
    }
}

static bool interpolateEncoderHeight(
    uint8_t body,
    int64_t encoderPosition,
    float &heightMm)
{
    if (body >= BODY_COUNT)
    {
        return false;
    }

    const uint8_t pointCount =
        body_control_config
            .encoder_calibration_count[body];

    if (pointCount < 2 ||
        pointCount >
            MAX_ENCODER_CALIBRATION_POINTS)
    {
        return false;
    }

    int8_t lowerIndex =
        -1;

    int8_t upperIndex =
        -1;

    for (uint8_t point = 0;
         point < pointCount;
         ++point)
    {
        const int64_t position =
            body_control_config
                .encoder_calibration_position
                    [body][point];

        if (position <= encoderPosition)
        {
            if (
                lowerIndex < 0 ||
                position >
                    body_control_config
                        .encoder_calibration_position
                            [body][lowerIndex]
            )
            {
                lowerIndex =
                    static_cast<int8_t>(point);
            }
        }

        if (position >= encoderPosition)
        {
            if (
                upperIndex < 0 ||
                position <
                    body_control_config
                        .encoder_calibration_position
                            [body][upperIndex]
            )
            {
                upperIndex =
                    static_cast<int8_t>(point);
            }
        }
    }

    /*
     * Saturación fuera del intervalo calibrado.
     *
     * Por debajo del primer punto:
     * conservar la altura del primer punto.
     *
     * Por encima del último punto:
     * conservar la altura del último punto.
     */
    if (lowerIndex < 0 &&
        upperIndex >= 0)
    {
        heightMm =
            static_cast<float>(
                body_control_config
                    .encoder_calibration_height_mm
                        [body][upperIndex]
            );

        return true;
    }

    if (upperIndex < 0 &&
        lowerIndex >= 0)
    {
        heightMm =
            static_cast<float>(
                body_control_config
                    .encoder_calibration_height_mm
                        [body][lowerIndex]
            );

        return true;
    }

    if (lowerIndex < 0 ||
        upperIndex < 0)
    {
        return false;
    }

    const int64_t x0 =
        body_control_config
            .encoder_calibration_position
                [body][lowerIndex];

    const int64_t x1 =
        body_control_config
            .encoder_calibration_position
                [body][upperIndex];

    const float y0 =
        static_cast<float>(
            body_control_config
                .encoder_calibration_height_mm
                    [body][lowerIndex]
        );

    const float y1 =
        static_cast<float>(
            body_control_config
                .encoder_calibration_height_mm
                    [body][upperIndex]
        );

    if (x0 == x1)
    {
        heightMm =
            y0;

        return true;
    }

    heightMm =
        y0 +
        (
            static_cast<float>(
                encoderPosition - x0
            ) /
            static_cast<float>(
                x1 - x0
            )
        ) *
        (y1 - y0);

    return true;
}

void Task_encoder(void *taskParmPtr)
{
    (void)taskParmPtr;

    /*
     * Marca de tiempo utilizada para hacer titilar
     * el LED sin bloquear la lectura de encoders.
     */
    TickType_t lastLedToggle =
        xTaskGetTickCount();


    /*
     * ========================================================
     * MODO HARDWARE REAL
     * ========================================================
     */
#if SIMULATE_HEIGHT_CONTROL == 0

    /*
     * Iniciar los seis timers configurados
     * en modo encoder.
     */
    for (uint8_t i = 0;
         i < ENCODER_COUNT;
         i++)
    {
        encoders[i]->start();
    }


    /*
     * Calibraciones provisorias.
     *
     * Parámetros:
     * 1) cuentas en posición baja
     * 2) cuentas en posición alta
     * 3) altura mínima en milímetros
     * 4) altura máxima en milímetros
     */
    encoder1.setCalibration(
        0,
        20000,
        400.0f,
        1100.0f
    );

    encoder2.setCalibration(
        0,
        20000,
        300.0f,
        1100.0f
    );

    encoder3.setCalibration(
        0,
        20000,
        200.0f,
        1100.0f
    );

    encoder4.setCalibration(
        0,
        20000,
        470.0f,
        1100.0f
    );

    encoder5.setCalibration(
        0,
        20000,
        800.0f,
        1100.0f
    );

    encoder6.setCalibration(
        0,
        20000,
        300.0f,
        1100.0f
    );

#endif


    while (1)
    {

        /*
         * ========================================================
         * HARDWARE REAL
         * ========================================================
         */
#if SIMULATE_HEIGHT_CONTROL == 0

        for (uint8_t i = 0;
             i < ENCODER_COUNT;
             i++)
        {
            encoders[i]->update();

            encoder_position[i] =
                encoders[i]->getPosition();

            encoder_delta[i] =
                encoders[i]->getDelta();

            encoder_direction[i] =
                encoders[i]->getDirection();


        }

        /*
         * ========================================================
         * SENSORES DE LÍMITE DE RECORRIDO
         * ========================================================
         *
         * La placa de interfaz entrega una señal digital
         * segura de 3.3 V a la STM32.
         *
         * Por ahora:
         * GPIO_SET   = sensor activo
         * GPIO_RESET = sensor libre
         *
         * Si la interfaz definitiva trabaja con lógica
         * invertida, se cambia aquí en un solo lugar.
         */

        constexpr GPIO_PinState LIMIT_ACTIVE_STATE =
            GPIO_PIN_RESET;


        lower_limit_active[0] =
            HAL_GPIO_ReadPin(
                LIMIT_INF_1_GPIO_Port,
                LIMIT_INF_1_Pin
            ) == LIMIT_ACTIVE_STATE;

        upper_limit_active[0] =
            HAL_GPIO_ReadPin(
                LIMIT_SUP_1_GPIO_Port,
                LIMIT_SUP_1_Pin
            ) == LIMIT_ACTIVE_STATE;


        lower_limit_active[1] =
            HAL_GPIO_ReadPin(
                LIMIT_INF_2_GPIO_Port,
                LIMIT_INF_2_Pin
            ) == LIMIT_ACTIVE_STATE;

        upper_limit_active[1] =
            HAL_GPIO_ReadPin(
                LIMIT_SUP_2_GPIO_Port,
                LIMIT_SUP_2_Pin
            ) == LIMIT_ACTIVE_STATE;


        lower_limit_active[2] =
            HAL_GPIO_ReadPin(
                LIMIT_INF_3_GPIO_Port,
                LIMIT_INF_3_Pin
            ) == LIMIT_ACTIVE_STATE;

        upper_limit_active[2] =
            HAL_GPIO_ReadPin(
                LIMIT_SUP_3_GPIO_Port,
                LIMIT_SUP_3_Pin
            ) == LIMIT_ACTIVE_STATE;


        lower_limit_active[3] =
            HAL_GPIO_ReadPin(
                LIMIT_INF_4_GPIO_Port,
                LIMIT_INF_4_Pin
            ) == LIMIT_ACTIVE_STATE;

        upper_limit_active[3] =
            HAL_GPIO_ReadPin(
                LIMIT_SUP_4_GPIO_Port,
                LIMIT_SUP_4_Pin
            ) == LIMIT_ACTIVE_STATE;


        lower_limit_active[4] =
            HAL_GPIO_ReadPin(
                LIMIT_INF_5_GPIO_Port,
                LIMIT_INF_5_Pin
            ) == LIMIT_ACTIVE_STATE;

        upper_limit_active[4] =
            HAL_GPIO_ReadPin(
                LIMIT_SUP_5_GPIO_Port,
                LIMIT_SUP_5_Pin
            ) == LIMIT_ACTIVE_STATE;


        lower_limit_active[5] =
            HAL_GPIO_ReadPin(
                LIMIT_INF_6_GPIO_Port,
                LIMIT_INF_6_Pin
            ) == LIMIT_ACTIVE_STATE;

        upper_limit_active[5] =
            HAL_GPIO_ReadPin(
                LIMIT_SUP_6_GPIO_Port,
                LIMIT_SUP_6_Pin
            ) == LIMIT_ACTIVE_STATE;
        // Tres lecturas de 10 ms: aproximadamente 20 ms
        // desde la primera hasta la tercera lectura.
        static uint8_t lowerOnSamples[ENCODER_COUNT] = {};
        static uint8_t lowerOffSamples[ENCODER_COUNT] = {};
        static uint8_t upperOffSamples[ENCODER_COUNT] = {};
        static bool lowerBlocked[ENCODER_COUNT] = {};
        static bool upperBlocked[ENCODER_COUNT] = {};

        for (uint8_t i = 0; i < ENCODER_COUNT; ++i)
        {
            const bool lowerRaw = lower_limit_active[i];
            const bool upperRaw = upper_limit_active[i];

            if (lowerRaw)
            {
                if (lowerOnSamples[i] < 3)
                    ++lowerOnSamples[i];

                lowerOffSamples[i] = 0;
                lowerBlocked[i] = true;  // Detención inmediata
            }
            else
            {
                lowerOnSamples[i] = 0;

                if (lowerOffSamples[i] < 3)
                    ++lowerOffSamples[i];

                if (lowerOffSamples[i] >= 3)
                    lowerBlocked[i] = false;
            }

            if (upperRaw)
            {
                upperOffSamples[i] = 0;
                upperBlocked[i] = true;  // Detención inmediata
            }
            else
            {
                if (upperOffSamples[i] < 3)
                    ++upperOffSamples[i];

                if (upperOffSamples[i] >= 3)
                    upperBlocked[i] = false;
            }

            lower_limit_active[i] = lowerBlocked[i];
            upper_limit_active[i] = upperBlocked[i];
        }
        /*
         * Referenciación automática.
         *
         * Cuando un cuerpo alcanza su sensor inferior,
         * conocemos una posición física de referencia.
         */
        for (uint8_t i = 0; i < ENCODER_COUNT; ++i)
        {
            if (lowerOnSamples[i] >= 3 && !encoder_referenced[i])
            {
                encoder_reference_offset[i] = encoder_position[i];
                encoder_referenced[i] = true;
            }
        }



        /*
         * ========================================================
         * ALTURA REAL INTERPOLADA
         * ========================================================
         *
         * La posición utilizada es relativa al homing y respeta
         * el sentido configurado para cada encoder.
         */
        for (uint8_t i = 0;
             i < ENCODER_COUNT;
             ++i)
        {
            float calibratedHeightMm =
                0.0f;

            if (encoder_referenced[i])
            {
                const int64_t relativePosition =
                    (
                        encoder_position[i] -
                        encoder_reference_offset[i]
                    ) *
                    body_control_config.encoder_direction[i];

                if (interpolateEncoderHeight(
                        i,
                        relativePosition,
                        calibratedHeightMm))
                {
                    encoder_height_mm[i] =
                        calibratedHeightMm;
                }
                else
                {
                    /*
                     * Sin dos puntos válidos o fuera del rango
                     * calibrado no informamos una altura ficticia.
                     */
                    encoder_height_mm[i] =
                        0.0f;
                }
            }
            else
            {
                encoder_height_mm[i] =
                    0.0f;
            }
        }
        /*
         * ========================================================
         * SUPERVISIÓN CONTINUA DE LOS LÍMITES
         * ========================================================
         *
         * Detiene una orden que ya estaba activa cuando el cuerpo
         * alcanza un sensor físico o un límite del encoder.
         *
         * El movimiento contrario permanece habilitado para poder
         * alejar el cuerpo del límite alcanzado.
         */
        for (uint8_t i = 0; i < ENCODER_COUNT; ++i)
        {
            const int16_t command =
                getBodyValveCommand(i);

            int64_t relativePosition =
                0;

            if (encoder_referenced[i])
            {
                relativePosition =
                    (
                        encoder_position[i] -
                        encoder_reference_offset[i]
                    ) *
                    body_control_config.encoder_direction[i];
            }

            const bool blockUp =
                upper_limit_active[i] ||
                (
                    encoder_referenced[i] &&
                    encoder_maximum_valid[i] &&
                    relativePosition >=
                        static_cast<int64_t>(
                            encoder_maximum_count[i]
                        )
                );

            const bool blockDown =
                lower_limit_active[i] ||
                (
                    encoder_referenced[i] &&
                    relativePosition <= 0
                );

            if (
                (command > 0 && blockUp) ||
                (command < 0 && blockDown)
            )
            {
                setBodyValveCommand(
                    i,
                    0
                );
            }
        }
        /*
         * ========================================================
         * SIMULACIÓN
         * ========================================================
         */
#else

        /*
         * Velocidad máxima simulada.
         *
         * command = +/-1000
         * equivale a aproximadamente 200 mm/s.
         */
        constexpr float SIM_MAX_SPEED_MM_S =
            200.0f;

        /*
         * Task_encoder corre cada 10 ms.
         */
        constexpr float SIM_DT_S =
            0.010f;


        for (uint8_t body = 0;
             body < ENCODER_COUNT;
             body++)
        {
            /*
             * Leer el comando que está generando
             * el controlador de válvulas.
             */
            int16_t command =
                valve_command[body].command;


            /*
             * Normalizar comando:
             *
             * +1000 -> +1.0
             *  +500 -> +0.5
             *     0 ->  0.0
             *  -500 -> -0.5
             * -1000 -> -1.0
             */
            float normalizedCommand =
                static_cast<float>(
                    command
                ) / 1000.0f;


            /*
             * Movimiento simulado durante
             * este ciclo de 10 ms.
             */
            float deltaMm =
                normalizedCommand *
                SIM_MAX_SPEED_MM_S *
                SIM_DT_S;


            /*
             * Actualizar altura simulada.
             */
            encoder_height_mm[body] +=
                deltaMm;


            /*
             * ====================================================
             * Límites del cuerpo
             * ====================================================
             */
            if (encoder_height_mm[body] <
                body_control_config
                    .min_height_mm[body])
            {
                encoder_height_mm[body] =
                    static_cast<float>(
                        body_control_config
                            .min_height_mm[body]
                    );
            }

            if (encoder_height_mm[body] >
                body_control_config
                    .max_height_mm[body])
            {
                encoder_height_mm[body] =
                    static_cast<float>(
                        body_control_config
                            .max_height_mm[body]
                    );
            }


            /*
             * ====================================================
             * Dirección simulada
             * ====================================================
             */
            if (deltaMm > 0.0f)
            {
                encoder_direction[body] = 1;
            }
            else if (deltaMm < 0.0f)
            {
                encoder_direction[body] = -1;
            }
            else
            {
                encoder_direction[body] = 0;
            }


            /*
             * Delta para diagnóstico.
             *
             * Ojo: como el movimiento por ciclo puede
             * ser menor a 1 mm, este valor puede quedar
             * en cero. La altura float sí se actualiza.
             */
            encoder_delta[body] =
                static_cast<int32_t>(
                    deltaMm
                );
        }

#endif


        /*
         * ========================================================
         * HEARTBEAT DE LA TAREA
         * ========================================================
         */
        TickType_t currentTick =
            xTaskGetTickCount();

        if ((currentTick -
             lastLedToggle) >=
            pdMS_TO_TICKS(500))
        {
            HAL_GPIO_TogglePin(
                Azul_GPIO_Port,
                Azul_Pin
            );

            lastLedToggle =
                currentTick;
        }


        /*
         * Actualización cada 10 ms.
         */
        vTaskDelay(
            pdMS_TO_TICKS(10)
        );
    }
}

void setBodyManualCommand(uint8_t body, int16_t command)
{
    if (body >= VALVE_COUNT)
    {
        return;
    }

    taskENTER_CRITICAL();

    ++body_control_generation[body];
    body_control_mode[body] = BODY_CONTROL_MANUAL;
    setBodyValveCommand(body, command);

    taskEXIT_CRITICAL();
}

static void applyAutomaticValveCommand(
    uint8_t body,
    int16_t command,
    uint32_t generation)
{
    taskENTER_CRITICAL();

    if (body_control_mode[body] == BODY_CONTROL_AUTO &&
        body_control_generation[body] == generation &&
        jetson_connection_ok)
    {
        setBodyValveCommand(body, command);
    }

    taskEXIT_CRITICAL();
}

void Task_height_control(void *taskParmPtr)
{
    (void)taskParmPtr;

    /*
     * Período del lazo de control.
     * Task_height_control se ejecuta cada 10 ms.
     */
    const float CONTROL_DT_S = 0.010f;
    /*
     * Comando solicitado por cada cuerpo antes
     * de aplicar gestión hidráulica.
     */
    int16_t requestedCommand[BODY_COUNT] =
    {
        0, 0, 0, 0, 0, 0
    };

    float absoluteError[BODY_COUNT] =
    {
        0.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 0.0f
    };

    /*
     * ========================================================
     * Estado interno PID por cuerpo
     * ========================================================
     */

    float integralError[BODY_COUNT] =
    {
        0.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 0.0f
    };

    /*
     * Estado integral anterior a cada actualizacion.
     */
    float previousIntegral[BODY_COUNT] = {};

    uint32_t cycleGeneration[BODY_COUNT] = {};
    uint32_t pidGeneration[BODY_COUNT] = {};


    bool integralUpdated[BODY_COUNT] = {};

    float previousHeight[BODY_COUNT] =
    {
        0.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 0.0f
    };

    bool pidInitialized[BODY_COUNT] =
    {
        false, false, false,
        false, false, false
    };

    TickType_t lastWakeTime =
        xTaskGetTickCount();

    const TickType_t controlPeriod =
        pdMS_TO_TICKS(10);

    while (1)
    {
        /*
         * ====================================================
         * ETAPA 1
         * Calcular comando solicitado de los 6 cuerpos.
         * ====================================================
         */
        for (uint8_t body = 0;
             body < BODY_COUNT;
             body++)
        {
            cycleGeneration[body] =
                body_control_generation[body];

            if (pidGeneration[body] != cycleGeneration[body])
            {
                integralError[body] = 0.0f;
                pidInitialized[body] = false;
                pidGeneration[body] = cycleGeneration[body];
            }

            requestedCommand[body] = 0;

            integralUpdated[body] = false;

            absoluteError[body] = 0.0f;

            /*
             * Solamente controlar automáticamente
             * los cuerpos que estén en AUTO.
             */
            if ((body_control_mode[body] ==
                    BODY_CONTROL_AUTO) &&
                jetson_connection_ok &&
                encoder_referenced[body] &&
                (body_control_config
                    .encoder_calibration_count[body] >= 2) &&
                (body_control_config
                    .encoder_calibration_count[body] <=
                        MAX_ENCODER_CALIBRATION_POINTS) &&
                ((body_faults[body] &
                    BODY_FAULT_NO_MOVEMENT) == 0))
            {
                float target =
                    static_cast<float>(
                        target_height_mm[body]
                    );

                float actual =
                    encoder_height_mm[body];

                float error =
                    target - actual;

                absoluteError[body] =
                    (error >= 0.0f)
                        ? error
                        : -error;

                int16_t command = 0;

                /*
                 * Valores de sintonía configurados
                 * desde Jetson.
                 */
                float kp =
                    body_control_config
                        .height_control_kp;

                float ki =
                    body_control_config
                        .height_control_ki;

                float kd =
                    body_control_config
                        .height_control_kd;

                float deadband =
                    body_control_config
                        .height_control_deadband_mm;


                /*
                 * ========================================================
                 * Banda muerta
                 * ========================================================
                 *
                 * Dentro de la banda muerta:
                 *
                 * - válvula en cero
                 * - integral reiniciada
                 * - derivativa reiniciada
                 *
                 * Evita que el controlador siga acumulando error
                 * cuando ya llegó al objetivo.
                 */
                if ((error <= deadband) &&
                    (error >= -deadband))
                {
                    command = 0;

                    integralError[body] =
                        0.0f;

                    previousHeight[body] =
                        actual;

                    pidInitialized[body] =
                        false;
                }
                else
                {
                    /*
                     * ====================================================
                     * Derivada
                     * ====================================================
                     */
                    float derivative = 0.0f;

                    if (pidInitialized[body])
                    {
                        derivative =
                            -(actual -
                              previousHeight[body]) /
                            CONTROL_DT_S;
                    }


                    /*
                     * ====================================================
                     * Integral candidata
                     * ====================================================
                     */
                    /*
                     * Si Ki esta deshabilitado, no acumular
                     * error integral.
                     */
                    if (ki <= 0.0f)
                    {
                        integralError[body] = 0.0f;
                    }

                    previousIntegral[body] =
                        integralError[body];

                    float candidateIntegral =
                        (ki > 0.0f)
                            ? integralError[body] +
                                error * CONTROL_DT_S
                            : 0.0f;


                    /*
                     * Calcular salida candidata.
                     */
                    float candidateOutput =
                        kp * error +
                        ki * candidateIntegral +
                        kd * derivative;


                    /*
                     * ====================================================
                     * Anti-windup
                     * ====================================================
                     *
                     * Si la salida ya está saturada y el error
                     * pretende saturarla todavía más, no seguimos
                     * acumulando integral.
                     */
                    bool saturatingPositive =
                        (candidateOutput > 1000.0f) &&
                        (error > 0.0f);

                    bool saturatingNegative =
                        (candidateOutput < -1000.0f) &&
                        (error < 0.0f);

                    if (!saturatingPositive &&
                        !saturatingNegative)
                    {
                        integralError[body] =
                            candidateIntegral;

                        integralUpdated[body] =
                            (ki > 0.0f);
                    }


                    /*
                     * Salida PID definitiva.
                     */
                    float output =
                        kp * error +
                        ki * integralError[body] +
                        kd * derivative;


                    /*
                     * Saturación del comando de válvula.
                     */
                    if (output > 1000.0f)
                    {
                        output = 1000.0f;
                    }
                    else if (output < -1000.0f)
                    {
                        output = -1000.0f;
                    }


                    command =
                        static_cast<int16_t>(
                            output
                        );


                    previousHeight[body] =
                        actual;

                    pidInitialized[body] =
                        true;
                }




                /*
                 * ====================================================
                 * Compensación hidráulica individual por cuerpo
                 * ====================================================
                 *
                 * Se aplica después del PID y antes de la
                 * gestión hidráulica compartida.
                 *
                 * command > 0 : subida
                 * command < 0 : bajada
                 */
                if (command > 0)
                {
                    int32_t compensatedCommand =
                        static_cast<int32_t>(command) *
                        static_cast<int32_t>(
                            100 +
                            body_control_config
                                .height_up_compensation_percent[body]
                        );

                    compensatedCommand /= 100;

                    if (compensatedCommand > 1000)
                    {
                        compensatedCommand = 1000;
                    }

                    command =
                        static_cast<int16_t>(
                            compensatedCommand
                        );
                }
                else if (command < 0)
                {
                    int32_t compensatedCommand =
                        static_cast<int32_t>(command) *
                        static_cast<int32_t>(
                            100 +
                            body_control_config
                                .height_down_compensation_percent[body]
                        );

                    compensatedCommand /= 100;

                    if (compensatedCommand < -1000)
                    {
                        compensatedCommand = -1000;
                    }

                    command =
                        static_cast<int16_t>(
                            compensatedCommand
                        );
                }


                /*
                 * ====================================================
                 * Compensacion de corriente minima por cuerpo
                 * ====================================================
                 *
                 * Se aplica despues de la compensacion porcentual
                 * y antes de la distribucion hidraulica.
                 *
                 * command = 0 siempre permanece en 0.
                 *
                 * Escala provisional:
                 * 1000 unidades de comando = 3000 mA.
                 *
                 * Habilitar solamente despues de validar el Axiomatic
                 * y las caracteristicas electricas de las valvulas.
                 */

#if SIMULATE_HEIGHT_CONTROL == 0

                constexpr bool minimumCurrentCompensationEnabled =
                    true;

                constexpr uint32_t fullScaleCurrentMa =
                    3000U;

                if (minimumCurrentCompensationEnabled &&
                    command != 0)
                {
                    const uint16_t minimumCurrentMa =
                        (command > 0)
                            ? body_control_config
                                .height_up_minimum_current_ma[body]
                            : body_control_config
                                .height_down_minimum_current_ma[body];

                    if (minimumCurrentMa > 0U &&
                        minimumCurrentMa < fullScaleCurrentMa)
                    {
                        const uint32_t minimumCommand =
                            (
                                static_cast<uint32_t>(
                                    minimumCurrentMa
                                ) * 1000U +
                                fullScaleCurrentMa / 2U
                            ) / fullScaleCurrentMa;

                        const uint32_t magnitude =
                            static_cast<uint32_t>(
                                (command > 0)
                                    ? command
                                    : -command
                            );

                        const uint32_t compensatedMagnitude =
                            minimumCommand +
                            (
                                (1000U - minimumCommand) *
                                magnitude
                            ) / 1000U;

                        command =
                            (command > 0)
                                ? static_cast<int16_t>(
                                    compensatedMagnitude
                                )
                                : -static_cast<int16_t>(
                                    compensatedMagnitude
                                );
                    }
                }

#endif

                requestedCommand[body] =
                    command;

            }
            else
            {
                integralError[body] =
                    0.0f;

                previousHeight[body] =
                    0.0f;

                pidInitialized[body] =
                    false;
            }
        }


        /*
         * ====================================================
         * ETAPA 2
         * Aplicar comandos.
         * ====================================================
         *
         * Modo NORMAL:
         *
         * No existe ningún tipo de limitación,
         * prioridad ni reparto hidráulico.
         *
         * El comando calculado se envía tal como está.
         */
        if (body_control_config
                .hydraulic_management_mode == 0)
        {
            for (uint8_t body = 0;
                 body < BODY_COUNT;
                 body++)
            {
                if (body_control_mode[body] ==
                    BODY_CONTROL_AUTO)
                {
                    applyAutomaticValveCommand(
                        body,
                        requestedCommand[body],
                        cycleGeneration[body]
                    );
                }
            }
        }


        /*
         * ====================================================
         * Modo BÁSICO
         * ====================================================
         *
         * Todavía no implementado.
         *
         * Mientras tanto se comporta igual que NORMAL.
         */
        else
        {
            /*
             * ====================================================
             * MODO BÁSICO
             * ====================================================
             *
             * Las demandas fuertes con mayor error tienen
             * prioridad.
             */

            bool highDemandAllowed[BODY_COUNT] =
            {
                false, false, false,
                false, false, false
            };

            uint8_t highDemandCount = 0;

            for (uint8_t body = 0;
                 body < BODY_COUNT;
                 body++)
            {
                if (body_control_mode[body] !=
                    BODY_CONTROL_AUTO)
                {
                    continue;
                }

                int16_t command =
                    requestedCommand[body];


                if ((command > 0) &&
                    (command >=
                        body_control_config
                            .hydraulic_high_command_threshold))
                {
                    highDemandCount++;
                }
            }


            /*
             * Porcentaje dinámico para cuerpos secundarios.
             *
             * Cuantos más cuerpos demanden hidráulica,
             * mayor será la reducción.
             */
            uint8_t secondaryPercent = 100;

            uint8_t maxHighDemand =
                body_control_config
                    .hydraulic_max_high_demand_bodies;

            if (highDemandCount > maxHighDemand)
            {
                uint8_t excessBodies =
                    highDemandCount -
                    maxHighDemand;

                uint8_t possibleExcess =
                    BODY_COUNT -
                    maxHighDemand;

                uint8_t minimumPercent =
                    body_control_config
                        .hydraulic_secondary_percent;

                if (possibleExcess > 0)
                {
                    uint16_t reductionRange =
                        100 -
                        minimumPercent;

                    uint16_t reduction =
                        reductionRange *
                        excessBodies;

                    reduction /=
                        possibleExcess;

                    secondaryPercent =
                        static_cast<uint8_t>(
                            100 - reduction
                        );

                    if (secondaryPercent <
                        minimumPercent)
                    {
                        secondaryPercent =
                            minimumPercent;
                    }
                }
            }


            /*
             * Seleccionar los cuerpos de mayor prioridad.
             */
            for (uint8_t slot = 0;
                 slot <
                     body_control_config
                         .hydraulic_max_high_demand_bodies;
                 slot++)
            {
                int8_t bestBody = -1;

                float bestError = -1.0f;


                for (uint8_t body = 0;
                     body < BODY_COUNT;
                     body++)
                {
                    if (highDemandAllowed[body])
                    {
                        continue;
                    }


                    int16_t command =
                        requestedCommand[body];



                    /*
                     * Solamente consideramos demandas fuertes.
                     */
                    if ((command <= 0) ||
                        (command <
                            body_control_config
                                .hydraulic_high_command_threshold))
                    {
                        continue;
                    }


                    /*
                     * Prioridad:
                     * mayor error de altura.
                     */
                    if (absoluteError[body] >
                        bestError)
                    {
                        bestError =
                            absoluteError[body];

                        bestBody =
                            static_cast<int8_t>(
                                body
                            );
                    }
                }


                /*
                 * No quedan más demandas fuertes.
                 */
                if (bestBody < 0)
                {
                    break;
                }


                highDemandAllowed[
                    static_cast<uint8_t>(
                        bestBody
                    )
                ] = true;
            }


            /*
             * Aplicar comandos finales.
             */
            for (uint8_t body = 0;
                 body < BODY_COUNT;
                 body++)
            {
                if (body_control_mode[body] !=
                    BODY_CONTROL_AUTO)
                {
                    continue;
                }


                int16_t command =
                    requestedCommand[body];



                /*
                 * Si es una demanda fuerte y no quedó
                 * entre las prioritarias, reducirla.
                 */
                if ((command > 0) &&
                    (command >=
                        body_control_config
                            .hydraulic_high_command_threshold) &&
                    !highDemandAllowed[body])
                {
                    int32_t reducedCommand =
                        static_cast<int32_t>(
                            command
                        ) *
                        static_cast<int32_t>(
                        		secondaryPercent
                        );

                    reducedCommand /= 100;


                    command =
                        static_cast<int16_t>(
                            reducedCommand
                        );
                }


                applyAutomaticValveCommand(
                    body,
                    command,
                    cycleGeneration[body]
                );
            }
        }


        /*
         * ====================================================
         * ETAPA 3
         * Anti-windup por limitaciones externas al PID.
         * ====================================================
         */
        for (uint8_t body = 0;
             body < BODY_COUNT;
             body++)
        {
            if (!integralUpdated[body] ||
                body_control_mode[body] != BODY_CONTROL_AUTO)
            {
                continue;
            }

            const int16_t requested =
                requestedCommand[body];

            const int16_t applied =
                valve_command[body].command;

            const float integralDelta =
                integralError[body] -
                previousIntegral[body];

            const bool limitedPositive =
                (requested > 0) &&
                (applied < requested) &&
                (integralDelta > 0.0f);

            const bool limitedNegative =
                (requested < 0) &&
                (applied > requested) &&
                (integralDelta < 0.0f);

            if (limitedPositive || limitedNegative)
            {
                integralError[body] =
                    previousIntegral[body];
            }
        }


        /*
         * Control a 100 Hz.
         */
        vTaskDelayUntil(
            &lastWakeTime,
            controlPeriod
        );
    }
}


void Task_body_fault_monitor(void *taskParmPtr)
{
    (void)taskParmPtr;

    float referenceHeight[BODY_COUNT] =
    {
        0.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 0.0f
    };

    TickType_t movementStartTick[BODY_COUNT] =
    {
        0, 0, 0, 0, 0, 0
    };

    bool monitoring[BODY_COUNT] =
    {
        false, false, false,
        false, false, false
    };

    int8_t previousDirection[BODY_COUNT] =
    {
        0, 0, 0, 0, 0, 0
    };

    while (1)
    {
        TickType_t now =
            xTaskGetTickCount();


        for (uint8_t body = 0;
             body < BODY_COUNT;
             body++)
        {
            /*
             * Timeout individual de consigna AUTO.
             *
             * Todavía usamos TARGET_TIMEOUT fijo.
             * Lo cambiaremos en el próximo paso.
             */
            taskENTER_CRITICAL();

            if (body_control_mode[body] ==
                BODY_CONTROL_AUTO)
            {
            	TickType_t lastTargetTick =
            	    target_last_update_tick[body];

            	TickType_t targetNow =
            	    xTaskGetTickCount();

            	TickType_t targetElapsed =
            	    targetNow -
            	    lastTargetTick;

                if (targetElapsed >=
                    pdMS_TO_TICKS(
                        body_control_config.target_timeout_ms
                    ))
                {
                	target_timeout_elapsed_debug[body] =
                	    targetElapsed;

                	body_faults[body] |=
                        BODY_FAULT_TARGET_TIMEOUT;

                    setBodyManualCommand(body, 0);

                    monitoring[body] =
                        false;

                    previousDirection[body] =
                        0;

                    taskEXIT_CRITICAL();
                    continue;
                }
            }

            taskEXIT_CRITICAL();

            int16_t command =
                valve_command[body].command;


            /*
             * Determinar si realmente estamos
             * ordenando movimiento.
             *
             * AHORA usa configuración runtime.
             */
            bool movementRequested =
                (command >=
                    body_control_config
                        .move_command_threshold)
                ||
                (command <=
                    -body_control_config
                        .move_command_threshold);


            if (!movementRequested)
            {
                /*
                 * Si la válvula está quieta,
                 * NO es falla que el cuerpo
                 * tampoco se mueva.
                 */
                monitoring[body] =
                    false;

                previousDirection[body] =
                    0;

                continue;
            }


            int8_t commandDirection =
                (command > 0)
                    ? 1
                    : -1;


            /*
             * Comenzó una nueva orden de movimiento
             * o cambió el sentido.
             */
            if (!monitoring[body] ||
                commandDirection !=
                    previousDirection[body])
            {
                referenceHeight[body] =
                    encoder_height_mm[body];

                movementStartTick[body] =
                    now;

                previousDirection[body] =
                    commandDirection;

                monitoring[body] =
                    true;

                continue;
            }


            /*
             * Calcular cuánto se movió
             * desde la última referencia.
             */
            float movement =
                encoder_height_mm[body] -
                referenceHeight[body];

            if (movement < 0.0f)
            {
                movement =
                    -movement;
            }


            /*
             * Hubo movimiento suficiente.
             *
             * AHORA usa configuración runtime.
             */
            if (movement >=
                body_control_config
                    .min_body_movement_mm)
            {
                referenceHeight[body] =
                    encoder_height_mm[body];

                movementStartTick[body] =
                    now;

                continue;
            }


            /*
             * Hay una orden significativa de movimiento,
             * pero el encoder sigue prácticamente quieto.
             *
             * AHORA usa timeout configurable.
             */
            if ((now -
                 movementStartTick[body]) >=
                pdMS_TO_TICKS(
                    body_control_config
                        .no_movement_timeout_ms
                ))
            {
                body_faults[body] |=
                    BODY_FAULT_NO_MOVEMENT;

                /*
                 * Seguridad:
                 * detener solamente el cuerpo afectado.
                 */
                setBodyValveCommand(
                    body,
                    0
                );

                monitoring[body] =
                    false;

                previousDirection[body] =
                    0;
            }
        }


        /*
         * Supervisión a 50 Hz.
         */
        vTaskDelay(
            pdMS_TO_TICKS(20)
        );
    }
}

namespace
{
class ValveCriticalGuard
{
public:
    ValveCriticalGuard()
    {
        taskENTER_CRITICAL();
    }

    ~ValveCriticalGuard()
    {
        taskEXIT_CRITICAL();
    }

    ValveCriticalGuard(const ValveCriticalGuard&) = delete;
    ValveCriticalGuard& operator=(const ValveCriticalGuard&) = delete;
};
}

void setBodyValveCommand(
    uint8_t body,
    int16_t command)
{
    ValveCriticalGuard guard;
    /*
     * body:
     * 0 = cuerpo 1
     * ...
     * 5 = cuerpo 6
     *
     * command:
     * -1000 = bajar máximo
     *     0 = detener
     * +1000 = subir máximo
     */

    if (body >= VALVE_COUNT)
    {
        return;
    }

    /*
     * Cuerpos 1, 2 y 3 sin control hidráulico.
     * No conservar comandos de movimiento.
     */
    if (body < 3)
    {
        command = 0;
    }

    /*
     * ========================================================
     * HABILITACIÓN INDIVIDUAL DEL CUERPO
     * ========================================================
     *
     * Un cuerpo deshabilitado nunca puede recibir una orden
     * distinta de cero.
     *
     * La orden 0 siempre se permite porque representa
     * una condición segura de parada.
     */
    if (!body_control_config.body_enabled[body] &&
        command != 0)
    {
        command = 0;
    }

    /*
     * Fallas críticas que bloquean movimiento.
     *
     * command = 0 siempre se permite para
     * poder detener el cuerpo.
     */
    const uint32_t blockingFaults =
        BODY_FAULT_NO_MOVEMENT |
        BODY_FAULT_TARGET_TIMEOUT;

    if ((body_faults[body] & blockingFaults) != 0 &&
        command != 0)
    {
        command = 0;
    }

    /*
     * ========================================================
     * PROTECCIÓN POR SENSORES DE LÍMITE
     * ========================================================
     *
     * Sensor superior activo:
     *     bloquea SUBIR, pero permite BAJAR.
     *
     * Sensor inferior activo:
     *     bloquea BAJAR, pero permite SUBIR.
     *
     * De esta forma el cuerpo siempre puede alejarse
     * del final de carrera que se encuentra activo.
     */

#if SIMULATE_HEIGHT_CONTROL == 0

    /*
     * Protección mediante los sensores físicos.
     */
    if (upper_limit_active[body] &&
        command > 0)
    {
        command = 0;
    }

    if (lower_limit_active[body] &&
        command < 0)
    {
        command = 0;
    }

    /*
     * Protección redundante mediante el encoder.
     *
     * Solo se aplica después de completar el homing,
     * porque recién entonces existe una referencia válida.
     */
    if (encoder_referenced[body])
    {
        const int64_t relativePosition =
            (
                encoder_position[body] -
                encoder_reference_offset[body]
            ) *
            body_control_config.encoder_direction[body];

        /*
         * Cero del encoder:
         * impide continuar bajando.
         */
        if (relativePosition <= 0 &&
            command < 0)
        {
            command = 0;
        }

        /*
         * Máximo calibrado:
         * impide continuar subiendo.
         */
        if (encoder_maximum_valid[body] &&
            relativePosition >=
                static_cast<int64_t>(
                    encoder_maximum_count[body]
                ) &&
            command > 0)
        {
            command = 0;
        }
    }

#endif

    /*
     * Limitar al rango válido.
     */
    if (command > 1000)
    {
        command = 1000;
    }
    else if (command < -1000)
    {
        command = -1000;
    }


    /*
     * ========================================================
     * Guardar siempre el comando.
     * ========================================================
     *
     * Esto se usa tanto en hardware real como
     * en simulación.
     *
     * Task_encoder utiliza este valor para
     * simular el movimiento.
     */
    valve_command[body].command =
        command;

    valve_command[body].enabled =
        (command != 0);


    /*
     * ========================================================
     * MODO SIMULACIÓN
     * ========================================================
     *
     * No tocar físicamente las salidas CAN/Axiomatic.
     */
#if SIMULATE_HEIGHT_CONTROL == 1

    return;

#else

    /*
     * ========================================================
     * HARDWARE REAL
     * ========================================================
     */

    /*
     * Cada cuerpo usa dos salidas:
     *
     * cuerpo 0 -> salidas globales 0 y 1
     * cuerpo 1 -> salidas globales 2 y 3
     * cuerpo 2 -> salidas globales 4 y 5
     * ...
     */
    /*
     * Mapeo AX020800:
     * Cuerpo 4 -> OUT1 / OUT2
     * Cuerpo 5 -> OUT3 / OUT4
     * Cuerpo 6 -> OUT5 / OUT6
     *
     * Cuerpos 1, 2 y 3 sin salidas.
     */
    if (body < 3)
    {
        return;
    }

    uint8_t globalOutputUp =
        (body - 3) * 2;

    uint8_t globalOutputDown =
        globalOutputUp + 1;


    /*
     * AX020800:
     *
     * Un único módulo de 8 salidas.
     *
     * cuerpo 0 -> OUT1 / OUT2
     * cuerpo 1 -> OUT3 / OUT4
     * cuerpo 2 -> OUT5 / OUT6
     *
     * OUT7 / OUT8 quedan disponibles.
     */
    uint8_t moduleUp =
        0;

    uint8_t outputUp =
        globalOutputUp;

    uint8_t moduleDown =
        0;

    uint8_t outputDown =
        globalOutputDown;


    /*
     * Seguridad:
     * primero apagar ambas bobinas.
     */
    valveModules[moduleUp]->setOutput(
        outputUp,
        0
    );

    valveModules[moduleDown]->setOutput(
        outputDown,
        0
    );


    /*
     * Aplicar una única dirección.
     */
    if (command > 0)
    {
        /*
         * SUBIR
         */
        valveModules[moduleUp]->setOutput(
            outputUp,
            static_cast<uint16_t>(
                command
            )
        );
    }
    else if (command < 0)
    {
        /*
         * BAJAR
         */
        valveModules[moduleDown]->setOutput(
            outputDown,
            static_cast<uint16_t>(
                -command
            )
        );
    }

#endif
}

int16_t getBodyValveCommand(uint8_t body)
{
    if (body >= VALVE_COUNT)
    {
        return 0;
    }

    return valve_command[body].command;
}


/*
 * Solicitud global J1939 Address Claimed.
 *
 * PGN Request: 0xEA00
 * PGN solicitado: 0xEE00
 * Dirección de origen: 0xFE (NULL)
 * Destino: 0xFF (global)
 *
 * Solo para descubrimiento de dispositivos.
 */
/*
 * ========================================================
 * J1939 - Address Claimed de la STM32
 * PGN 0xEE00 - Dirección preferida 0x21
 * ========================================================
 *
 * Función preparada, todavía sin llamadas.
 * El NAME debe configurarse antes de utilizarla.
 */
/*
 * ========================================================
 * J1939 - NAME de desarrollo para Hagie
 * ========================================================
 *
 * Identidad provisional.
 * NO utilizar para reclamar direcciones en producción
 * sin definir un código de fabricante apropiado.
 */
static uint64_t buildSTM32J1939Name()
{
    const uint32_t uid0 = HAL_GetUIDw0();
    const uint32_t uid1 = HAL_GetUIDw1();
    const uint32_t uid2 = HAL_GetUIDw2();

    /*
     * Mezclar las tres palabras del UID.
     * El resultado se limita a los 21 bits
     * disponibles para Identity Number.
     */
    const uint32_t identity =
        (uid0 ^ uid1 ^ uid2) & 0x1FFFFFUL;

    /*
     * NAME provisional de laboratorio.
     * Manufacturer Code = 0 (marcador provisional).
     *
     * No constituye una identidad J1939
     * registrada ni garantiza unicidad global.
     */
    constexpr uint64_t manufacturer = 0;
    constexpr uint64_t ecuInstance = 0;
    constexpr uint64_t functionInstance = 0;
    constexpr uint64_t function = 0;
    constexpr uint64_t vehicleSystem = 0;
    constexpr uint64_t vehicleSystemInstance = 0;
    constexpr uint64_t industryGroup = 2;

    uint64_t name = 0;

    name |= uint64_t(identity);
    name |= manufacturer << 21;
    name |= ecuInstance << 32;
    name |= functionInstance << 35;
    name |= function << 40;
    name |= vehicleSystem << 49;
    name |= vehicleSystemInstance << 56;
    name |= industryGroup << 60;

    /*
     * Arbitrary Address Capable = 0.
     * Hagie utiliza únicamente 0x21.
     */
    return name;
}

/*
 * Actualización del estado J1939 de la STM32.
 *
 * La transición a CLAIMED solamente es posible
 * después de iniciar correctamente CLAIMING.
 */
static void updateSTM32J1939AddressState(
    TickType_t currentTick)
{
    if (stm32J1939AddressState !=
        J1939AddressState::CLAIMING)
    {
        return;
    }

    if ((currentTick - stm32J1939ClaimTick) >=
        pdMS_TO_TICKS(250))
    {
        stm32J1939AddressState =
            J1939AddressState::CLAIMED;
    }
}

static HAL_StatusTypeDef sendSTM32J1939AddressClaim()
{
    if (stm32J1939Name == 0)
    {
        return HAL_ERROR;
    }

    CAN_TxHeaderTypeDef header = {};

    header.ExtId =
        0x18EEFF00UL |
        STM32_J1939_PREFERRED_ADDRESS;

    header.IDE = CAN_ID_EXT;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8;
    header.TransmitGlobalTime = DISABLE;

    uint8_t data[8] = {};

    for (uint8_t i = 0; i < 8; i++)
    {
        data[i] = static_cast<uint8_t>(
            (stm32J1939Name >> (8 * i)) & 0xFF);
    }

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0)
    {
        return HAL_BUSY;
    }

    uint32_t mailbox = 0;

    return HAL_CAN_AddTxMessage(
        &hcan1,
        &header,
        data,
        &mailbox);
}

static HAL_StatusTypeDef requestJ1939AddressClaim()
{
    CAN_TxHeaderTypeDef header = {};

    header.ExtId = 0x18EAFFFEUL;
    header.IDE = CAN_ID_EXT;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 3;
    header.TransmitGlobalTime = DISABLE;

    uint8_t data[3] =
    {
        0x00,
        0xEE,
        0x00
    };

    uint32_t mailbox = 0;

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0)
    {
        return HAL_BUSY;
    }

    return HAL_CAN_AddTxMessage(
        &hcan1,
        &header,
        data,
        &mailbox
    );
}

void Task_can1_axiomatic_tx(void *taskParmPtr)
{
    (void)taskParmPtr;

    /*
     * Comenzar siempre con las doce
     * salidas desactivadas.
     */

    for (uint8_t i = 0; i < VALVE_MODULE_COUNT; i++)
    {
        valveModules[i]->disableAll();
    }
    for (uint8_t body = 0; body < VALVE_COUNT; body++)
    {
        setBodyValveCommand(body, 0);
    }

    /*
     * Reclamar dirección J1939 de la STM32.
     * Mantener bloqueada la transmisión operativa
     * hasta completar el reclamo.
     */
    if (sendSTM32J1939AddressClaim() == HAL_OK)
    {
        stm32J1939ClaimTick = xTaskGetTickCount();
        stm32J1939AddressState =
            J1939AddressState::CLAIMING;
    }

    TickType_t lastLedToggle = xTaskGetTickCount();

    TickType_t lastAddressClaimRequest =
        xTaskGetTickCount() - pdMS_TO_TICKS(2000);

    while (1)
    {
        TickType_t currentTick = xTaskGetTickCount();
        updateAxiomaticCount(currentTick);

        /*
         * Actualizar el estado de la dirección
         * J1939 de la STM32.
         */
        updateSTM32J1939AddressState(currentTick);

        /*
         * Solicitar identificación J1939 cada 2 segundos
         * mientras no haya módulos detectados.
         */
        if ((currentTick - lastAddressClaimRequest) >=
                pdMS_TO_TICKS(2000))
        {
            if (requestJ1939AddressClaim() == HAL_OK)
            {
                lastAddressClaimRequest = currentTick;
            }
        }

        /*
         * Watchdog de comunicación con la Jetson.
         *
         * Solamente se controla después de haber recibido
         * al menos un paquete válido.
         */
        taskENTER_CRITICAL();

        if (jetson_connection_ok)
        {
            TickType_t elapsed =
                xTaskGetTickCount() - jetson_last_valid_packet_tick;

            if (elapsed > jetson_max_packet_gap)
            {
                jetson_max_packet_gap = elapsed;
            }

            if (elapsed >= JETSON_WATCHDOG_TIMEOUT)
            {  jetson_watchdog_trip_count++;
               jetson_last_watchdog_elapsed = elapsed;
                /*
                 * Se perdió la comunicación:
                 * detener los seis cuerpos.
                 */
                for (uint8_t body = 0;
                     body < VALVE_COUNT;
                     body++)
                {
                    /*
                     * Cancelar AUTO ante pérdida
                     * de comunicación con Jetson.
                     */
                    setBodyManualCommand(body, 0);
                }

                /*
                 * Evita ejecutar continuamente el apagado.
                 * Un nuevo paquete válido volverá a ponerla
                 * en true desde protocol.cpp.
                 */
                jetson_connection_ok = false;

                system_faults |= SYSTEM_FAULT_JETSON_TIMEOUT;



                HAL_GPIO_WritePin(
                    Amarillo_GPIO_Port,
                    Amarillo_Pin,
                    GPIO_PIN_RESET
                );

            }
        }

        taskEXIT_CRITICAL();

        /*
         * Transmitir por CAN1 las órdenes actuales
         * hacia los tres módulos Axiomatic.
         */
#if SIMULATE_HEIGHT_CONTROL == 0 && ENABLE_CAN1 && ENABLE_VALVE_CAN_TX

		for (uint8_t i = 0;
			 i < VALVE_MODULE_COUNT;
			 i++)
		{
			/*
			 * Seguridad J1939:
			 * no transmitir órdenes operativas
			 * sin dirección CAN confirmada.
			 */
			if (!stm32J1939CanTransmit())
			{
				continue;
			}

			/*
			 * Seguridad: sin comunicación con Jetson,
			 * mantener todas las salidas en cero.
			 */
			if (!jetson_connection_ok)
			{
				valveModules[i]->disableAll();
			}


            if (i == 0)
            {
                ax020800_out1_debug =
                    valveModules[i]->getOutput(0);

                ax020800_out2_debug =
                    valveModules[i]->getOutput(1);
            }

HAL_StatusTypeDef status =
				valveModules[i]->send();

            if (status == HAL_OK)
            {
                ax020800_tx_count++;
            }
            else
            {
                ax020800_tx_errors++;
                system_faults |= SYSTEM_FAULT_CAN;
            }
		}

		#endif
        /*
         * Heartbeat de la tarea CAN1.
         *
         * Si este LED deja de titilar,
         * significa que la tarea dejó
         * de ejecutarse.
         */


        if ((currentTick - lastLedToggle) >= pdMS_TO_TICKS(1000))
        {
            HAL_GPIO_TogglePin(Rojo_GPIO_Port, Rojo_Pin);
            lastLedToggle = currentTick;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void Task_can1_axiomatic_rx(void *taskParmPtr)
{
    (void)taskParmPtr;

    CanRxFrame_t frame;

    while (1)
    {
        /*
         * La tarea queda bloqueada hasta que llegue
         * un mensaje por CAN1.
         */
        if (xQueueReceive(
                AxiomaticRxQueueHandle,
                &frame,
                portMAX_DELAY) == pdPASS)
        {
        	/*
        	 * Las tramas J1939 usan identificador extendido.
        	 * El driver de IMU decidirá internamente
        	 * si el mensaje pertenece al AX060900.
        	 */
        	if (frame.header.IDE == CAN_ID_EXT)
        	{
                can_rx_count++;
                can_last_id = frame.header.ExtId;

                /*
                 * Diagnóstico AX020800.
                 * Dirección J1939: 0x80.
                 */
                if ((frame.header.ExtId & 0xFF) == 0x80)
                {
                    ax020800_rx_count++;
                    ax020800_last_rx_tick = xTaskGetTickCount();
                }

                uint32_t id = frame.header.ExtId;
                uint32_t pf = (id >> 16) & 0xFF;
                uint32_t ps = (id >> 8) & 0xFF;
                uint32_t dp = (id >> 24) & 0x01;

                can_last_pgn = (dp << 16) | (pf << 8);

                if (pf >= 240)
                    can_last_pgn |= ps;

                if (can_last_pgn == 0xEE00 &&
                    frame.header.DLC == 8)
                {
                    can_address_claim_count++;
                    can_address_claim_id = frame.header.ExtId;

                    uint64_t name = 0;

                    for (uint8_t i = 0; i < 8; i++)
                    {
                        name |=
                            static_cast<uint64_t>(frame.data[i])
                            << (8 * i);
                    }

                    can_address_claim_name = name;
                }

                /*
                 * AX020800 - Corrientes de salidas 1 y 2.
                 * PGN 0xFF01, SA 0x80.
                 *
                 * Dos señales de 16 bits.
                 * Orden de bytes pendiente de validación.
                 */
                if ((id & 0xFF) == 0x80 &&
                    can_last_pgn == 0xFF01 &&
                    frame.header.DLC == 8)
                {
                    ax020800_current_1_raw =
                        static_cast<uint16_t>(frame.data[0]) |
                        (static_cast<uint16_t>(frame.data[1]) << 8);

                    ax020800_current_2_raw =
                        static_cast<uint16_t>(frame.data[2]) |
                        (static_cast<uint16_t>(frame.data[3]) << 8);

                    ax020800_current_3_raw =
                        static_cast<uint16_t>(frame.data[4]) |
                        (static_cast<uint16_t>(frame.data[5]) << 8);

                    ax020800_current_4_raw =
                        static_cast<uint16_t>(frame.data[6]) |
                        (static_cast<uint16_t>(frame.data[7]) << 8);

                    ax020800_current_rx_count++;
                    ax020800_current_last_tick = xTaskGetTickCount();
                }

                // AX020800 - Corrientes OUT 5 y OUT 6.
                // PGN 0xFF02, SA 0x80.
                if ((id & 0xFF) == 0x80 &&
                    can_last_pgn == 0xFF02 &&
                    frame.header.DLC == 8)
                {
                    ax020800_current_5_raw =
                        static_cast<uint16_t>(frame.data[0]) |
                        (static_cast<uint16_t>(frame.data[1]) << 8);

                    ax020800_current_6_raw =
                        static_cast<uint16_t>(frame.data[2]) |
                        (static_cast<uint16_t>(frame.data[3]) << 8);

                    ax020800_current_ff02_rx_count++;
                    ax020800_current_ff02_last_tick =
                        xTaskGetTickCount();
                }

                registerAxiomaticFrame(
                    can_last_pgn,
                    static_cast<uint8_t>(id & 0xFF),
                    frame.data,
                    frame.header.DLC
                );

            /*
             * Detectar solicitudes de Address Claim.
             */
            monitorJ1939AddressRequest(
                can_last_pgn,
                static_cast<uint8_t>(id & 0xFF),
                static_cast<uint8_t>((id >> 8) & 0xFF),
                frame.data,
                frame.header.DLC);


            monitorJ1939AddressClaim(
                can_last_pgn,
                static_cast<uint8_t>(id & 0xFF),
                frame.data,
                frame.header.DLC);


                if (can_last_pgn == 0xF013)
                {
                    can_rx_f013++;
                }

                if (can_last_pgn == 0xF029)
                {
                    can_rx_f029++;
                }

                imuCan.processMessage(
                    frame.header.ExtId,
                    frame.data,
                    frame.header.DLC
                );
        	}
        }
    }
}

void Task_imu_watchdog(void *taskParmPtr)
{
    (void)taskParmPtr;

    while (1)
    {
        if (imu_state.valid)
        {
            TickType_t now =
                xTaskGetTickCount();

            TickType_t elapsed =
                now -
                static_cast<TickType_t>(
                    imu_state.timestamp_ms
                );

            if (elapsed >= IMU_TIMEOUT)
            {
                /*
                 * La IMU dejó de actualizarse.
                 * Los valores quedan almacenados
                 * solamente para diagnóstico,
                 * pero ya no deben utilizarse.
                 */
                imu_state.valid = false;
                system_faults |= SYSTEM_FAULT_IMU_TIMEOUT;
            }
        }

        /*
         * No hace falta revisar esto muy rápido.
         */
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    /*
     * Recepción desde los módulos Axiomatic por CAN1.
     */
    if (hcan->Instance == CAN1)
    {
        CanRxFrame_t frame;

        if (HAL_CAN_GetRxMessage(
                hcan,
                CAN_RX_FIFO0,
                &frame.header,
                frame.data) == HAL_OK)
        {
            /*
             * Durante el arranque puede llegar una trama
             * antes de que la cola haya sido creada.
             */
            if (AxiomaticRxQueueHandle != NULL)
            {
                if (xQueueSendFromISR(
                        AxiomaticRxQueueHandle,
                        &frame,
                        &xHigherPriorityTaskWoken) != pdPASS)
                {
                    /*
                     * La cola está llena.
                     * La trama se descarta y se registra.
                     */
                	axiomatic_rx_dropped++;
                }
            }
        }
    }




    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        jetson_uart_error_count++;


        system_faults |= SYSTEM_FAULT_UART_RX;

        /*
         * Detener la recepción DMA actual.
         */
        HAL_UART_DMAStop(huart);

        /*
         * Limpiar errores UART.
         */
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_PEFLAG(huart);

        /*
         * Reiniciar recepción DMA + IDLE.
         */
        if (HAL_UARTEx_ReceiveToIdle_DMA(
                &huart3,
                jetson_dma_rx_buffer,
                JETSON_DMA_RX_BUFFER_SIZE) == HAL_OK)
        {
            /*
             * No queremos interrupción
             * de Half Transfer.
             */
            __HAL_DMA_DISABLE_IT(
                huart3.hdmarx,
                DMA_IT_HT
            );
        }
    }
}


void Task_jetson_serial_tx(void *taskParmPtr)
{
    (void)taskParmPtr;

    JetsonTxMessage_t message;

    while (1)
    {
        /*
         * Esperar hasta que haya un paquete completo
         * para transmitir.
         */
        if (xQueueReceive(
                JetsonTxQueueHandle,
                &message,
                portMAX_DELAY) == pdPASS)
				{
					HAL_StatusTypeDef status =
						HAL_UART_Transmit_DMA(
							&huart3,
							message.data,
							message.length
						);

					if (status == HAL_OK)
					{
					    uint32_t notified =
					        ulTaskNotifyTake(
					            pdTRUE,
					            pdMS_TO_TICKS(100)
					        );

					    if (notified == 0)
					    {
					        jetson_tx_dma_errors++;

					        system_faults |= SYSTEM_FAULT_UART_TX;

					        HAL_UART_AbortTransmit(&huart3);

					        vTaskDelay(pdMS_TO_TICKS(1));
					    }
					}
					else
					{
					    jetson_tx_dma_errors++;

					    system_faults |= SYSTEM_FAULT_UART_TX;

					    vTaskDelay(pdMS_TO_TICKS(1));
					}
        }
    }
}

void HAL_UART_TxCpltCallback(
    UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        BaseType_t xHigherPriorityTaskWoken =
            pdFALSE;

        vTaskNotifyGiveFromISR(
            task_handle_jetson_serial_tx,
            &xHigherPriorityTaskWoken
        );

        portYIELD_FROM_ISR(
            xHigherPriorityTaskWoken
        );
    }
}

void HAL_UARTEx_RxEventCallback(
    UART_HandleTypeDef *huart,
    uint16_t Size)
{
    if (huart->Instance != USART3)
    {
        return;
    }

    jetson_dma_event_count++;
    jetson_dma_byte_count += Size;
    jetson_dma_last_size = Size;

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    /*
     * Posición anterior dentro del buffer circular DMA.
     */
    static uint16_t old_pos = 0;

    /*
     * Caso normal:
     * los nuevos bytes están entre old_pos y Size.
     */
    if (Size > old_pos)
    {
        for (uint16_t i = old_pos; i < Size; i++)
        {
            uint8_t byte = jetson_dma_rx_buffer[i];

            if (xQueueSendFromISR(
                    JetsonRxQueueHandle,
                    &byte,
                    &xHigherPriorityTaskWoken) != pdPASS)
            {
                jetson_rx_queue_dropped++;
            }
        }
    }

    /*
     * El DMA circular dio la vuelta al buffer.
     */
    else if (Size < old_pos)
    {
        for (uint16_t i = old_pos;
             i < JETSON_DMA_RX_BUFFER_SIZE;
             i++)
        {
            uint8_t byte = jetson_dma_rx_buffer[i];

            if (xQueueSendFromISR(
                    JetsonRxQueueHandle,
                    &byte,
                    &xHigherPriorityTaskWoken) != pdPASS)
            {
                jetson_rx_queue_dropped++;
            }
        }

        for (uint16_t i = 0; i < Size; i++)
        {
            uint8_t byte = jetson_dma_rx_buffer[i];

            if (xQueueSendFromISR(
                    JetsonRxQueueHandle,
                    &byte,
                    &xHigherPriorityTaskWoken) != pdPASS)
            {
                jetson_rx_queue_dropped++;
            }
        }
    }

    old_pos = Size;

    if (old_pos >= JETSON_DMA_RX_BUFFER_SIZE)
    {
        old_pos = 0;
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void config(void) {
	BaseType_t res1 = xTaskCreate(
					Task_jetson_serial_rx,
					"jetson_serial_rx",
					configMINIMAL_STACK_SIZE * 2,
					NULL,
					tskIDLE_PRIORITY + 2,
					&task_handle_jetson_serial_rx
				);

	BaseType_t res_height =
	    xTaskCreate(
	        Task_height_control,
	        "height_control",
	        configMINIMAL_STACK_SIZE * 2,
	        NULL,
	        tskIDLE_PRIORITY + 2,
	        &task_handle_height_control
	    );



	BaseType_t res4 = xTaskCreate(Task_encoder, // Funcion de la tarea a ejecutar
				(const char*) "encoder", // Nombre de la tarea como String amigable para el usuario
				configMINIMAL_STACK_SIZE * 2, /* tamaño del stack de cada tarea (words) */
				NULL,                       // Parametros de tarea
				tskIDLE_PRIORITY + 1,         // Prioridad de la tarea
				&task_handle_encoder       // Puntero a la tarea creada en el sistema
				);
	BaseType_t res5 = xTaskCreate(
				Task_can1_axiomatic_tx,
				"axiomatic_tx",
				configMINIMAL_STACK_SIZE * 2,
				NULL,
				tskIDLE_PRIORITY + 2,
				&task_handle_can1_axiomatic_tx
			);
	BaseType_t res6 = xTaskCreate(
					Task_can1_axiomatic_rx,
					"axiomatic_rx",
					configMINIMAL_STACK_SIZE * 2,
					NULL,
					tskIDLE_PRIORITY + 2,
					&task_handle_can1_axiomatic_rx
				);

	BaseType_t res7 = xTaskCreate(
					Task_jetson_telemetry_tx,
					"jetson_telemetry_tx",
					configMINIMAL_STACK_SIZE * 2,
					NULL,
					tskIDLE_PRIORITY + 1,
					&task_handle_jetson_telemetry_tx
				);

	BaseType_t res_imu =
	    xTaskCreate(
	        Task_imu_watchdog,
	        "imu_watchdog",
	        configMINIMAL_STACK_SIZE * 2,
	        NULL,
	        tskIDLE_PRIORITY + 1,
	        &task_handle_imu_watchdog
	    );

	BaseType_t res_tx =
	    xTaskCreate(
	        Task_jetson_serial_tx,
	        "jetson_serial_tx",
	        configMINIMAL_STACK_SIZE * 2,
	        NULL,
	        tskIDLE_PRIORITY + 2,
	        &task_handle_jetson_serial_tx
	    );

	BaseType_t res_body_fault =
	    xTaskCreate(
	        Task_body_fault_monitor,
	        "body_fault_monitor",
	        configMINIMAL_STACK_SIZE * 2,
	        NULL,
	        tskIDLE_PRIORITY + 1,
	        &task_handle_body_fault_monitor
	    );

	configASSERT(res1 == pdPASS  &&
			res4 == pdPASS  &&
			res5 == pdPASS  &&
			res6 == pdPASS &&
			res7 == pdPASS &&
			res_height == pdPASS &&
			res_imu == pdPASS &&
			res_tx == pdPASS &&
			res_body_fault == pdPASS);
}

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {
	/* USER CODE BEGIN 1 */

	/* USER CODE END 1 */

	/* MCU Configuration--------------------------------------------------------*/

	/* Reset of all peripherals, Initializes the Flash interface and the Systick. */
	HAL_Init();

	/* USER CODE BEGIN Init */

	/* USER CODE END Init */

	/* Configure the system clock */
	SystemClock_Config();

	/* USER CODE BEGIN SysInit */

	/* USER CODE END SysInit */

	/* Initialize all configured peripherals */
	MX_GPIO_Init();
	MX_DMA_Init();
#if ENABLE_CAN1
MX_CAN1_Init();
#endif



	MX_USART3_UART_Init();
	MX_TIM1_Init();
	MX_TIM2_Init();
	MX_TIM3_Init();
	MX_TIM4_Init();
	MX_TIM5_Init();
	MX_TIM8_Init();



	/* USER CODE BEGIN 2 */

	BodyControlConfig_InitDefaults();
	//  imprime.vPrintString("Protocolo de Comuncacion CAN activo:\n\rCAN 1: PB8=Rx PB9=Tx\n\rCAN 2: PB5=Rx PB6=Tx \n\r");
	TxHeader.IDE = CAN_ID_STD;
	TxHeader.StdId = 111111111;
	TxHeader.RTR = CAN_RTR_DATA;
	TxHeader.DLC = 2;
	TxHeader.TransmitGlobalTime = DISABLE;

	RxHeader.IDE = CAN_ID_STD;
	RxHeader.StdId = 100000001;
	RxHeader.RTR = CAN_RTR_DATA;
	RxHeader.DLC = 2;

	TxHeader2.IDE = CAN_ID_STD;
	TxHeader2.StdId = 100000024;
	TxHeader2.RTR = CAN_RTR_DATA;
	TxHeader2.DLC = 2;
	TxHeader2.TransmitGlobalTime = DISABLE;

	RxHeader2.IDE = CAN_ID_STD;
	RxHeader2.StdId = 100000024;
	RxHeader2.RTR = CAN_RTR_DATA;
	RxHeader2.DLC = 2;

	/* USER CODE END 2 */

	/* USER CODE BEGIN RTOS_MUTEX */
	/* add mutexes, ... */
	/* USER CODE END RTOS_MUTEX */

	/* USER CODE BEGIN RTOS_SEMAPHORES */
	/* add semaphores, ... */
	JetsonRxQueueHandle =
	    xQueueCreate(
	        128,
	        sizeof(uint8_t)
	    );

	configASSERT(
	    JetsonRxQueueHandle != NULL
	);

	JetsonTxQueueHandle =
	    xQueueCreate(
	        16,
	        sizeof(JetsonTxMessage_t)
	    );

	configASSERT(
	    JetsonTxQueueHandle != NULL
	);

	if (HAL_UARTEx_ReceiveToIdle_DMA(
	        &huart3,
	        jetson_dma_rx_buffer,
	        JETSON_DMA_RX_BUFFER_SIZE) != HAL_OK)
	{
	    Error_Handler();
	}

	/*
	 * No necesitamos interrupción
	 * de mitad de transferencia.
	 */
	__HAL_DMA_DISABLE_IT(
	    huart3.hdmarx,
	    DMA_IT_HT
	);



	AxiomaticRxQueueHandle = xQueueCreate(
	    16,
	    sizeof(CanRxFrame_t)
	);

	configASSERT(AxiomaticRxQueueHandle != NULL);

	/* USER CODE END RTOS_SEMAPHORES */

	/* USER CODE BEGIN RTOS_TIMERS */
	/* start timers, add new ones, ... */
	/* USER CODE END RTOS_TIMERS */

	/* USER CODE BEGIN RTOS_QUEUES */
	/* add queues, ... */
	/* USER CODE END RTOS_QUEUES */

	/* Create the thread(s) */
	/* definition and creation of Tarea_1 */

	osThreadDef(Tarea_1, StartTask01, osPriorityNormal, 0, 128);
	Tarea_1Handle = osThreadCreate(osThread(Tarea_1), NULL);

	/* definition and creation of Tarea_2 */
	osThreadDef(Tarea_2, StartTask02, osPriorityNormal, 0, 128);
	Tarea_2Handle = osThreadCreate(osThread(Tarea_2), NULL);

	/* definition and creation of Tarea_3 */
	osThreadDef(Tarea_3, StartTask03, osPriorityNormal, 0, 128);
	Tarea_3Handle = osThreadCreate(osThread(Tarea_3), NULL);

	/* USER CODE BEGIN RTOS_THREADS */
	/* add threads, ... */
	config();
	/* USER CODE END RTOS_THREADS */

	/* Start scheduler */
	osKernelStart();

	/* We should never get here as control is now taken by the scheduler */
	/* Infinite loop */
	/* USER CODE BEGIN WHILE */
	while (1) {
		/* USER CODE END WHILE */
		//service.setup();
		/* USER CODE BEGIN 3 */
	}
	/* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
	RCC_OscInitTypeDef RCC_OscInitStruct = { 0 };
	RCC_ClkInitTypeDef RCC_ClkInitStruct = { 0 };

	/** Configure the main internal regulator output voltage
	 */
	__HAL_RCC_PWR_CLK_ENABLE();
	__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

	/** Initializes the RCC Oscillators according to the specified parameters
	 * in the RCC_OscInitTypeDef structure.
	 */
	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
	RCC_OscInitStruct.HSIState = RCC_HSI_ON;
	RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
		Error_Handler();
	}

	/** Initializes the CPU, AHB and APB buses clocks
	 */
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
			| RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK) {
		Error_Handler();
	}
}

/**
 * @brief CAN1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_CAN1_Init(void) {

	/* USER CODE BEGIN CAN1_Init 0 */

	/* USER CODE END CAN1_Init 0 */

	/* USER CODE BEGIN CAN1_Init 1 */

	/* USER CODE END CAN1_Init 1 */
	hcan1.Instance = CAN1;
	hcan1.Init.Prescaler = 4;
	hcan1.Init.Mode = CAN_MODE_NORMAL;
	hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
	hcan1.Init.TimeSeg1 = CAN_BS1_13TQ;
	hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
	hcan1.Init.TimeTriggeredMode = DISABLE;
	hcan1.Init.AutoBusOff = DISABLE;
	hcan1.Init.AutoWakeUp = DISABLE;
	hcan1.Init.AutoRetransmission = DISABLE;
	hcan1.Init.ReceiveFifoLocked = DISABLE;
	hcan1.Init.TransmitFifoPriority = DISABLE;
	if (HAL_CAN_Init(&hcan1) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN CAN1_Init 2 */
	sFilterConfig.FilterBank = 0;
	sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
	sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
	sFilterConfig.FilterIdHigh = 0;
	sFilterConfig.FilterIdLow = 0;
	sFilterConfig.FilterMaskIdHigh = 0;
	sFilterConfig.FilterMaskIdLow = 0;
	sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
	sFilterConfig.FilterActivation = ENABLE;
	sFilterConfig.SlaveStartFilterBank = 14;

	if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK) {
		/* Filter configuration Error */
		Error_Handler();
	}

	HAL_CAN_Start(&hcan1);

	/*##-4- Activate CAN RX notification #######################################*/
	if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING)
			!= HAL_OK) {
		/* Notification Error */
		Error_Handler();
	}
	/* USER CODE END CAN1_Init 2 */

}

/**
 * @brief CAN2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_CAN2_Init(void) {

	/* USER CODE BEGIN CAN2_Init 0 */

	/* USER CODE END CAN2_Init 0 */

	/* USER CODE BEGIN CAN2_Init 1 */

	/* USER CODE END CAN2_Init 1 */
	hcan2.Instance = CAN2;
	hcan2.Init.Prescaler = 16;
	hcan2.Init.Mode = CAN_MODE_NORMAL;
	hcan2.Init.SyncJumpWidth = CAN_SJW_1TQ;
	hcan2.Init.TimeSeg1 = CAN_BS1_13TQ;
	hcan2.Init.TimeSeg2 = CAN_BS2_1TQ;
	hcan2.Init.TimeTriggeredMode = DISABLE;
	hcan2.Init.AutoBusOff = DISABLE;
	hcan2.Init.AutoWakeUp = DISABLE;
	hcan2.Init.AutoRetransmission = DISABLE;
	hcan2.Init.ReceiveFifoLocked = DISABLE;
	hcan2.Init.TransmitFifoPriority = DISABLE;
	if (HAL_CAN_Init(&hcan2) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN CAN2_Init 2 */
	sFilterConfig.FilterBank = 14;
	sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
	sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
	sFilterConfig.FilterIdHigh = 0;
	sFilterConfig.FilterIdLow = 0;
	sFilterConfig.FilterMaskIdHigh = 0;
	sFilterConfig.FilterMaskIdLow = 0;
	sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
	sFilterConfig.FilterActivation = ENABLE;
	sFilterConfig.SlaveStartFilterBank = 14;

	if (HAL_CAN_ConfigFilter(&hcan2, &sFilterConfig) != HAL_OK) {
		/* Filter configuration Error */
		Error_Handler();
	}

	HAL_CAN_Start(&hcan2);

	/*##-4- Activate CAN RX notification #######################################*/
	if (HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING)
			!= HAL_OK) {
		/* Notification Error */
		Error_Handler();
	}
	/* USER CODE END CAN2_Init 2 */

}

/**
 * @brief USART3 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART3_UART_Init(void) {

	/* USER CODE BEGIN USART3_Init 0 */

	/* USER CODE END USART3_Init 0 */

	/* USER CODE BEGIN USART3_Init 1 */

	/* USER CODE END USART3_Init 1 */
	huart3.Instance = USART3;
	huart3.Init.BaudRate = 115200;
	huart3.Init.WordLength = UART_WORDLENGTH_8B;
	huart3.Init.StopBits = UART_STOPBITS_1;
	huart3.Init.Parity = UART_PARITY_NONE;
	huart3.Init.Mode = UART_MODE_TX_RX;
	huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
	huart3.Init.OverSampling = UART_OVERSAMPLING_16;
	if (HAL_UART_Init(&huart3) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN USART3_Init 2 */

	/* USER CODE END USART3_Init 2 */

}
static void MX_DMA_Init(void)
{
    /*
     * Habilitar clock del controlador DMA1.
     */
    __HAL_RCC_DMA1_CLK_ENABLE();

    /*
     * Interrupción DMA1 Stream 1
     * utilizada por USART3_RX.
     */
    HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);

    /*
     * Interrupción DMA1 Stream 3
     * utilizada por USART3_TX.
     */
    HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
}
/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void) {
	GPIO_InitTypeDef GPIO_InitStruct = { 0 };

	/* GPIO Ports Clock Enable */
	__HAL_RCC_GPIOB_CLK_ENABLE();
	__HAL_RCC_GPIOD_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOE_CLK_ENABLE();

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOB, Amarillo_Pin | Rojo_Pin | Azul_Pin,
			GPIO_PIN_RESET);

	/*Configure GPIO pins : Amarillo_Pin Rojo_Pin Azul_Pin */
	GPIO_InitStruct.Pin = Amarillo_Pin | Rojo_Pin | Azul_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);


	/* Configure limit sensor inputs: PE2, PE3, PE4, PE5, PE6, PE7,
	   PE8, PE10, PE12, PE13, PE14, PE15 */
	GPIO_InitStruct.Pin =
	        LIMIT_INF_1_Pin | LIMIT_SUP_1_Pin |
	        LIMIT_INF_2_Pin | LIMIT_SUP_2_Pin |
	        LIMIT_INF_3_Pin | LIMIT_SUP_3_Pin |
	        LIMIT_INF_4_Pin | LIMIT_SUP_4_Pin |
	        LIMIT_INF_5_Pin | LIMIT_SUP_5_Pin |
	        LIMIT_INF_6_Pin | LIMIT_SUP_6_Pin;

	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_PULLUP;

	HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

    // Adapted 0..3.3 V sensor signal, no internal pull resistor.
    GPIO_InitStruct.Pin = SPEED_SENSOR_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(SPEED_SENSOR_GPIO_Port, &GPIO_InitStruct);
    __HAL_GPIO_EXTI_CLEAR_IT(SPEED_SENSOR_Pin);
    HAL_NVIC_SetPriority(EXTI2_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(EXTI2_IRQn);
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartTask01 */
/**
 * @brief  Function implementing the Tarea_1 thread.
 * @param  argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartTask01 */
void StartTask01(void const *argument) {
	/* USER CODE BEGIN 5 */
	/* Infinite loop */
	for (;;) {
		osDelay(1);
	}
	/* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
 * @brief Function implementing the Tarea_2 thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartTask02 */
void StartTask02(void const *argument) {
	/* USER CODE BEGIN StartTask02 */
	/* Infinite loop */
	for (;;) {
		osDelay(1);
	}
	/* USER CODE END StartTask02 */
}
/* USER CODE BEGIN Header_StartTask03 */
/**
 * @brief Function implementing the Tarea_3 thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartTask03 */
void StartTask03(void const *argument) {
	/* USER CODE BEGIN StartTask03 */
	/* Infinite loop */
	for (;;) {
		osDelay(1);
	}
	/* USER CODE END StartTask03 */
}

/**
 * @brief  Period elapsed callback in non blocking mode
 * @note   This function is called  when TIM7 interrupt took place, inside
 * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
 * a global variable "uwTick" used as application time base.
 * @param  htim : TIM handle
 * @retval None
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
	/* USER CODE BEGIN Callback 0 */

	/* USER CODE END Callback 0 */
	if (htim->Instance == TIM7) {
		HAL_IncTick();
	}
	/* USER CODE BEGIN Callback 1 */

	/* USER CODE END Callback 1 */
}

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */

static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI1;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI1;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI1;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI1;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 0;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 4294967295;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI1;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim5, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */

}

/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 65535;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI1;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim8, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */

}
void Error_Handler(void) {
	/* USER CODE BEGIN Error_Handler_Debug */
	/* User can add his own implementation to report the HAL error return state */
	__disable_irq();
	while (1) {
	}
	/* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t *file, uint32_t line)
{
	/* USER CODE BEGIN 6 */
	/* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
	/* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
