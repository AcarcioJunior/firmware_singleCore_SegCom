/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "dma.h"
#include "fdcan.h"
#include "memorymap.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "app_x-cube-ai.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include <stdbool.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* Definição dos IDs dos TLVs (Ajuste os valores se o ID no Radar for diferente) */
#define MMWDEMO_OUTPUT_MSG_DETECTED_POINTS           1
#define MMWDEMO_OUTPUT_MSG_RANGE_PROFILE             2
#define MMWDEMO_OUTPUT_MSG_STATS                     6
#define MMWDEMO_OUTPUT_MSG_DETECTED_POINTS_SIDE_INFO 7
#define MMWDEMO_OUTPUT_MSG_RTC                       14 /* ID do RTC/Timestamp customizado */
#define MMWDEMO_OUTPUT_MSG_RCS                       15   /* ID do RCS customizado */
//volatile bool frameReady = false;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#ifndef HSEM_ID_0
#define HSEM_ID_0 (0U) /* HW semaphore 0*/
#endif

volatile uint32_t t_start;
volatile uint32_t cc_spi = 0;
volatile uint32_t cc_dbscan = 0;
volatile uint32_t cc_rf = 0;
volatile uint32_t cc_can = 0;
volatile uint32_t cc_all = 0;
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

#define RADAR_BUF_SIZE 800U
#define MMWDEMO_OUTPUT_MSG_RCS 15

typedef struct __attribute__((packed))
{
    uint16_t magicWord[4];   // 0x0102, 0x0304, 0x0506, 0x0708
    uint32_t version;
    uint32_t totalPacketLen;
    uint32_t platform;
    uint32_t frameNumber;
    uint32_t timeCpuCycles;
    uint32_t numDetectedObj;
    uint32_t numTLVs;
    uint32_t subFrameNumber;
} MmwDemo_output_message_header;

typedef struct __attribute__((packed))
{
    uint32_t type;
    uint32_t length;
} MmwDemo_output_message_tl;

typedef struct __attribute__((packed))
{
    float x;
    float y;
    float z;
    float doppler;
} DPIF_PointCloudCartesian;

extern SPI_HandleTypeDef hspi1;
static uint8_t rawBuffer[RADAR_BUF_SIZE];
static uint8_t swappedBuffer[RADAR_BUF_SIZE];
static volatile bool frameReady = false;
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

extern FDCAN_HandleTypeDef hfdcan2;

uint8_t datareceived;

FDCAN_RxHeaderTypeDef RxHeader;
uint8_t RxData[8];
FDCAN_TxHeaderTypeDef TxHeader;
uint8_t TxData[8];

void FDCAN_Config(void)
{
  FDCAN_FilterTypeDef sFilterConfig;

  /* Configure Rx filter */
  sFilterConfig.IdType = FDCAN_STANDARD_ID;
  sFilterConfig.FilterIndex = 0;
  sFilterConfig.FilterType = FDCAN_FILTER_RANGE;
  sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  sFilterConfig.FilterID1 = 0x000;
  sFilterConfig.FilterID2 = 0x7FF;

  if (HAL_FDCAN_ConfigFilter(&hfdcan2, &sFilterConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /* Start the FDCAN module */
  if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
  {
	  //debug2 =1;
    Error_Handler();
  }

  if (HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
  {
    Error_Handler();
  }

  /* Prepare Tx Header */
  TxHeader.Identifier = 0x58;
  TxHeader.IdType = FDCAN_STANDARD_ID;
  TxHeader.TxFrameType = FDCAN_DATA_FRAME;
  TxHeader.DataLength = FDCAN_DLC_BYTES_2;
  TxHeader.ErrorStateIndicator = FDCAN_ESI_PASSIVE;
  TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
  TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
  TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  TxHeader.MessageMarker = 0;
}


void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
  {
    /* Retrieve Rx messages from RX FIFO0 */
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) != HAL_OK)
    {
    Error_Handler();
    }

    datareceived = RxData[0];
  }
}

void sendCAN(void){
	TxData[0] += 0x01;
	TxData[1] = 0xAD;
	if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, TxData) != HAL_OK)
	{
		uart_printf("Error to Send CAN...\r\n");
	}

}

//--------------------------------------------------------------------
#define MAX_ROWS 120
#define MAX_COLS 4
#define UART_BUFFER_SIZE MAX_ROWS*MAX_COLS*5  // Garanta espaço suficiente para toda a matriz!

uint32_t timestamp = 0, timestamp2 = 0;
uint32_t runTime = 0;

char uart_buffer[UART_BUFFER_SIZE];
uint8_t uart_rx_byte;
uint16_t uart_index = 0;


float matrix_data[MAX_ROWS][MAX_COLS];
int row_count = 0;
int col_count = 0;
// Variável global para guardar a quantidade de linhas recebidas
static size_t current_heap_usage = 0;
static size_t peak_heap_usage = 0;
typedef struct {
    float data[MAX_COLS];
    int cluster_id;
    uint8_t obj_id;
} Point;

static Point points_buffer[100];

#define UNCLASSIFIED -2
#define NOISE -1

void* my_malloc(size_t size) {
    size_t total_size = size + sizeof(size_t);
    void* ptr = malloc(total_size);
    if (ptr == NULL) return NULL;

    *(size_t*)ptr = size;

    current_heap_usage += size;
    if (current_heap_usage > peak_heap_usage) {
        peak_heap_usage = current_heap_usage;
    }

    return (void*)((uint8_t*)ptr + sizeof(size_t));
}

void my_free(void* ptr) {
    if (ptr == NULL) return;

    void* real_ptr = (void*)((uint8_t*)ptr - sizeof(size_t));
    size_t size = *(size_t*)real_ptr;

    if (current_heap_usage >= size) {
        current_heap_usage -= size;
    } else {
        current_heap_usage = 0;
    }

    free(real_ptr);
}

void reset_peak_memory(void) {
    peak_heap_usage = 0;
    current_heap_usage = 0;
}


double euclidean_distance(Point a, Point b, int dimensions) {
    double sum = 0;
    for (int i = 0; i < dimensions; i++) {
        sum += pow(a.data[i] - b.data[i], 2);
    }
    return sqrt(sum);
}

void region_query(Point *points, int n_points, int point_id, double eps, int *neighbors, int *n_neighbors, int dimensions) {
    *n_neighbors = 0;
    for (int i = 0; i < n_points; i++) {
        if (euclidean_distance(points[point_id], points[i], dimensions) <= eps) {
            neighbors[(*n_neighbors)++] = i;
        }
    }
}

void expand_cluster(Point *points, int n_points, int point_id, int cluster_id, double eps, int min_pts, int *neighbors, int *n_neighbors, int dimensions, int *temp_neighbors, int max_neighbors_size) { //DBSCAN
    points[point_id].cluster_id = cluster_id;
    region_query(points, n_points, point_id, eps, neighbors, n_neighbors, dimensions);

    for (int i = 0; i < *n_neighbors; i++) {
        int current_point_id = neighbors[i];
        if (points[current_point_id].cluster_id == UNCLASSIFIED) {
            points[current_point_id].cluster_id = cluster_id;

            int n_temp_neighbors;
            region_query(points, n_points, current_point_id, eps, temp_neighbors, &n_temp_neighbors, dimensions);

            if (n_temp_neighbors >= min_pts) {
                for (int j = 0; j < n_temp_neighbors; j++) {
                    // PROTEÇÃO CONTRA HARDFAULT: Impede escrita fora do array alocado no Heap
                    if (*n_neighbors < max_neighbors_size) {
                        neighbors[(*n_neighbors)++] = temp_neighbors[j];
                    }
                }
            }
        }
        if (points[current_point_id].cluster_id == NOISE) {
            points[current_point_id].cluster_id = cluster_id;
        }
    }
}

void dbscan(Point *points, int n_points, double eps, int min_pts, int dimensions) { //DBSCAN
    int cluster_id = 0;

    // Aloca buffer com margem segura (10x o número de pontos)
    int max_neighbors_size = n_points * 10;
    if (max_neighbors_size < 50) max_neighbors_size = 50; // Garante um tamanho mínimo para lotes muito pequenos (ex: 1 linha)

    int *neighbors = (int*)my_malloc(max_neighbors_size * sizeof(int));
    int *temp_neighbors = (int*)my_malloc(max_neighbors_size * sizeof(int));

    if (neighbors == NULL || temp_neighbors == NULL) {
        if (neighbors) my_free(neighbors);
        if (temp_neighbors) my_free(temp_neighbors);
        return;
    }

    int n_neighbors;

    for (int i = 0; i < n_points; i++) {
        if (points[i].cluster_id == UNCLASSIFIED) {
            region_query(points, n_points, i, eps, neighbors, &n_neighbors, dimensions);
            if (n_neighbors < min_pts) {
                points[i].cluster_id = NOISE;
            } else {
                expand_cluster(points, n_points, i, cluster_id++, eps, min_pts, neighbors, &n_neighbors, dimensions, temp_neighbors, max_neighbors_size);
            }
        }
    }

    my_free(neighbors);
    my_free(temp_neighbors);
}

void runClustering(uint16_t numDetectedObj, DPIF_PointCloudCartesian *pts) {


    uint16_t total_lines_received = numDetectedObj;

    uart_printf("init dbscan: \r\n");

    // Inicialização direta sem NENHUM malloc de sub-arrays!
	for (int i = 0; i < total_lines_received; i++) {
		points_buffer[i].data[0] = pts[i].x;
		points_buffer[i].data[1] = pts[i].y;
		points_buffer[i].data[2] = pts[i].z;
		points_buffer[i].data[3] = pts[i].doppler;

		points_buffer[i].cluster_id = UNCLASSIFIED;
	}

    double eps = 0.1;   //DBSCAN
    int min_pts = 1;

//    MX_TIM17_Init();

//    if (htim17.Instance != NULL) {
//        __HAL_TIM_SET_COUNTER(&htim17, 0);
//        HAL_TIM_Base_Start(&htim17);
//    }

  //  timestamp = __HAL_TIM_GET_COUNTER(&htim17);

    // Executa o DBSCAN
    dbscan(points_buffer, total_lines_received, eps, min_pts, MAX_COLS);


//    timestamp2 = __HAL_TIM_GET_COUNTER(&htim17);
//    runTime = timestamp2 - timestamp;

    // Envia o array de respostas via UART
    uart_printf("result of dbscan: [");
    for (int i = 0; i < total_lines_received; i++) {
        if (i < total_lines_received - 1) {
            uart_printf("%d,", points_buffer[i].cluster_id);
        } else {
            uart_printf("%d", points_buffer[i].cluster_id);
        }
    }
    //uart_printf("],[%lu]\n", runTime);
    uart_printf("]\r\n");
}

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void swap_bytes_16(const uint8_t *src, uint8_t *dst, uint32_t len)
{
    for (uint32_t i = 0; i < len - 1; i += 2)
    {
        dst[i]     = src[i + 1];
        dst[i + 1] = src[i];
    }
}

void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI1)
    {
        frameReady = true;
    }
}


static inline bool is_valid_tlv_type(uint32_t type)
{
    return (type >= 1 && type <= 20) || (type >= 301 && type <= 318) || (type == 1000);
}
void print_hex_dump(const char *label, const uint8_t *buf, uint32_t startOffset, uint32_t len)
{
    uart_printf("\r\n--- HEX DUMP [%s] (Offset: %lu, Tam: %lu B) ---", label, startOffset, len);
    for (uint32_t i = 0; i < len; i++)
    {
        if (i % 16 == 0)
        {
            uart_printf("\r\n%04X: ", startOffset + i);
        }
        uart_printf("%02X ", buf[startOffset + i]);
    }
    uart_printf("\r\n------------------------------------------------\r\n");
}
void process_radar_buffer(uint8_t *buf, uint32_t bufLen)
{
    // 1. Corrige a inversão de 16 bits da SPI
    swap_bytes_16(buf, swappedBuffer, bufLen);

    // 2. Localiza a Magic Word no buffer
    uint32_t headerOffset = 0xFFFFFFFF;
    for (uint32_t i = 0; i <= bufLen - sizeof(MmwDemo_output_message_header); i += 2)
    {
        MmwDemo_output_message_header *hdr = (MmwDemo_output_message_header *)&swappedBuffer[i];
        if (hdr->magicWord[0] == 0x0102 && hdr->magicWord[1] == 0x0304 &&
            hdr->magicWord[2] == 0x0506 && hdr->magicWord[3] == 0x0708)
        {
            headerOffset = i;
            break;
        }
    }

    if (headerOffset == 0xFFFFFFFF)
    {
        uart_printf("[ERRO] Magic Word nao encontrada.\r\n");
        return;
    }

    MmwDemo_output_message_header *hdr = (MmwDemo_output_message_header *)&swappedBuffer[headerOffset];

    uart_printf("\r\n========== FRAME HEADER ==========\r\n");
    uart_printf("Frame: %lu | Objetos: %lu | TLVs: %lu | Total Pacote: %lu bytes\r\n",
                hdr->frameNumber, hdr->numDetectedObj, hdr->numTLVs, hdr->totalPacketLen);

    /*uint32_t packetLen = hdr->totalPacketLen;
        if (headerOffset + packetLen > bufLen) packetLen = bufLen - headerOffset;

        // 3. Imprime o DUMP COMPLETO do pacote recebido (do Header ate o final)
        print_hex_dump("PACOTE COMPLETO SPI", swappedBuffer, headerOffset, packetLen);

        // 4. Inspecao focada no final do TLV 1 (onde o erro ocorre)
        uint32_t tlv1_offset = headerOffset + sizeof(MmwDemo_output_message_header);
        MmwDemo_output_message_tl *tlv1 = (MmwDemo_output_message_tl *)&swappedBuffer[tlv1_offset];

        if (tlv1->type == 1)
        {
            uint32_t tlv1_end = tlv1_offset + sizeof(MmwDemo_output_message_tl) + tlv1->length;
            uint32_t inspectLen = (headerOffset + packetLen > tlv1_end) ? (headerOffset + packetLen - tlv1_end) : 0;

            if (inspectLen > 0)
            {
                print_hex_dump("BYTES APOS O TLV 1 (TLV 2, 3 e Padding)", swappedBuffer, tlv1_end, inspectLen);
            }
        }*/


    uint32_t packetEnd = headerOffset + hdr->totalPacketLen;
    if (packetEnd > bufLen) packetEnd = bufLen;

    uint32_t offset = headerOffset + sizeof(MmwDemo_output_message_header);

    // 3. Processa estritamente a quantidade de TLVs declarada no Header
    for (uint32_t i = 0; i < hdr->numTLVs; i++)
    {
        // Garante o alinhamento de 4 bytes para o início do TLV
        offset = (offset + 3) & ~3;

        if (offset + sizeof(MmwDemo_output_message_tl) > packetEnd)
        {
            uart_printf("[AVISO] Pacote encerrado antes do TLV %lu de %lu.\r\n", i + 1, hdr->numTLVs);
            break;
        }

        MmwDemo_output_message_tl *tlv = (MmwDemo_output_message_tl *)&swappedBuffer[offset];
        uint32_t payloadOffset = offset + sizeof(MmwDemo_output_message_tl);

        if (payloadOffset + tlv->length > packetEnd)
        {
            uart_printf("[ALERTA] TLV %lu (Tipo %lu, Tam: %lu B) ultrapassa o limite do pacote!\r\n",
                        i + 1, tlv->type, tlv->length);
            break;
        }

        uart_printf("\r\n--- [TLV %lu de %lu] Tipo: %lu | Tamanho: %lu bytes ---",
                    i + 1, hdr->numTLVs, tlv->type, tlv->length);

        switch (tlv->type)
        {
            case MMWDEMO_OUTPUT_MSG_DETECTED_POINTS: // Tipo 1
            {
                uart_printf(" (Detected Points)\r\n");
                DPIF_PointCloudCartesian *pts = (DPIF_PointCloudCartesian *)&swappedBuffer[payloadOffset];
                for (uint32_t j = 0; j < hdr->numDetectedObj && (j * sizeof(DPIF_PointCloudCartesian) < tlv->length); j++)
                {
                    uart_printf("  Obj %2lu -> X: %5d mm | Y: %5d mm | Z: %5d mm | Vel: %5d mm/s\r\n",
                                j, (int32_t)(pts[j].x * 1000.0f), (int32_t)(pts[j].y * 1000.0f),
                                (int32_t)(pts[j].z * 1000.0f), (int32_t)(pts[j].doppler * 1000.0f));
                }
                HAL_GPIO_WritePin(triggerDBSCAN_GPIO_Port, triggerDBSCAN_Pin, 1);
                HAL_GPIO_WritePin(triggerSPI_GPIO_Port, triggerSPI_Pin, 0);
                cc_spi = DWT->CYCCNT - t_start;
                t_start = DWT->CYCCNT;
                runClustering(hdr->numDetectedObj, pts);

                //cc_dbscan = DWT->CYCCNT - t_start;
                //t_start = DWT->CYCCNT;
                HAL_GPIO_WritePin(triggerDBSCAN_GPIO_Port, triggerDBSCAN_Pin, 0);
                HAL_GPIO_WritePin(triggerCLF_GPIO_Port, triggerCLF_Pin, 1);


                MX_X_CUBE_AI_Process();

                cc_rf = DWT->CYCCNT - t_start;
                t_start = DWT->CYCCNT;
                HAL_GPIO_WritePin(triggerCLF_GPIO_Port, triggerCLF_Pin, 0);
                HAL_GPIO_WritePin(triggerCAN_GPIO_Port, triggerCAN_Pin, 1);
                for(int h=0; h<32; h++){
                	sendCAN();
				}
                cc_can = DWT->CYCCNT - t_start;
                t_start = DWT->CYCCNT;
                HAL_GPIO_WritePin(triggerCAN_GPIO_Port, triggerCAN_Pin, 0);
                HAL_GPIO_WritePin(trigger_all_GPIO_Port, trigger_all_Pin, 1);
                break;
            }

            case MMWDEMO_OUTPUT_MSG_DETECTED_POINTS_SIDE_INFO: // Tipo 7
            {
                uart_printf(" (Side Info / SNR & Noise)\r\n");
                uint16_t *info = (uint16_t *)&swappedBuffer[payloadOffset];
                for (uint32_t j = 0; j < hdr->numDetectedObj && (j * 4 < tlv->length); j++)
                {
                    //uart_printf("  Obj %2lu -> SNR: %u | Noise: %u\r\n", j, info[j * 2], info[j * 2 + 1]);
                }

                break;
            }

            case MMWDEMO_OUTPUT_MSG_RTC: // RTC Timestamp (uint64_t)
            {
                uart_printf(" (RTC Timestamp / Frame Epoch)\r\n");
                if (tlv->length >= sizeof(uint64_t))
                {
                    uint64_t timestampUsec;
                    memcpy(&timestampUsec, &swappedBuffer[payloadOffset], sizeof(uint64_t));

                    uint32_t sec = (uint32_t)(timestampUsec / 1000000ULL);
                    uint32_t msec = (uint32_t)((timestampUsec % 1000000ULL) / 1000ULL);

                    // Usa %llu para uint64_t e %lu.%03lu para segundos e milissegundos (evita travar por falta de suporte a %f na UART do STM32)
                    uart_printf("  Epoch Timestamp: %lu us (%lu.%03lu s)\r\n", timestampUsec, sec, msec);
                }

                break;
            }

            case MMWDEMO_OUTPUT_MSG_RCS: // RCS (int16_t Q0.1)
            {
                uart_printf(" (RCS - Radar Cross Section)\r\n");
                int16_t *rcsValues = (int16_t *)&swappedBuffer[payloadOffset];
                uint32_t rcsCount = tlv->length / sizeof(int16_t);

                for (uint32_t j = 0; j < hdr->numDetectedObj && j < rcsCount; j++)
                {
                    if (rcsValues[j] == -32768) // INT16_MIN = Inválido
                    {
                        uart_printf("  Obj %2lu -> RCS: Invalido\r\n", j);
                    }
                    else
                    {
                        int32_t rcs_int = rcsValues[j] / 10;
                        int32_t rcs_dec = rcsValues[j] % 10;
                        if (rcs_dec < 0) rcs_dec = -rcs_dec;

                        uart_printf("  Obj %2lu -> RCS: %ld.%ld dBsm\r\n", j, rcs_int, rcs_dec);
                    }
                }
                break;
            }

            default:
                uart_printf(" (Tipo Customizado %lu)\r\n", tlv->type);
                break;
        }

        // 4. Calcula o alinhamento de 4 bytes obrigatório do payload
        uint32_t alignedLength = (tlv->length + 3) & ~3;
        offset = payloadOffset + alignedLength;
    }

    // Apos processar exatamente 'numTLVs', os 'padding bytes' do final do pacote sao ignorados silenciosamente.
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */
/* USER CODE END Boot_Mode_Sequence_1 */
  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();
/* USER CODE BEGIN Boot_Mode_Sequence_2 */


/* USER CODE END Boot_Mode_Sequence_2 */

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_SPI1_Init();
  MX_USART3_UART_Init();
  MX_TIM17_Init();
  MX_FDCAN2_Init();
  MX_X_CUBE_AI_Init();
  /* USER CODE BEGIN 2 */
  //RadarFrame_Init(&radarFrame);
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  uart_printf("SegCom Init\r\n");
  uart_printf("SPI and AI Init\r\n");
  HAL_GPIO_WritePin(triggerDBSCAN_GPIO_Port, triggerDBSCAN_Pin, 0);
  HAL_GPIO_WritePin(triggerSPI_GPIO_Port, triggerSPI_Pin, 0);
  FDCAN_Config();
  uart_printf("CAN Init\r\n");
  //HAL_SPI_Receive_IT(&hspi1, buffer, sizeof(buffer));
  HAL_SPI_Receive_IT(&hspi1, rawBuffer, RADAR_BUF_SIZE);
  uart_printf("waiting IT!\r\n");


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	if(frameReady)
	{
	  t_start = DWT->CYCCNT;
	  HAL_GPIO_WritePin(triggerSPI_GPIO_Port, triggerSPI_Pin, 1);

		if (htim17.Instance != NULL) {
			__HAL_TIM_SET_COUNTER(&htim17, 0);
			HAL_TIM_Base_Start(&htim17);
		}

		timestamp = __HAL_TIM_GET_COUNTER(&htim17);

	  frameReady = false;

	  uart_printf("Received:\r\n");
	  //log_pointCloud();
	  //HAL_SPI_Receive_IT(&hspi1, buffer, sizeof(buffer));
	  process_radar_buffer(rawBuffer, RADAR_BUF_SIZE);
	  HAL_Delay(50); // 1 segundo de pausa entre frames lidos

	  // Reativa a recepção para o próximo frame
	  HAL_GPIO_WritePin(trigger_all_GPIO_Port, trigger_all_Pin, 0);
	  cc_all = DWT->CYCCNT - t_start;
	  HAL_SPI_Receive_IT(&hspi1, rawBuffer, RADAR_BUF_SIZE);
	}
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_SMPS_2V5_SUPPLIES_LDO);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 60;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 5;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_SPI1|RCC_PERIPHCLK_FDCAN
                              |RCC_PERIPHCLK_USART3;
  PeriphClkInitStruct.PLL2.PLL2M = 8;
  PeriphClkInitStruct.PLL2.PLL2N = 20;
  PeriphClkInitStruct.PLL2.PLL2P = 10;
  PeriphClkInitStruct.PLL2.PLL2Q = 20;
  PeriphClkInitStruct.PLL2.PLL2R = 2;
  PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_3;
  PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2VCOMEDIUM;
  PeriphClkInitStruct.PLL2.PLL2FRACN = 0;
  PeriphClkInitStruct.Spi123ClockSelection = RCC_SPI123CLKSOURCE_PLL2;
  PeriphClkInitStruct.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL2;
  PeriphClkInitStruct.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_PLL2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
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
