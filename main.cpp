#include "stm32f7xx_hal.h"
#include <cstdint>
#include <cstring>

/* ========================= Конфигурация пользователя ========================= */

// UART скорость
static constexpr uint32_t UART_BAUD = 115200;

// Размер DMA-буфера на канал (в отсчётах)
static constexpr uint32_t ADC_BUF_LEN = 256;

// Размер кадра на передачу (сколько "триплетов" объединяем в один пакет)
static constexpr uint32_t FRAME_SAMPLES = 64; // 64 триплета → 2 + 64*6 = 386 байт на пакет

// Пределы частоты дискретизации (триплетов в секунду)
static constexpr uint32_t SR_MIN = 50;
static constexpr uint32_t SR_MAX_SAFE = 1900; // под 115200 бод (6 байт/триплет), с запасом

// Тактирование шины таймера (TIM3) — обновляется при каждом пересчёте
static uint32_t TIM_CLK_HZ = 0;

/* =============================== Объявления HAL ============================== */

ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
ADC_HandleTypeDef hadc3;
DMA_HandleTypeDef hdma_adc1;
DMA_HandleTypeDef hdma_adc2;
DMA_HandleTypeDef hdma_adc3;

UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart3_tx;

TIM_HandleTypeDef htim3;

/* =============================== Буферы ADC ================================= */

alignas(4) static uint16_t adc1_buf[ADC_BUF_LEN];
alignas(4) static uint16_t adc2_buf[ADC_BUF_LEN];
alignas(4) static uint16_t adc3_buf[ADC_BUF_LEN];

/* =========================== Очередь/пакеты UART ============================ */

// Фрейм: 0x55 0xAA, затем FRAME_SAMPLES * 3 каналов * 2 байта = FRAME_SAMPLES*6 байт.
alignas(4) static uint8_t tx_frame[2 + FRAME_SAMPLES * 6];

// Простейший RX-буфер для команд, принимаем посимвольно прерыванием
static uint8_t rx_byte;
static char    rx_line[64];
static uint32_t rx_len = 0;

/* ============================ Состояние и флаги ============================== */

// Текущая частота дискретизации (триплетов/сек)
static volatile uint32_t g_sample_rate_hz = 1000; // по умолчанию безопасно

// Позиции чтения в кольцевых буферах DMA (ползунки)
static volatile uint32_t rd_index = 0;

// Флаг занятости UART DMA
static volatile bool uart_tx_busy = false;

/* ============================ Вспомогательные ================================ */

extern "C" void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_ADC2_Init(void);
static void MX_ADC3_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_TIM3_Init(uint32_t sample_rate_hz);

static void Start_ADC_DMA(void);
static void Recalc_TIM3_Rate(uint32_t sample_rate_hz);
static uint32_t GetTim3ClockHz(void);

static void Try_Send_Frame(void);
static bool Build_Frame_From_ADC(uint8_t *dst, uint32_t &produced_bytes);

static void Process_Command_Line(const char* line);
static void Apply_Sampling_Rate(uint32_t sr);

/* ============================== MAIN ======================================== */

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_ADC3_Init();
  MX_USART3_UART_Init();
  MX_TIM3_Init(g_sample_rate_hz);

  // Запуск приёма команд по UART (по байту)
  if (HAL_UART_Receive_IT(&huart3, &rx_byte, 1) != HAL_OK)
  {
    Error_Handler();
  }

  // Запуск ADC + DMA (в кольцо)
  Start_ADC_DMA();

  // Запуск таймера — начнёт дёргать TRGO, что запустит внешние триггеры ADC
  if (HAL_TIM_Base_Start(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

  while (1)
  {
    // Если UART свободен — попробуем собрать и отправить очередной кадр
    if (!uart_tx_busy)
    {
      Try_Send_Frame();
    }

    // Можно добавить энергосбережение:
    // __WFE();
  }
}

/* ============================ Формирование кадра ============================= */

// Собираем FRAME_SAMPLES триплетов (ADC1,ADC2,ADC3) из DMA-колец.
// Предполагаем, что все ADC заполняются синхронно (общий триггер).
// Возвращаем true, если получилось собрать полный кадр.
static bool Build_Frame_From_ADC(uint8_t *dst, uint32_t &produced_bytes)
{
  // Рассчитываем доступные выборки с точки зрения кольца
  uint32_t wr_index = (ADC_BUF_LEN - __HAL_DMA_GET_COUNTER(hadc1.DMA_Handle));
  uint32_t available = (wr_index >= rd_index) ? (wr_index - rd_index)
                                              : (ADC_BUF_LEN - rd_index + wr_index);

  if (available < FRAME_SAMPLES)
    return false;

  // Заголовок кадра
  dst[0] = 0x55;
  dst[1] = 0xAA;

  uint8_t *p = dst + 2;

  for (uint32_t i = 0; i < FRAME_SAMPLES; ++i)
  {
    uint16_t s1 = adc1_buf[rd_index];
    uint16_t s2 = adc2_buf[rd_index];
    uint16_t s3 = adc3_buf[rd_index];

    // Увеличиваем rd_index с учётом кольца
    rd_index++;
    if (rd_index >= ADC_BUF_LEN) rd_index = 0;

    // Пишем 3 слова по 16 бит (LE)
    *p++ = static_cast<uint8_t>(s1 & 0xFF);
    *p++ = static_cast<uint8_t>((s1 >> 8) & 0xFF);

    *p++ = static_cast<uint8_t>(s2 & 0xFF);
    *p++ = static_cast<uint8_t>((s2 >> 8) & 0xFF);

    *p++ = static_cast<uint8_t>(s3 & 0xFF);
    *p++ = static_cast<uint8_t>((s3 >> 8) & 0xFF);
  }

  produced_bytes = static_cast<uint32_t>(p - dst);
  return true;
}

static void Try_Send_Frame(void)
{
  uint32_t bytes = 0;
  uint32_t rd_snapshot = rd_index;

  if (!Build_Frame_From_ADC(tx_frame, bytes))
    return;

  uart_tx_busy = true;
  HAL_StatusTypeDef st = HAL_UART_Transmit_DMA(&huart3, tx_frame, bytes);
  if (st != HAL_OK)
  {
    uart_tx_busy = false;
    rd_index = rd_snapshot; // вернём чтение, чтобы не терять данные
  }
}

/* ============================ UART callbacks ================================= */

extern "C" void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart3)
  {
    uart_tx_busy = false;
  }
}

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart3)
  {
    char c = static_cast<char>(rx_byte);

    if (c == '\r' || c == '\n')
    {
      if (rx_len > 0)
      {
        rx_line[rx_len] = 0;
        Process_Command_Line(rx_line);
        rx_len = 0;
      }
    }
    else
    {
      if (rx_len < sizeof(rx_line) - 1)
      {
        rx_line[rx_len++] = c;
      }
    }

    // Снова принять один байт
    if (HAL_UART_Receive_IT(&huart3, &rx_byte, 1) != HAL_OK)
    {
      Error_Handler();
    }
  }
}

/* ======================= Команды (SR=число) ================================== */

static void Process_Command_Line(const char* line)
{
  // Пример: "SR=1500"
  if (std::strncmp(line, "SR=", 3) == 0)
  {
    uint32_t sr = 0;
    for (const char* p = line + 3; *p; ++p)
    {
      if (*p < '0' || *p > '9') { sr = 0; break; }
      sr = sr * 10 + static_cast<uint32_t>(*p - '0');
    }
    if (sr >= SR_MIN && sr <= SR_MAX_SAFE)
    {
      Apply_Sampling_Rate(sr);
      const char ok[] = "OK\r\n";
      HAL_UART_Transmit(&huart3, reinterpret_cast<const uint8_t*>(ok), sizeof(ok)-1, 100);
    }
    else
    {
      const char er[] = "ERR:SR_RANGE\r\n";
      HAL_UART_Transmit(&huart3, reinterpret_cast<const uint8_t*>(er), sizeof(er)-1, 100);
    }
  }
  else
  {
    const char er[] = "ERR:CMD\r\n";
    HAL_UART_Transmit(&huart3, reinterpret_cast<const uint8_t*>(er), sizeof(er)-1, 100);
  }
}

static void Apply_Sampling_Rate(uint32_t sr)
{
  if (sr < SR_MIN) sr = SR_MIN;
  if (sr > SR_MAX_SAFE) sr = SR_MAX_SAFE;
  g_sample_rate_hz = sr;
  Recalc_TIM3_Rate(sr);
}

/* ============================ ADC + DMA старт ================================= */

static void Start_ADC_DMA(void)
{
  if (HAL_ADC_Start_DMA(&hadc1, reinterpret_cast<uint32_t*>(adc1_buf), ADC_BUF_LEN) != HAL_OK)
    Error_Handler();
  if (HAL_ADC_Start_DMA(&hadc2, reinterpret_cast<uint32_t*>(adc2_buf), ADC_BUF_LEN) != HAL_OK)
    Error_Handler();
  if (HAL_ADC_Start_DMA(&hadc3, reinterpret_cast<uint32_t*>(adc3_buf), ADC_BUF_LEN) != HAL_OK)
    Error_Handler();

  // Не запускаем HAL_ADC_Start — триггер внешний, такты даст TIM3 TRGO
}

/* ======================= Динамическая перестройка TIM3 ======================= */

static uint32_t GetTim3ClockHz(void)
{
  uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
  uint32_t ppre1_bits = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
  // Если предделитель APB1 > 1 (значения 4..7), частота таймера = PCLK1 * 2
  if (ppre1_bits >= 0x4U)
  {
    return pclk1 * 2U;
  }
  return pclk1;
}

static void Recalc_TIM3_Rate(uint32_t sample_rate_hz)
{
  if (sample_rate_hz == 0U)
  {
    sample_rate_hz = SR_MIN;
  }

  bool was_enabled = (htim3.Instance->CR1 & TIM_CR1_CEN) != 0U;
  if (was_enabled)
  {
    if (HAL_TIM_Base_Stop(&htim3) != HAL_OK)
      Error_Handler();
  }

  TIM_CLK_HZ = GetTim3ClockHz();
  if (TIM_CLK_HZ == 0U)
  {
    Error_Handler();
  }

  uint64_t ticks_per_sample = static_cast<uint64_t>(TIM_CLK_HZ) / sample_rate_hz;
  if (ticks_per_sample == 0ULL)
  {
    ticks_per_sample = 1ULL;
  }

  uint32_t psc = 0U;
  while (ticks_per_sample > 0x10000ULL && psc < 0xFFFFU)
  {
    ++psc;
    ticks_per_sample = static_cast<uint64_t>(TIM_CLK_HZ) /
                       (static_cast<uint64_t>(psc + 1U) * sample_rate_hz);
    if (ticks_per_sample == 0ULL)
    {
      ticks_per_sample = 1ULL;
      break;
    }
  }

  uint32_t arr = static_cast<uint32_t>(ticks_per_sample - 1ULL);
  if (arr > 0xFFFFU)
  {
    arr = 0xFFFFU;
  }

  __HAL_TIM_SET_PRESCALER(&htim3, psc);
  __HAL_TIM_SET_AUTORELOAD(&htim3, arr);
  __HAL_TIM_SET_COUNTER(&htim3, 0U);

  htim3.Init.Prescaler = psc;
  htim3.Init.Period = arr;

  if (was_enabled)
  {
    if (HAL_TIM_Base_Start(&htim3) != HAL_OK)
      Error_Handler();
  }
}

/* ========================== ИНИЦИАЛИЗАЦИИ HAL ================================= */

extern "C" void Error_Handler(void)
{
  __disable_irq();
  while (1) { }
}

extern "C" void SysTick_Handler(void)
{
  HAL_IncTick();
}

/* ---- Тактирование: 216 МГц (HSE+PLL), как генерит CubeMX для F7 ---- */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 432;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

  if (HAL_PWREx_EnableOverDrive() != HAL_OK) Error_Handler();

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4; // TIM на APB1 получит x2 = HCLK/2
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_7) != HAL_OK) Error_Handler();
}

/* ---- GPIO только для аналогов (PA0, PA1, PF6) и USART3 (PD8/PD9) ---- */
static void MX_GPIO_Init(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();

  GPIO_InitTypeDef GPIO_InitStruct = {0};

  // PA0, PA1 → аналог
  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  // PF6 → аналог
  GPIO_InitStruct.Pin = GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  // USART3: PD8 (TX), PD9 (RX)
  GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART3;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);
}

/* ---- DMA контроллер ---- */
static void MX_DMA_Init(void)
{
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();

  // Настройки и NVIC — как обычно генерит CubeMX.
  // Мы полагаемся на HAL_ADC_Start_DMA / HAL_UART_Transmit_DMA.
  // Убедитесь, что:
  // - ADC1/2/3 привязаны к различным потокам/каналам DMA (CubeMX подберёт корректно).
  // - USART3_TX имеет DMA (например, DMA1 Stream3 Channel4 для F7 — уточните в CubeMX).
}

/* ---- ADC1: канал IN0 (PA0), внешний триггер от TIM3 TRGO ---- */
static void MX_ADC1_Init(void)
{
  __HAL_RCC_ADC1_CLK_ENABLE();

  ADC_ChannelConfTypeDef sConfig = {0};

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode          = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode    = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ExternalTrigConv      = ADC_EXTERNALTRIGCONV_T3_TRGO;
  hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion       = 1;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();

  sConfig.Channel      = ADC_CHANNEL_0; // PA0
  sConfig.Rank         = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_15CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) Error_Handler();
}

/* ---- ADC2: канал IN1 (PA1), внешний триггер от TIM3 TRGO ---- */
static void MX_ADC2_Init(void)
{
  __HAL_RCC_ADC2_CLK_ENABLE();

  ADC_ChannelConfTypeDef sConfig = {0};

  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc2.Init.Resolution            = ADC_RESOLUTION_12B;
  hadc2.Init.ScanConvMode          = ADC_SCAN_DISABLE;
  hadc2.Init.ContinuousConvMode    = DISABLE;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc2.Init.ExternalTrigConv      = ADC_EXTERNALTRIGCONV_T3_TRGO;
  hadc2.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
  hadc2.Init.NbrOfConversion       = 1;
  hadc2.Init.DMAContinuousRequests = ENABLE;
  hadc2.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc2) != HAL_OK) Error_Handler();

  sConfig.Channel      = ADC_CHANNEL_1; // PA1
  sConfig.Rank         = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_15CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK) Error_Handler();
}

/* ---- ADC3: канал IN4 (PF6), внешний триггер от TIM3 TRGO ---- */
static void MX_ADC3_Init(void)
{
  __HAL_RCC_ADC3_CLK_ENABLE();

  ADC_ChannelConfTypeDef sConfig = {0};

  hadc3.Instance = ADC3;
  hadc3.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc3.Init.Resolution            = ADC_RESOLUTION_12B;
  hadc3.Init.ScanConvMode          = ADC_SCAN_DISABLE;
  hadc3.Init.ContinuousConvMode    = DISABLE;
  hadc3.Init.DiscontinuousConvMode = DISABLE;
  hadc3.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc3.Init.ExternalTrigConv      = ADC_EXTERNALTRIGCONV_T3_TRGO;
  hadc3.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
  hadc3.Init.NbrOfConversion       = 1;
  hadc3.Init.DMAContinuousRequests = ENABLE;
  hadc3.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc3) != HAL_OK) Error_Handler();

  sConfig.Channel      = ADC_CHANNEL_4; // PF6
  sConfig.Rank         = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_15CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc3, &sConfig) != HAL_OK) Error_Handler();
}

/* ---- USART3: 115200 8N1, DMA TX включён в CubeMX ---- */
static void MX_USART3_UART_Init(void)
{
  __HAL_RCC_USART3_CLK_ENABLE();

  huart3.Instance = USART3;
  huart3.Init.BaudRate   = UART_BAUD;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits   = UART_STOPBITS_1;
  huart3.Init.Parity     = UART_PARITY_NONE;
  huart3.Init.Mode       = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl  = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK) Error_Handler();
}

/* ---- TIM3: TRGO на Update, частота = g_sample_rate_hz ---- */
static void MX_TIM3_Init(uint32_t sample_rate_hz)
{
  __HAL_RCC_TIM3_CLK_ENABLE();

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 1000 - 1; // временно, будет пересчитано
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK) Error_Handler();

  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK) Error_Handler();

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE; // ключевой момент: TRGO = Update
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK) Error_Handler();

  Recalc_TIM3_Rate(sample_rate_hz);
}

/* ============================== Конец файла ================================== */
