#include "io.h"
static ADC_HandleTypeDef adc;
static I2C_HandleTypeDef bus;
Battery battery;
Imu imu;
/* I²C 回调只报告结果，主循环推进阶段。0 等待，1 完成，-1 出错。 */
static volatile int event;
static uint8_t data[14];
static uint32_t started, delay_ms, adc_ms;
static bool busy, converting;
static enum { IDENTIFY, WAKE, READ_AXES } phase;

void I2C1_EV_IRQHandler(void) { HAL_I2C_EV_IRQHandler(&bus); }
void I2C1_ER_IRQHandler(void) { HAL_I2C_ER_IRQHandler(&bus); }
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *h) { if (h==&bus) event=1; }
void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *h) { if (h==&bus) event=1; }
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *h) { if (h==&bus) event=-1; }

static void bus_init(void)
{
    HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);
    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();
    bus = (I2C_HandleTypeDef){.Instance=I2C1,
        .Init={.ClockSpeed=100000,.DutyCycle=I2C_DUTYCYCLE_2,
               .AddressingMode=I2C_ADDRESSINGMODE_7BIT,
               .DualAddressMode=I2C_DUALADDRESS_DISABLE,
               .GeneralCallMode=I2C_GENERALCALL_DISABLE,
               .NoStretchMode=I2C_NOSTRETCH_DISABLE}};
    require_ok(HAL_I2C_Init(&bus));
    event = 0;
    HAL_NVIC_ClearPendingIRQ(I2C1_EV_IRQn);
    HAL_NVIC_ClearPendingIRQ(I2C1_ER_IRQn);
    HAL_NVIC_SetPriority(I2C1_EV_IRQn,3,0);
    HAL_NVIC_SetPriority(I2C1_ER_IRQn,3,0);
    HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
}

void sensors_init(void)
{
    if (!PRODUCT) return;
    __HAL_RCC_ADC1_CLK_ENABLE();
    pin(GPIOA,BATT_PIN,GPIO_MODE_ANALOG,GPIO_NOPULL);
    adc.Instance = ADC1;
    adc.Init = (ADC_InitTypeDef){
        .ScanConvMode=ADC_SCAN_DISABLE,.ContinuousConvMode=DISABLE,
        .DiscontinuousConvMode=DISABLE,.ExternalTrigConv=ADC_SOFTWARE_START,
        .DataAlign=ADC_DATAALIGN_RIGHT,.NbrOfConversion=1
    };
    require_ok(HAL_ADC_Init(&adc));
    ADC_ChannelConfTypeDef channel = {.Channel=BATT_CHANNEL,.Rank=ADC_REGULAR_RANK_1,
                                     .SamplingTime=ADC_SAMPLETIME_239CYCLES_5};
    require_ok(HAL_ADC_ConfigChannel(&adc,&channel));
    require_ok(HAL_ADCEx_Calibration_Start(&adc));
    __HAL_AFIO_REMAP_I2C1_ENABLE(); /* PB6/7 接 LED，必须换到 PB8/9 */
    __HAL_AFIO_REMAP_SWJ_ENABLE(); /* 显式保留 SWD/JTAG */
    pin(GPIOB,I2C_PINS,GPIO_MODE_AF_OD,GPIO_NOPULL);
    __HAL_RCC_I2C1_CLK_ENABLE();
    bus_init();
    started = HAL_GetTick();
    delay_ms = 120;
}

/* 异常后重建 I²C 外设并延后重新识别，给其余任务留出时间。 */
static void retry(uint32_t now)
{
    ++imu.errors;
    imu.online = false;
    phase = IDENTIFY;
    busy = false;
    bus_init();
    started = now;
    delay_ms = 500;
}

/* MPU6500 的每个轴先发高字节，与 ArmorLink 的小端顺序不同。 */
static int16_t be16(unsigned i)
{
    return (int16_t)((data[i]<<8)|data[i+1]);
}

/* 识别 WHO_AM_I → 唤醒 → 周期读取六轴。每轮只处理一次完成或发起一次传输，
 * 通过时间差等待上电、唤醒和重试，期间主循环仍能处理串口与按键。 */
static void poll_imu(uint32_t now)
{
    if (busy) {
        if (event < 0 || now-started >= 20) { retry(now); return; }
        if (!event) return;
        __DMB();
        busy = false;
        started = now;
        if (phase == IDENTIFY) {
            imu.id = data[0];
            if (imu.id != 0x70) { retry(now); return; }
            phase = WAKE;
            delay_ms = 2;
        } else if (phase == WAKE) {
            phase = READ_AXES;
            delay_ms = 100;
        } else {
            /* 14 字节中偏移 6、7 为温度，跳过后读取陀螺仪。 */
            imu.ax=be16(0); imu.ay=be16(2); imu.az=be16(4);
            imu.gx=be16(8); imu.gy=be16(10); imu.gz=be16(12);
            ++imu.reads;
            imu.online = true;
            delay_ms = 40;
        }
        return;
    }
    if (now-started < delay_ms) return;
    /* 预查 BUSY，避免进入 HAL 内部忙等。总线异常只做限频重试。 */
    if (__HAL_I2C_GET_FLAG(&bus,I2C_FLAG_BUSY)) { retry(now); return; }
    started = now;
    busy = true;
    event = 0;
    HAL_StatusTypeDef rc;
    if (phase==WAKE) {
        data[0] = 1;
        rc=HAL_I2C_Mem_Write_IT(&bus,IMU_ADDR7<<1,0x6b,I2C_MEMADD_SIZE_8BIT,data,1);
    } else {
        rc=HAL_I2C_Mem_Read_IT(&bus,IMU_ADDR7<<1,phase==IDENTIFY?0x75:0x3b,
                               I2C_MEMADD_SIZE_8BIT,data,phase==IDENTIFY?1:14);
    }
    if (rc!=HAL_OK) retry(now);
}

void sensors(uint32_t now)
{
    if (!PRODUCT) return;
    /* 到期启动单次 ADC 转换，下一轮见 EOC 再取值。上次未完成时先撤销有效标记。 */
    if (converting && __HAL_ADC_GET_FLAG(&adc,ADC_FLAG_EOC)) {
        sample(&battery,(uint16_t)HAL_ADC_GetValue(&adc),now);
        converting = false;
    }
    if (now-adc_ms >= 50) {
        adc_ms = now;
        if (converting) battery.valid = false;
        converting = HAL_ADC_Start(&adc)==HAL_OK;
    }
    poll_imu(now);
}
