#include "io.h"
static TIM_HandleTypeDef timer;
volatile uint32_t fatal_line;

void pwm_off(void)
{
    if (__HAL_RCC_TIM3_IS_CLK_ENABLED()) {
        TIM3->CCER = 0;
        TIM3->CR1 &= ~TIM_CR1_CEN;
    }
}

/* 严重错误先停 PWM，再将故障码留在 fatal_line，便于用 SWD 查看。 */
static void panic(uint32_t reason)
{
    __disable_irq();
    pwm_off();
    fatal_line = reason;
    for (;;) __WFI();
}
void require_ok(HAL_StatusTypeDef s) { if (s!=HAL_OK) panic(100u+(unsigned)s); }
void HardFault_Handler(void) { panic(3); }
void NMI_Handler(void) { panic(2); }
void SysTick_Handler(void) { HAL_IncTick(); }

void pin(GPIO_TypeDef *port, uint16_t mask, uint32_t mode, uint32_t pull)
{
    GPIO_InitTypeDef cfg = {.Pin=mask,.Mode=mode,.Pull=pull,.Speed=GPIO_SPEED_FREQ_HIGH};
    HAL_GPIO_Init(port,&cfg);
}

static void clocks(void)
{
    /* 内部 HSI 8 MHz / 2 * 16 = 64 MHz，APB1 32 MHz，TIM3 64 MHz。 */
    RCC_OscInitTypeDef osc = {
        .OscillatorType=RCC_OSCILLATORTYPE_HSI, .HSIState=RCC_HSI_ON,
        .HSICalibrationValue=RCC_HSICALIBRATION_DEFAULT,
        .PLL={.PLLState=RCC_PLL_ON,.PLLSource=RCC_PLLSOURCE_HSI_DIV2,.PLLMUL=RCC_PLL_MUL16}
    };
    require_ok(HAL_RCC_OscConfig(&osc));
    RCC_ClkInitTypeDef clk = {
        .ClockType=RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2,
        .SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK,.AHBCLKDivider=RCC_SYSCLK_DIV1,
        .APB1CLKDivider=RCC_HCLK_DIV2,.APB2CLKDivider=RCC_HCLK_DIV1
    };
    require_ok(HAL_RCC_ClockConfig(&clk,FLASH_LATENCY_2));
    __HAL_RCC_ADC_CONFIG(RCC_ADCPCLK2_DIV8);
    if (HAL_RCC_GetPCLK1Freq()!=32000000 || SystemCoreClock!=64000000) panic(4);
}

void peripherals(void)
{
    require_ok(HAL_Init());
    clocks();
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    uart_init();
    /* 学习板 PA6、PA7、PB0 接 RGB，到此返回，不把它们切换成舵机信号。 */
    if (!PRODUCT) return;
    HAL_GPIO_WritePin(GPIOB,LED_LOW|LED_AUTO|LED_IMU,GPIO_PIN_SET);
    pin(GPIOB,LED_LOW|LED_AUTO|LED_IMU,GPIO_MODE_OUTPUT_PP,GPIO_NOPULL);
    pin(GPIOB,KEY_MODE|KEY_MINUS|KEY_PLUS,GPIO_MODE_INPUT,GPIO_PULLUP);
    /* 上电先设为下拉输入。通过启动检查后，pwm_begin 只切换获准的通道。 */
    pin(GPIOA,YAW_PIN|PITCH_PIN,GPIO_MODE_INPUT,GPIO_PULLDOWN);
    pin(GPIOB,AUX_PIN,GPIO_MODE_INPUT,GPIO_PULLDOWN);
    __HAL_RCC_TIM3_CLK_ENABLE();
    timer.Instance = TIM3;
    /* 64 MHz / (63 + 1) = 1 MHz，每计数一次为 1 µs。
     * 定时器从 0 数到 ARR，故周期为 FRAME_US 时应写 FRAME_US - 1。 */
    timer.Init = (TIM_Base_InitTypeDef){
        .Prescaler=63, .Period=FRAME_US-1, .CounterMode=TIM_COUNTERMODE_UP,
        .ClockDivision=TIM_CLOCKDIVISION_DIV1, .AutoReloadPreload=TIM_AUTORELOAD_PRELOAD_ENABLE
    };
    require_ok(HAL_TIM_PWM_Init(&timer));
    TIM_OC_InitTypeDef oc = {.OCMode=TIM_OCMODE_PWM1,.Pulse=0,.OCPolarity=TIM_OCPOLARITY_HIGH};
    require_ok(HAL_TIM_PWM_ConfigChannel(&timer,&oc,TIM_CHANNEL_1));
    require_ok(HAL_TIM_PWM_ConfigChannel(&timer,&oc,TIM_CHANNEL_2));
    require_ok(HAL_TIM_PWM_ConfigChannel(&timer,&oc,TIM_CHANNEL_3));
}

bool pwm_begin(void)
{
    if (!PRODUCT || !(ENABLE_AXES || CH3_SCOPE_ONLY)) return false;
    if (ENABLE_AXES & 1) {
        pin(GPIOA,YAW_PIN,GPIO_MODE_AF_PP,GPIO_NOPULL);
        require_ok(HAL_TIM_PWM_Start(&timer,TIM_CHANNEL_1));
    }
    if (ENABLE_AXES & 2) {
        pin(GPIOA,PITCH_PIN,GPIO_MODE_AF_PP,GPIO_NOPULL);
        require_ok(HAL_TIM_PWM_Start(&timer,TIM_CHANNEL_2));
    }
    if (CH3_SCOPE_ONLY) {
        pin(GPIOB,AUX_PIN,GPIO_MODE_AF_PP,GPIO_NOPULL);
        require_ok(HAL_TIM_PWM_Start(&timer,TIM_CHANNEL_3));
        __HAL_TIM_SET_COMPARE(&timer,TIM_CHANNEL_3,CH3_US);
    }
    return true;
}

void pwm_update(const Gimbal *g)
{
    if (ENABLE_AXES & 1) __HAL_TIM_SET_COMPARE(&timer,TIM_CHANNEL_1,pulse_us(&axis[0],g->pos[0]));
    if (ENABLE_AXES & 2) __HAL_TIM_SET_COMPARE(&timer,TIM_CHANNEL_2,pulse_us(&axis[1],g->pos[1]));
}

uint8_t read_buttons(void)
{
    if (!PRODUCT) return 0;
    /* 上拉输入按下为低。先反相，再整理成控制层约定的三位按键掩码。 */
    uint32_t low = ~GPIOB->IDR;
    return ((low & KEY_MODE)?1:0) | ((low & KEY_MINUS)?2:0) | ((low & KEY_PLUS)?4:0);
}
void indicators(bool alarm, bool automatic, bool online)
{
    if (!PRODUCT) return;
    HAL_GPIO_WritePin(GPIOB,LED_LOW,alarm?GPIO_PIN_RESET:GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB,LED_AUTO,automatic?GPIO_PIN_RESET:GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB,LED_IMU,online?GPIO_PIN_RESET:GPIO_PIN_SET);
}
