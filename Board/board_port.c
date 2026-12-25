#include "board_port.h"
#include "board_config.h"
#include "motor_at8236.h"
#include "encoder.h"
#include "stm32f4xx.h"

/* TIM7 管理控制状态；前台用短临界区提交识别结果及启停请求。 */
static Car car;
static volatile uint32_t milliseconds;
static uint16_t previous1, previous2;

void Board_Init(void)
{
    RCC_ClocksTypeDef clocks;
    TIM_TimeBaseInitTypeDef tb;
    uint32_t timer_clock;
    Car_Init(&car); milliseconds = 0;
    Motor8236_Init();
    /* TIM5/TIM1 自由计数，由 TIM7 统一做差。课堂版 TIM6 清零采样不能同时启用。 */
    Encoder_Init();
    previous1 = (uint16_t)TIM5->CNT; previous2 = (uint16_t)TIM1->CNT;
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE);
    RCC_GetClocksFreq(&clocks);
    timer_clock = clocks.PCLK1_Frequency;
    if (RCC->CFGR & RCC_CFGR_PPRE1) timer_clock *= 2U;
    TIM_TimeBaseStructInit(&tb);
    /* 定时器分频到 10 kHz，计满 50 次触发一次更新，周期为 5 ms。 */
    tb.TIM_Prescaler = (uint16_t)(timer_clock / 10000U - 1U);
    tb.TIM_Period = 49U;
    TIM_TimeBaseInit(TIM7, &tb);
    TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
    NVIC_SetPriority(TIM7_IRQn, 1U);
    NVIC_ClearPendingIRQ(TIM7_IRQn);
    NVIC_EnableIRQ(TIM7_IRQn);
    TIM_ITConfig(TIM7, TIM_IT_Update, ENABLE);
    TIM_Cmd(TIM7, ENABLE);
}
uint32_t Board_Millis(void) { return milliseconds; }
void TIM7_IRQHandler(void)
{
    uint16_t n1, n2;
    int32_t d1, d2;
    float out1, out2;
    if (TIM_GetITStatus(TIM7, TIM_IT_Update) == RESET) return;
    TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
    milliseconds += 5U;
    n1 = (uint16_t)TIM5->CNT; n2 = (uint16_t)TIM1->CNT;
    /* 先按 16 位回绕做差，再转成有符号数保留车轮方向。 */
    d1 = (int16_t)(uint16_t)(n1 - previous1);
    d2 = (int16_t)(uint16_t)(n2 - previous2);
    previous1 = n1; previous2 = n2;
    d1 *= BOARD_ENCODER1_SIGN; d2 *= BOARD_ENCODER2_SIGN;
#if BOARD_LEFT_CHANNEL == 1
    /* 控制层使用逻辑左、右轮，再把输出映射回 U6/U7。 */
    Car_Tick5ms(&car, d1, d2, milliseconds);
    out1 = car.duty_l; out2 = car.duty_r;
#else
    Car_Tick5ms(&car, d2, d1, milliseconds);
    out1 = car.duty_r; out2 = car.duty_l;
#endif
    Motor8236_Set(out1 * BOARD_MOTOR1_SIGN, out2 * BOARD_MOTOR2_SIGN);
}
void Board_SubmitVision(const VisionResult *result)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq(); Car_SetVision(&car, result); __set_PRIMASK(mask);
}
void Board_SubmitGyro(float rate_rad_s, uint32_t sample_ms)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    Car_SetGyro(&car, rate_rad_s, sample_ms);
    __set_PRIMASK(mask);
}
int Board_Start(void)
{
    int accepted;
    uint32_t mask = __get_PRIMASK();
    __disable_irq(); accepted = Car_Start(&car, milliseconds); __set_PRIMASK(mask);
    return accepted;
}
void Board_Stop(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq(); Car_Stop(&car); Motor8236_Set(0.0f, 0.0f); __set_PRIMASK(mask);
}
void Board_GetStatus(BoardStatus *s)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    s->mode = car.mode; s->fault = car.fault;
    s->target_l = car.target_l; s->target_r = car.target_r;
    s->speed_l = car.speed_l; s->speed_r = car.speed_r;
    s->duty_l = car.duty_l; s->duty_r = car.duty_r;
    __set_PRIMASK(mask);
}
