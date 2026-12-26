#ifndef HOST_HAL_H
#define HOST_HAL_H
#include <stdint.h>
#include <stddef.h>
#define HAL_UART_STATE_READY 0U
#define HAL_UART_STATE_BUSY_RX 1U
typedef struct { int instance; uint32_t RxState; uint32_t ErrorCode; } UART_HandleTypeDef;
typedef struct TIM_HandleTypeDef TIM_HandleTypeDef;
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
/* 舵机驱动的最小定时器替身，供直接CCR脉宽输出回归测试使用。 */
struct TIM_HandleTypeDef {
    void *Instance;
    struct { uint32_t Prescaler,CounterMode,Period,AutoReloadPreload; } Init;
};
typedef struct { uint32_t APB1CLKDivider,APB2CLKDivider; } RCC_ClkInitTypeDef;
#define TIM1 ((void *)1)
#define TIM3 ((void *)3)
#define TIM6 ((void *)6)
#define TIM6_DAC_IRQn 6
#define TIM_CHANNEL_1 1U
#define TIM_CHANNEL_3 3U
#define TIM_COUNTERMODE_UP 0U
#define TIM_AUTORELOAD_PRELOAD_DISABLE 0U
#define RCC_APB1_DIV1 1U
#define RCC_APB2_DIV1 1U
#define TIM_FLAG_UPDATE 1U
#define __HAL_RCC_TIM6_CLK_ENABLE() ((void)0)
#define __HAL_TIM_CLEAR_FLAG(t,f) ((void)(t),(void)(f))
#define __HAL_TIM_SET_COMPARE(t,c,v) Host_SetCompare(t,c,v)
void Host_SetCompare(TIM_HandleTypeDef *,uint32_t,uint32_t);
void HAL_RCC_GetClockConfig(RCC_ClkInitTypeDef *,uint32_t *);
uint32_t HAL_RCC_GetPCLK1Freq(void);
uint32_t HAL_RCC_GetPCLK2Freq(void);
HAL_StatusTypeDef HAL_TIM_Base_Init(TIM_HandleTypeDef *);
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *,uint32_t);
void HAL_TIM_IRQHandler(TIM_HandleTypeDef *);
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *);
#define HAL_MAX_DELAY UINT32_MAX
#define USART3_IRQn 0
#define USART1_IRQn 3
#define UART4_IRQn 1
#define UART7_IRQn 2
#define __HAL_UART_CLEAR_OREFLAG(x) ((void)(x))
#define __HAL_UART_CLEAR_NEFLAG(x) ((void)(x))
#define __HAL_UART_CLEAR_FEFLAG(x) ((void)(x))
#define __HAL_UART_CLEAR_PEFLAG(x) ((void)(x))
#define UART_RXDATA_FLUSH_REQUEST 1U
#define __HAL_UART_SEND_REQ(x, y) ((void)(x), (void)(y))
static inline void HAL_NVIC_SetPriority(int irq, int priority, int sub) { (void)irq; (void)priority; (void)sub; }
static inline void HAL_NVIC_EnableIRQ(int irq) { (void)irq; }
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t state) { (void)state; }
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *, uint8_t *, uint16_t, uint32_t);
HAL_StatusTypeDef HAL_UART_Receive(UART_HandleTypeDef *, uint8_t *, uint16_t, uint32_t);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *, uint8_t *, uint16_t);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);
#endif
