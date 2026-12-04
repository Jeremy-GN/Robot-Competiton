/*
Author: Jeremy Njuguna
CPEG222 continuous_servo, 11/12/2026
NucleoF446ZE CMSIS STM32F446ZE
Generates a 50 Hz PWM signal to control continuous rotation servos (Parallax Feedback 360). The pulse width sets speed and direction, not position.
*/

#include "stm32f4xx.h" 
#include "continuous_servo.h"

#define SERVO_PORT     GPIOD
#define SERVO1_PIN      12             // PD12 = TIM4_CH1 (AF2), robot PWM1
#define SERVO3_PIN      14             // PD14 = TIM4_CH3 (AF2), robot PWM3
#define FB1_PIN         13
#define FB3_PIN         9
#define TIMER_CLOCK    90000000UL      // TIM4 clock at 180 MHz SYSCLK (APB1 45 MHz x 2)
#define PWM_PERIOD_US  20000           // 20,000 us = 20 ms period = 50 Hz

void PWM_Init(void){
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;

    // Set PD12 & PD14 to alternate function mode (10)
    SERVO_PORT->MODER &= ~(0x3 << (SERVO1_PIN * 2));
    SERVO_PORT->MODER |=  (0x2 << (SERVO1_PIN * 2));
    SERVO_PORT->MODER &= ~(0x3 << (SERVO3_PIN * 2));
    SERVO_PORT->MODER |=  (0x2 << (SERVO3_PIN * 2));
    // Select AF2 (TIM4_CH1 & TIM4_CH3). Pins 8-15 use AFR[1], so subtract 8
    SERVO_PORT->AFR[1] &= ~(0xF << ((SERVO1_PIN - 8) * 4));
    SERVO_PORT->AFR[1] |=  (0x2 << ((SERVO1_PIN - 8) * 4));
    SERVO_PORT->AFR[1] &= ~(0xF << ((SERVO3_PIN - 8) * 4));
    SERVO_PORT->AFR[1] |=  (0x2 << ((SERVO3_PIN - 8) * 4));
    // Configure TIM4 for PWM output both channels
    TIM4->CCR3 = 1500;                // pulse width in us
    TIM4->CCR1 = 1500;                // pulse width in us

    TIM4->PSC = (TIMER_CLOCK / 1000000UL) - 1;   // 90 MHz / 90 = 1 MHz timer clock (1 us per tick)
    TIM4->ARR = PWM_PERIOD_US - 1;               // 20,000 ticks = 20 ms period (50 Hz) 

    TIM4->CCMR1 &= ~(TIM_CCMR1_CC1S | TIM_CCMR1_OC1M);
    TIM4->CCMR1 |= (6 << TIM_CCMR1_OC1M_Pos);   // pwm mode 1
    TIM4->CCMR2 &= ~(TIM_CCMR2_CC3S | TIM_CCMR2_OC3M);
    TIM4->CCMR2 |= (6 << TIM_CCMR2_OC3M_Pos);   // pwm mode 1
    TIM4->CCER |= TIM_CCER_CC1E | TIM_CCER_CC3E;
    TIM4->EGR = TIM_EGR_UG;
    TIM4->CR1 |= TIM_CR1_CEN;
}

void Capture_Init(void) {
    // Clocks
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    // PE9 & PE13 to alternate function, af1 = tim1
    GPIOE->MODER &= ~(0x3 << (FB1_PIN * 2));
    GPIOE->MODER |=  (0x2 << (FB1_PIN * 2));
    GPIOE->AFR[1] &= ~(0xF << ((FB1_PIN - 8) * 4));
    GPIOE->AFR[1] |=  (0x1 << ((FB1_PIN - 8) * 4));
    GPIOE->MODER &= ~(0x3 << (FB3_PIN * 2));
    GPIOE->MODER |=  (0x2 << (FB3_PIN * 2));
    GPIOE->AFR[1] &= ~(0xF << ((FB3_PIN - 8) * 4));
    GPIOE->AFR[1] |=  (0x1 << ((FB3_PIN - 8) * 4));
    // Free running timer
    TIM1->PSC = 179;                            // 180 MHz / 180 = 1 us per tick
    TIM1->ARR = 0xFFFF;                         // wraps every 65.5 ms
    // Ch1 and ch3 capture both edges
    TIM1->CCMR1 &= ~TIM_CCMR1_CC1S;
    TIM1->CCMR1 |= TIM_CCMR1_CC1S_0;            // cc1s = 01, ch1 input is tim1
    TIM1->CCER |= TIM_CCER_CC1P | TIM_CCER_CC1NP; // cc1np:cc1p = 11, capture on rising and falling edges
    TIM1->CCER |= TIM_CCER_CC1E;                // enable capture on ch1
    
    TIM1->CCMR2 &= ~TIM_CCMR2_CC3S;
    TIM1->CCMR2 |= TIM_CCMR2_CC3S_0;  // CC3 mapped to TI3
    TIM1->CCER |= TIM_CCER_CC3P | TIM_CCER_CC3NP; // both edges
    TIM1->CCER |= TIM_CCER_CC3E;                  // enable CH3 capture
    // Interrupt on every captured edge
    TIM1->DIER |= TIM_DIER_CC1IE;
    TIM1->DIER |= TIM_DIER_CC3IE;  
    NVIC_SetPriority(TIM1_CC_IRQn, 1);
    NVIC_EnableIRQ(TIM1_CC_IRQn);

    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0;                               // clear flags from setup
    TIM1->CR1 |= TIM_CR1_CEN;
}