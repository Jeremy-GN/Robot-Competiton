/*
Author: Jeremy Njuguna
CPEG222 basic_input, 11/12/2026
NucleoF446ZE CMSIS STM32F446ZE
Sets up the basic inputs of the STM32F446ZE Shield
*/

#include "stm32f4xx.h" 
#include "basic_input.h"

// Ports
#define BTN_PORT_E GPIOE
#define BTN_PORT_F GPIOF
#define SW_PORT GPIOC
#define POT_PORT GPIOC

// ADC
#define ADC_CHANNEL 12 // Pathway for analog signal to be fed into ADC
#define ADC_SAMPLES 16 // Number of measurements of analog signal
#define MIN_SHIFT_INTERVAL 1
#define MAX_SHIFT_INTERVAL 4000

void BTN_Init(void){
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN; // R, D button 
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOFEN; //L, C, U button

    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN; // Enable system configuration clock

    // Configure button pins to input mode (00)
    BTN_PORT_E->MODER &= ~(0xF << (BTN_DOWN * 2));
    BTN_PORT_F->MODER &= ~(0x3F << (BTN_UP * 2));

    //Configure external interrupt for the button
    //Clear EXTIx bits
    SYSCFG->EXTICR[1] &= ~(0xFFFUL << (4U));
    SYSCFG->EXTICR[2] &= ~(0xFFUL  << (0U));
    //Map EXTI line to ports and pins for buttons
    SYSCFG->EXTICR[1] |= SYSCFG_EXTICR2_EXTI5_PE;
    SYSCFG->EXTICR[1] |= SYSCFG_EXTICR2_EXTI6_PE;
    SYSCFG->EXTICR[1] |= SYSCFG_EXTICR2_EXTI7_PF;
    SYSCFG->EXTICR[2] |= SYSCFG_EXTICR3_EXTI8_PF;
    SYSCFG->EXTICR[2] |= SYSCFG_EXTICR3_EXTI9_PF;
    EXTI->IMR |= (0x1F << BTN_DOWN); // Unmask the interrupt
    EXTI->RTSR |= (0x1F << BTN_DOWN); // Trigger on rising edge
    NVIC_EnableIRQ(EXTI9_5_IRQn); //Enable EXTI line interrupt in Nested Vectored Interrupt Controller
}

void SW_Init(void){
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN; // Switches
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN; // Enable system configuration clock
    SW_PORT->MODER &= ~(0xFF << SW1 * 2); // Set switch pins to input mode (00)
}

void POT_Init(void){
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN; // Potentiometer
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN; // Enable system configuration clock
    
    POT_PORT->MODER &= ~(0x3 << (POT_PIN* 2));
    POT_PORT->MODER |= (0x3 << (POT_PIN * 2)); // Set analog pins to analog mode (11)

    // Initalizing ADC
    RCC->APB2ENR |= RCC_APB2ENR_ADC3EN; // Enabling ADC clock
    ADC3->SQR3 = ADC_CHANNEL; // Selecting Channel
    ADC3->SMPR1 = ADC_SMPR1_SMP12_0 | ADC_SMPR1_SMP12_1; // Sample time 56 cycles
    ADC3->CR2 = ADC_CR2_ADON; // Enables ADC. Conversion takes place continuously until cleared

}