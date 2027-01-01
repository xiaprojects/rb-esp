#pragma once


#include <stdio.h>
#include "driver/i2c.h"
#include "../RB/RB02_Defines.h"

#include "Buzzer.h"

#define TCA9554_EXIO1 0x01
#define TCA9554_EXIO2 0x02
#define TCA9554_EXIO3 0x03
#define TCA9554_EXIO4 0x04
#define TCA9554_EXIO5 0x05
#define TCA9554_EXIO6 0x06
#define TCA9554_EXIO7 0x07
#define TCA9554_EXIO8 0x08

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_146
#define I2C_MASTER_SDA_IO           11                      // LCD-1.46
#elif RB_02_DISPLAY_SIZE == RB_02_DISPLAY_35
#define I2C_MASTER_SDA_IO           8                       // LCD-3.5: GPIO15 is the audio word clock
#else
#define I2C_MASTER_SDA_IO           15     
#endif
#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_146
#define I2C_MASTER_SCL_IO           10                      // LCD-1.46
#elif RB_02_DISPLAY_SIZE == RB_02_DISPLAY_17
#define I2C_MASTER_SCL_IO           14                      // AMOLED-1.75: GPIO7 is panel QSPI D3
#else
#define I2C_MASTER_SCL_IO           7  
#endif
#define I2C_MASTER_NUM              0                       // Specify the I2C bus port to use. ESP32 chips typically have two I2C bus ports: I2C_NUM_0 and I2C_NUM_1
#define I2C_MASTER_FREQ_HZ          400000                  // I2C master clock frequency, set to 400KHz 
#define I2C_MASTER_TIMEOUT_MS       1000

/****************************************************** The macro defines the TCA9554PWR information ******************************************************/ 

#define TCA9554_ADDRESS             0x20                    // TCA9554PWR I2C address
// TCA9554PWR寄存器地址
#define TCA9554_INPUT_REG           0x00                    // Input register,input level
#define TCA9554_OUTPUT_REG          0x01                    // Output register, high and low level output 
#define TCA9554_Polarity_REG        0x02                    // The Polarity Inversion register (register 2) allows polarity inversion of pins defined as inputs by the Configuration register.  
#define TCA9554_CONFIG_REG          0x03                    // Configuration register, mode configuration


// esp_err_t i2c_master_init(void);                            // Example Initialize I2C to host mode
/*****************************************************  Operation register REG   ****************************************************/   
uint8_t Read_REG(uint8_t REG);                              // Read the value of the TCA9554PWR register REG
void Write_REG(uint8_t REG,uint8_t Data);                   // Write Data to the REG register of the TCA9554PWR
/********************************************************** Set EXIO mode **********************************************************/       
void Mode_EXIO(uint8_t Pin,uint8_t State);                  // Set the mode of the TCA9554PWR Pin. The default is Output mode (output mode or input mode). State: 0= Output mode 1= input mode   
void Mode_EXIOS(uint8_t PinState);                          // Set the mode of the 7 pins from the TCA9554PWR with PinState  
/********************************************************** Read EXIO status **********************************************************/       
uint8_t Read_EXIO(uint8_t Pin);                             // Read the level of the TCA9554PWR Pin
uint8_t Read_EXIOS(void);                                   // Read the level of all pins of TCA9554PWR, the default read input level state, want to get the current IO output state, pass the parameter TCA9554_OUTPUT_REG, such as Read_EXIOS(TCA9554_OUTPUT_REG);
/********************************************************** Set the EXIO output status **********************************************************/  
void Set_EXIO(uint8_t Pin,uint8_t State);                   // Sets the level state of the Pin without affecting the other pins
void Set_EXIOS(uint8_t PinState);                           // Set 7 pins to the PinState state such as :PinState=0x23, 0010 0011 state (the highest bit is not used)
/********************************************************** Flip EXIO state **********************************************************/  
void Set_Toggle(uint8_t Pin);                               // Flip the level of the TCA9554PWR Pin
/********************************************************* TCA9554PWR Initializes the device ***********************************************************/  
void TCA9554PWR_Init(uint8_t PinState);                     // Set the seven pins to PinState state, for example :PinState=0x23, 0010 0011 State (the highest bit is not used) (Output mode or input mode) 0= Output mode 1= Input mode. The default value is output mode

esp_err_t EXIO_Init(void);

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_40
// ESP32-S3-Touch-LCD-4: no TCA9554, a CH32V003 helper at 0x24 with its own pin roles. EXIO_Init() brings it up;
// Set_EXIO() must not be used on this board, call the CH32_* functions instead.
#include "CH32V003.h"
#endif

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_35
// Waveshare ESP32-S3-Touch-LCD-3.5 expander roles. Driver numbering: TCA9554_EXIOn = port Pn-1 = schematic "EXIO(n-1)".
// Inputs: P0 CAM_PWDN (camera unused, left on its pull-down), P2 TP_INT, P3 SD_CD, P4 RTC_INT, P5 AXP_IRQ, P6 PWR button.
#define TCA9554_35_LCD_RST          TCA9554_EXIO2           // P1, output: LCD and touch reset, active low
#define TCA9554_35_PA_CTRL          TCA9554_EXIO8           // P7, output: speaker amplifier enable, kept low (off)
#define TCA9554_35_CONFIG           0x7D                    // Config register, bit = 1 is input: P1 and P7 outputs
#define TCA9554_35_OUTPUT           0x7F                    // Reset released, amplifier off
#endif

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_146
// Waveshare ESP32-S3-Touch-LCD-1.46 expander roles. EXIO4 and EXIO5 are driven by the QMI8658 interrupts;
// EXIO6 to EXIO8 have no documented role, so they stay inputs too.
#define TCA9554_146_TP_RST          TCA9554_EXIO1           // P0, output: touch reset, active low
#define TCA9554_146_LCD_RST         TCA9554_EXIO2           // P1, output: LCD reset, active low
#define TCA9554_146_SD_D3           TCA9554_EXIO3           // P2, output: high, or the card starts in SPI mode
#define TCA9554_146_CONFIG          0xF8                    // Config register, bit = 1 is input: P0-P2 outputs
#endif

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_17
// Waveshare ESP32-S3-Touch-AMOLED-1.75 expander roles. Driver numbering: TCA9554_EXIOn = register bit n-1 = port Pn-1.
// P0-P2 (EXIO1-3) are free test points.
#define TCA9554_17_RTC_INT          TCA9554_EXIO4           // P3, input: PCF85063 INT
#define TCA9554_17_PWR_BUTTON       TCA9554_EXIO5           // P4, input: SYS_OUT, high while the PWR button is pressed
#define TCA9554_17_AXP_IRQ          TCA9554_EXIO6           // P5, input: AXP2101 IRQ
#define TCA9554_17_QMI_INT1         TCA9554_EXIO7           // P6, input: QMI8658 INT1
#define TCA9554_17_GPS_RST          TCA9554_EXIO8           // P7, output: LC76G reset on -G, held high (released)
#define TCA9554_17_CONFIG           0x7F                    // Config register, bit = 1 is input: P0-P6 inputs, P7 output

uint8_t EXIO_PowerButtonPressed(void);                      // 1 while the PWR button is pressed (P4)
#endif
