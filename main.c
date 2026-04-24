/******************************************************************************
 * File Name:   main.c
 *
 * Description: Example of how to use the PACSS Over Current Detection (OCD).
 *              This demonstrates how to configure and monitor the OCD to detect
 *              over current conditions using positive and negative comparators,
 *              and glitch filtering.
 *
 * Related Document: See README.md
 *
 ******************************************************************************
 * (c) 2026, Infineon Technologies AG, or an affiliate of Infineon
 * Technologies AG. All rights reserved.
 * This software, associated documentation and materials ("Software") is
 * owned by Infineon Technologies AG or one of its affiliates ("Infineon")
 * and is protected by and subject to worldwide patent protection, worldwide
 * copyright laws, and international treaty provisions. Therefore, you may use
 * this Software only as provided in the license agreement accompanying the
 * software package from which you obtained this Software. If no license
 * agreement applies, then any use, reproduction, modification, translation, or
 * compilation of this Software is prohibited without the express written
 * permission of Infineon.
 *
 * Disclaimer: UNLESS OTHERWISE EXPRESSLY AGREED WITH INFINEON, THIS SOFTWARE
 * IS PROVIDED AS-IS, WITH NO WARRANTY OF ANY KIND, EXPRESS OR IMPLIED,
 * INCLUDING, BUT NOT LIMITED TO, ALL WARRANTIES OF NON-INFRINGEMENT OF
 * THIRD-PARTY RIGHTS AND IMPLIED WARRANTIES SUCH AS WARRANTIES OF FITNESS FOR A
 * SPECIFIC USE/PURPOSE OR MERCHANTABILITY.
 * Infineon reserves the right to make changes to the Software without notice.
 * You are responsible for properly designing, programming, and testing the
 * functionality and safety of your intended application of the Software, as
 * well as complying with any legal requirements related to its use. Infineon
 * does not guarantee that the Software will be free from intrusion, data theft
 * or loss, or other breaches ("Security Breaches"), and Infineon shall have
 * no liability arising out of any Security Breaches. Unless otherwise
 * explicitly approved by Infineon, the Software may not be used in any
 * application where a failure of the Product or any consequences of the use
 * thereof can reasonably be expected to result in personal injury.
 *****************************************************************************/

/******************************************************************************
 * Include header files
 *****************************************************************************/
#include "cy_pdl.h"
#include "cybsp.h"
#include "cy_retarget_io.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

/******************************************************************************
 * Macros
 *****************************************************************************/
/* 25 degrees Celsius as room temperature represented in 12.20 fixed point */
#define ROOM_TEMPERATURE        (0x01900000)

/* VREFH is HPBGR = 1.2 [V]
 * Please measure VREFH by ADC if more precise value is needed
 */
#define VREFH_VOLTAGE           (1.2F)

/* Shunt resistance on the evaluation kit is 4.02 [Ohm] */
#define SHUNT_RESISTANCE        (4.02F)

/* OCD0 instance */
#define OCD0                    (0u)

/* ANSI escape code to clear screen and move cursor to home position */
const char clear_screen_sequence[] = "\x1b[2J\x1b[H";

/* Delay time for printf output */
#define WAIT_500_MS             (500u)

/******************************************************************************
 * Global Variables
 *****************************************************************************/
/* ADC data valid flag */
static volatile bool g_currentDataValid = false;

/* OCD interrupt flags  */
static volatile bool g_ocd0Trigger = false;
static volatile bool g_ocd0Unfiltered = false;
static volatile bool g_ocd0Fault = false;

/* Glitch filter count at the time of unfiltered interrupt */
static volatile int16_t g_glitchFilterCountUnfilteredIntr;

/* DCHAN interrupt configuration structure */
cy_stc_sysint_t dchan0IntrConfig =
{
    .intrSrc = (IRQn_Type)pacss_interrupts_dch_0_IRQn,
    .intrPriority = 2U,
};

/* WDT interrupt configuration structure */
cy_stc_sysint_t wdtIntrConfig =
{
    .intrSrc = (IRQn_Type)srss_wdt_irq_IRQn,
    .intrPriority = 1U,
};

/* OCD interrupt configuration structure */
cy_stc_sysint_t ocdIntrConfig =
{
    .intrSrc = (IRQn_Type)pacss_interrupt_mmio_IRQn,
    .intrPriority = 0U,
};

/******************************************************************************
 * Function Prototypes
 *****************************************************************************/
static void Init_UART_For_Debug();
static void Dchan0_ISR(void);
static void Enable_DSADC_Data_Valid_Intr(void);
static void OCD0_ISR(void);
static void Enable_OCD_Intr(void);
static void Validate_OCD(void);
static void Calibrate_Gain_Level_All(uint32_t onDieTemp);
static void Settle_FIR_filter(void);
static void Get_Current_Result(float *acquiredVoltage, float *current);
static void Check_OCD0_Status(void);
static void Print_OCD0_Threshold(void);
static void Diagnose_OCD_Init(uint8_t ocdNumber, const cy_stc_dsadc_ocd_config_t config);

/******************************************************************************
 * Function Definitions
 *****************************************************************************/

/******************************************************************************
 * Function Name: main
 ******************************************************************************
 * Summary:
 *  Main function for PACSS OCD (Over Current Detection) example.
 *  Demonstrates how to configure the OCD to detect over current conditions,
 *  and monitor the OCD status including glitch filter counter and comparator
 *  outputs.
 *
 * Parameters:
 *  none
 *
 * Return:
 *  int
 *
 *****************************************************************************/
int main(void)
{
    cy_rslt_t result;

    float millivoltsAcrossShunt = 0.0F;
    float shuntResistorCurrent = 0.0F;

    /* Enable global interrupts */
    __enable_irq();

    /* Initialize the device and board peripherals */
    result = cybsp_init();
    if(result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    /* Init UART for retarget-io to show ADC results on terminal */
    Init_UART_For_Debug();

    Validate_OCD();

    Enable_DSADC_Data_Valid_Intr();

    Calibrate_Gain_Level_All(ROOM_TEMPERATURE);

    /* Start conversion for current measurement */
    Cy_DSADC_StartConversionAchan(PACSS_ACHAN0);

    /* Ignore ADC result until Finite Impulse Response (FIR) filters are settled */
    Settle_FIR_filter();

    for(;;)
    {
        printf(clear_screen_sequence);

        if(true == g_currentDataValid)
        {
            g_currentDataValid = false;

            /* Get the shunt voltage and calculate the current across shunt */
            Get_Current_Result(&millivoltsAcrossShunt, &shuntResistorCurrent);
            printf("Input voltage: %.2f [mV]\r\n", millivoltsAcrossShunt);
            printf("Current value: %.2f [mA]\r\n", shuntResistorCurrent);
        }

        /* Check the OCD status and print messages if any comparator is triggered */
        Check_OCD0_Status();

        /* Wait for some time to allow users to see all messages */
        Cy_SysLib_Delay(WAIT_500_MS);
    }
}

/******************************************************************************
 * Function Name: Init_UART_For_Debug
 ******************************************************************************
 * Summary:
 *  Initializes the UART for retarget-io.
 *
 * Parameters:
 *  none
 *
 * Return:
 *  none
 *
 ******************************************************************************/
static void Init_UART_For_Debug()
{
    cy_stc_scb_uart_context_t uartContext;
    Cy_SCB_UART_Init(CYBSP_UART_HW, &CYBSP_UART_config, &uartContext);
    Cy_SCB_UART_Enable(CYBSP_UART_HW);
    cy_retarget_io_init(CYBSP_UART_HW);
}

/******************************************************************************
 * Function Name: Dchan0_ISR
 ******************************************************************************
 * Summary:
 *  Update flag to indicate that new data is valid in the current channel
 *
 * Parameters:
 *  none
 *
 * Return:
 *  none
 *
 ******************************************************************************/
static void Dchan0_ISR(void)
{
    uint32_t intrStatusDchan0 = Cy_DSADC_GetInterruptStatus(PACSS_DCHAN0);
    if(CY_DSADC_DCHAN_INTR_DATA_VAL == (CY_DSADC_DCHAN_INTR_DATA_VAL & intrStatusDchan0))
    {
        g_currentDataValid = true;
    }

    Cy_DSADC_ClearInterrupt(PACSS_DCHAN0, CY_DSADC_INTR_MASK);
}

/******************************************************************************
 * Function Name: Enable_DSADC_Data_Valid_Intr
 ******************************************************************************
 * Summary:
 *  Enables the DSADC data valid interrupt
 *
 * Parameters:
 *  none
 *
 * Return:
 *  none
 *
 *****************************************************************************/
static void Enable_DSADC_Data_Valid_Intr(void)
{
    Cy_SysInt_Init(&dchan0IntrConfig, Dchan0_ISR);
    NVIC_EnableIRQ(dchan0IntrConfig.intrSrc);
    Cy_DSADC_SetInterruptMask(PACSS_DCHAN0, CY_DSADC_DCHAN_INTR_DATA_VAL);
}

/******************************************************************************
 * Function Name: OCD0_ISR
 ******************************************************************************
 * Summary:
 *  Interrupt service routine for OCD0.
 *  Handles three types of OCD interrupts:
 *  - Trigger: OCD output is asserted (glitch filter count exceeds limit)
 *  - Unfiltered: OCD threshold is exceeded (before glitch filtering)
 *  - Fault: OCD operation error occurred
 *
 * Parameters:
 *  none
 *
 * Return:
 *  none
 *
 *****************************************************************************/
static void OCD0_ISR(void)
{
    uint32_t intrStatusOCD0 = Cy_DSADC_OcdGetInterruptStatus(PACSS_MMIO);

    /* Check which OCD interrupt occurred and set corresponding flags */
    if(CY_DSADC_OCD0_INTR_TRIGGER == (CY_DSADC_OCD0_INTR_TRIGGER & intrStatusOCD0))
    {
        g_ocd0Trigger = true;
    }

    /* For unfiltered interrupt, read the glitch filter count at the time of interrupt and save it for printing in the main loop */
    if(CY_DSADC_OCD0_INTR_UNFILTERED == (CY_DSADC_OCD0_INTR_UNFILTERED & intrStatusOCD0))
    {
        g_glitchFilterCountUnfilteredIntr = ((Cy_DSADC_OcdGetStatus(PACSS_MMIO, OCD0) &
                                              CY_DSADC_OCD_STATUS_GLITCH_FILTER_COUNT) >>
                                              PACSS_MMIO_OCD_STRUCT_OCD_STATUS_GLITCH_FILTER_COUNT_Pos);
        g_ocd0Unfiltered = true;
    }

    /* Fault interrupt indicates an error in OCD operation */
    if(CY_DSADC_OCD0_INTR_FAULT == (CY_DSADC_OCD0_INTR_FAULT & intrStatusOCD0))
    {
        g_ocd0Fault = true;
    }

    /* Clear the interrupt */
    Cy_DSADC_OcdClearInterrupt(PACSS_MMIO, intrStatusOCD0);
}

/******************************************************************************
 * Function Name: Enable_OCD_Intr
 ******************************************************************************
 * Summary:
 *  Enables the DSADC OCD interrupt
 *
 * Parameters:
 *  none
 *
 * Return:
 *  none
 *
 *****************************************************************************/
static void Enable_OCD_Intr(void)
{
    Cy_SysInt_Init(&ocdIntrConfig, OCD0_ISR);
    NVIC_EnableIRQ(ocdIntrConfig.intrSrc);
    Cy_DSADC_OcdSetInterruptMask(PACSS_MMIO, CY_DSADC_OCD_INTR_MASK);
}

/******************************************************************************
 * Function Name: Validate_OCD
 ******************************************************************************
 * Summary:
 *  Validates the OCD configuration by initializing, reading back, and
 *  enabling the OCD.
 *
 * Parameters:
 *  none
 *
 * Return:
 *  none
 *
 *****************************************************************************/
static void Validate_OCD(void)
{
    /* Initialize OCD0 with the configuration */
    Cy_DSADC_OcdInit(PACSS_MMIO, OCD0, &OCD0_config);

    /* Check if the initialization is done properly */
    Diagnose_OCD_Init(OCD0, OCD0_config);

    /* Set output mode for OCD0 pin */
    Cy_DSADC_OcdSetOutputMode(PACSS_MMIO, CY_DSADC_OCD_OUTPUT_MODE_DEFAULT);

    /* Clear any existing OCD status before starting monitoring */
    Cy_DSADC_OcdClearHoldStatus(PACSS_MMIO, OCD0);

    /* Enable the OCD */
    Cy_DSADC_OcdEnable(PACSS_MMIO, OCD0);

    /* Enable OCD interrupt */
    Enable_OCD_Intr();
}

/******************************************************************************
 * Function Name: Calibrate_Gain_Level_All
 ******************************************************************************
 * Summary:
 *  Calibrate the gain and the offset correction values for every gain level
 *
 * Parameters:
 *  uint32_t onDieTemp
 *
 * Return:
 *  none
 *
 *****************************************************************************/
static void Calibrate_Gain_Level_All(uint32_t onDieTemp)
{
    /* Calibrate AGC gain level */
    Cy_DSADC_CalibrateAgcGainLevel(PACSS_MMIO, CY_DSADC_ACHAN0_2TEMP_GAIN_2X,   0, onDieTemp);
    Cy_DSADC_CalibrateAgcGainLevel(PACSS_MMIO, CY_DSADC_ACHAN0_2TEMP_GAIN_4X,   1, onDieTemp);
    Cy_DSADC_CalibrateAgcGainLevel(PACSS_MMIO, CY_DSADC_ACHAN0_2TEMP_GAIN_8X,   2, onDieTemp);
    Cy_DSADC_CalibrateAgcGainLevel(PACSS_MMIO, CY_DSADC_ACHAN0_2TEMP_GAIN_16X,  3, onDieTemp);
    Cy_DSADC_CalibrateAgcGainLevel(PACSS_MMIO, CY_DSADC_ACHAN0_2TEMP_GAIN_32X,  4, onDieTemp);
    Cy_DSADC_CalibrateAgcGainLevel(PACSS_MMIO, CY_DSADC_ACHAN0_2TEMP_GAIN_64X,  5, onDieTemp);
    Cy_DSADC_CalibrateAgcGainLevel(PACSS_MMIO, CY_DSADC_ACHAN0_2TEMP_GAIN_128X, 6, onDieTemp);
    Cy_DSADC_CalibrateAgcGainLevel(PACSS_MMIO, CY_DSADC_ACHAN0_2TEMP_GAIN_256X, 7, onDieTemp);
    Cy_DSADC_CalibrateAgcGainLevel(PACSS_MMIO, CY_DSADC_ACHAN0_2TEMP_GAIN_512X, 8, onDieTemp);
}

/******************************************************************************
 * Function Name: Settle_FIR_filter
 ******************************************************************************
 * Summary:
 *  Discard first several (number of FIR taps) measurements to settle FIR filter
 *  for DCHAN0
 *
 * Parameters:
 *  none
 *
 * Return:
 *  none
 *
 *****************************************************************************/
static void Settle_FIR_filter(void)
{
    uint32_t currentFilterSettle = 0U;

    /* Check if FIR is configured for both DCHAN0 */
    if(NULL != DCHAN0_channel_config.fir)
    {
        /*  ADC result is incorrect the discarded until FIR filters are settled */
        while(currentFilterSettle < DCHAN0_channel_config.fir->numTaps + 1u)
        {
            if(g_currentDataValid)
            {
                g_currentDataValid = false;
                currentFilterSettle++;
            }
        }
    }
}

/******************************************************************************
 * Function Name: Get_Current_Result
 ******************************************************************************
 * Summary:
 *  Returns acquired voltage value from current channel (ACHAN0/DCHAN0)
 *  and calculates current value across shunt resistor.
 *
 * Parameters:
 *  float *acquiredVoltage
 *  float *current
 *
 * Return:
 *  none
 *
 *****************************************************************************/
static void Get_Current_Result(float *acquiredVoltage, float *current)
{
    /* Get raw ADC result */
    int32_t currentChannelResult = Cy_DSADC_GetResult(PACSS_DCHAN0);

    /* Convert to millivolts */
    *acquiredVoltage = (float)Cy_DSADC_CountsTo_mVolts(currentChannelResult,
                                                       VREFH_VOLTAGE,
                                                       CY_DSADC_ANALOG_GAIN_DCHAN0,
                                                       &DCHAN0_channel_config);

    /* Derivation of current value across shunt resistor */
    *current = (float)((*acquiredVoltage) / SHUNT_RESISTANCE);
}

/******************************************************************************
 * Function Name: Check_OCD0_Status
 ******************************************************************************
 * Summary:
 *  Check the OCD status and print messages if any comparator is triggered.
 *
 * Parameters:
 *  none
 *
 * Return:
 *  none
 *
 *****************************************************************************/
static void Check_OCD0_Status(void)
{
    /* Print the current OCD0 threshold configured */
    Print_OCD0_Threshold();

    /* Read the OCD status */
    uint32_t ocdStatus = Cy_DSADC_OcdGetStatus(PACSS_MMIO, OCD0);

    /* Extract glitch filter count from OCD status and print glitch filter count value */
    int16_t glitchFilterCount = (int16_t)((ocdStatus & CY_DSADC_OCD_STATUS_GLITCH_FILTER_COUNT)
                                >> PACSS_MMIO_OCD_STRUCT_OCD_STATUS_GLITCH_FILTER_COUNT_Pos);

    printf("Glitch filter counter: %d\r\n", glitchFilterCount);

    /* Check negative and positive comparator status and print corresponding messages */
    printf("Negative comparator: ");
    if(CY_DSADC_OCD_STATUS_OCD_NEG_COMP == (ocdStatus & CY_DSADC_OCD_STATUS_OCD_NEG_COMP))
    {
        printf("Exceeding the limit, ocd_neg_out triggered\r\n");
    }
    else
    {
        Cy_DSADC_OcdClearHoldStatus(PACSS_MMIO, OCD0);
        printf("Within the limit\r\n");
    }

    printf("Positive comparator: ");
    if(CY_DSADC_OCD_STATUS_OCD_POS_COMP == (ocdStatus & CY_DSADC_OCD_STATUS_OCD_POS_COMP))
    {
        printf("Exceeding the limit, ocd_pos_out triggered\r\n");
    }
    else
    {
        Cy_DSADC_OcdClearHoldStatus(PACSS_MMIO, OCD0);
        printf("Within the limit\r\n");
    }

    if(true == g_ocd0Trigger)
    {
        g_ocd0Trigger = false;
        printf("\r\n    - OCD0 Trigger Interrupt occurred!!\r\n");
        if (CY_DSADC_OCD_STATUS_OCD_NEG_HELD == (ocdStatus & CY_DSADC_OCD_STATUS_OCD_NEG_HELD))
        {
            printf("      Glitch filter counter exceeds Negative Limit\r\n");
        }
        if (CY_DSADC_OCD_STATUS_OCD_POS_HELD == (ocdStatus & CY_DSADC_OCD_STATUS_OCD_POS_HELD))
        {
            printf("      Glitch filter counter exceeds Positive Limit\r\n");
        }
        printf("      OCD0 output (ocd_out) is asserted to invert GPIO polarity; LED is turned on\r\n");
    }

    if(true == g_ocd0Unfiltered)
    {
        g_ocd0Unfiltered = false;
        printf("\r\n    - OCD0 Unfiltered Interrupt occurred!!\r\n");
        printf("      OCD0 threshold is exceeded\r\n");
        printf("      Glitch filter count at the time interrupt occurred: %d\r\n", g_glitchFilterCountUnfilteredIntr);
    }

    if(true == g_ocd0Fault)
    {
        g_ocd0Fault = false;
        printf("\r\n    - OCD0 Fault Interrupt occurred!!\r\n");
        printf("      Operation aborted\r\n");
        CY_ASSERT(0);
    }
}

/******************************************************************************
 * Function Name: Print_OCD0_Threshold
 ******************************************************************************
 * Summary:
 *  Converts macro to semantic context of the current OCD0 threshold setting.
 *
 * Parameters:
 *  none
 *
 * Return:
 *  none
 *
 *****************************************************************************/
static void Print_OCD0_Threshold(void)
{
    /* Print the current OCD0 threshold */
    switch (OCD0_config.ocdThreshold)
    {
    case CY_DSADC_OCD_THRESH_37_5MV:
        printf("OCD0 Threshold: 37.5 [mV]\r\n");
        break;
    case CY_DSADC_OCD_THRESH_40_0MV:
        printf("OCD0 Threshold: 40 [mV]\r\n");
        break;
    case CY_DSADC_OCD_THRESH_42_5MV:
        printf("OCD0 Threshold: 42.5 [mV]\r\n");
        break;
    case CY_DSADC_OCD_THRESH_45_0MV:
        printf("OCD0 Threshold: 45 [mV]\r\n");
        break;
    case CY_DSADC_OCD_THRESH_47_5MV:
        printf("OCD0 Threshold: 47.5 [mV]\r\n");
        break;
    case CY_DSADC_OCD_THRESH_50_0MV:
    case CY_DSADC_OCD_THRESH_50_0MV_A:
    case CY_DSADC_OCD_THRESH_50_0MV_B:
        printf("OCD0 Threshold: 50 [mV]\r\n");
        break;
    case CY_DSADC_OCD_THRESH_75_0MV:
        printf("OCD0 Threshold: 75 [mV]\r\n");
        break;
    case CY_DSADC_OCD_THRESH_80_0MV:
        printf("OCD0 Threshold: 80 [mV]\r\n");
        break;
    case CY_DSADC_OCD_THRESH_85_0MV:
        printf("OCD0 Threshold: 85 [mV]\r\n");
        break;
    case CY_DSADC_OCD_THRESH_90_0MV:
        printf("OCD0 Threshold: 90 [mV]\r\n");
        break;
    case CY_DSADC_OCD_THRESH_95_0MV:
        printf("OCD0 Threshold: 95 [mV]\r\n");
        break;
    case CY_DSADC_OCD_THRESH_100MV:
    case CY_DSADC_OCD_THRESH_100MV_A:
    case CY_DSADC_OCD_THRESH_100MV_B:
        printf("OCD0 Threshold: 100 [mV]\r\n");
        break;
    case CY_DSADC_OCD_THRESH_150MV:
        printf("OCD0 Threshold: 150 [mV]\r\n");
        break;
    case CY_DSADC_OCD_THRESH_160MV:
        printf("OCD0 Threshold: 160 [mV]\r\n");
        break;
    case CY_DSADC_OCD_THRESH_170MV:
        printf("OCD0 Threshold: 170 [mV]\r\n");
        break;
    case CY_DSADC_OCD_THRESH_180MV:
        printf("OCD0 Threshold: 180 [mV]\r\n");
        break;
    case CY_DSADC_OCD_THRESH_190MV:
        printf("OCD0 Threshold: 190 [mV]\r\n");
        break;
    case CY_DSADC_OCD_THRESH_200MV:
    case CY_DSADC_OCD_THRESH_200MV_A:
    case CY_DSADC_OCD_THRESH_200MV_B:
    case CY_DSADC_OCD_THRESH_200MV_C:
        printf("OCD0 Threshold: 200 [mV]\r\n");
        break;
    default:
        printf("OCD0 Threshold: Unknown\r\n");
        break;
    }
}

/******************************************************************************
 * Function Name: Diagnose_OCD_Init
 ******************************************************************************
 * Summary:
 *  Diagnoses the OCD initialization by reading back the configuration and
 *  comparing it with the initial configuration.
 *
 * Parameters:
 *  uint8_t ocdNumber
 *  const cy_stc_dsadc_ocd_config_t config
 *
 * Return:
 *  none
 *
 *****************************************************************************/
static void Diagnose_OCD_Init(uint8_t ocdNumber, const cy_stc_dsadc_ocd_config_t config)
{
    /* Read back the configuration of OCD */
    cy_stc_dsadc_ocd_config_t OCD_diag_config;
    Cy_DSADC_OcdGetConfig(PACSS_MMIO, ocdNumber, &OCD_diag_config);

    /* Check if the read back configuration matches the expected configuration */
    bool checkConfig = false;
    checkConfig = ((OCD_diag_config.negativeLimit == config.negativeLimit) &&
                   (OCD_diag_config.positiveLimit == config.positiveLimit) &&
                   (OCD_diag_config.ocdThreshold == config.ocdThreshold) &&
                   (OCD_diag_config.clockDivision == config.clockDivision) &&
                   (OCD_diag_config.clockEdge == config.clockEdge) &&
                   (OCD_diag_config.glitchFilterMode == config.glitchFilterMode) &&
                   (OCD_diag_config.ioPolarity == config.ioPolarity) &&
                   (OCD_diag_config.enableNegativeComparator == config.enableNegativeComparator) &&
                   (OCD_diag_config.enablePositiveComparator == config.enablePositiveComparator));
    if (true != checkConfig)
    {
        printf("OCD configuration failed\r\n");
        CY_ASSERT(0);
    }
    else
    {
        printf("OCD configuration successful\r\n");
    }
}

/* [] END OF FILE */
