#ifndef ICUBE_H
#define ICUBE_H

#include "driverlib.h"
#include "device.h"
#include "DCLF32.h"
#include "rampgen.h"
#include "power_meas_sine_analyzer.h"

#define PWMSYSCLOCK_FREQ (100*1000000)
#define INV_PWM_SWITCHING_FREQUENCY ((float)10*1000)
#define INV_DEADBAND_US 0.6
#define INV_PWM_PERIOD (PWMSYSCLOCK_FREQ)/(INV_PWM_SWITCHING_FREQUENCY)
#define INV_DEADBAND_PWM_COUNT (int)((float)INV_DEADBAND_US*(float)PWMSYSCLOCK_FREQ*(float)0.000001)

#define VAC_MAX_SENSE 495.0f
#define VDCBUS_MAX_SENSE 46.1f
#define VDCBUS_MIN 10.0f
#define VDCBUS_MAX 14.4f

#define I_MAX_SENSE 20.16f
#define PEAK_IAC_MAX_LIMIT 6.36396f // 4.5 * 1.414 

#define I_TRIP_LIMIT 80.0f // starting spike und so ith mattendi varum may 2 limit needed 
#define IDC_MAX_SENSE 109.561f
#define I_TRIP_Test_LIMIT 40.0f

#define VAC_TYPICAL 220.0f
#define TURNS_RATIO 42.35209f
#define DC_TO_AC_SCALE_RATIO ((VDCBUS_MAX_SENSE * TURNS_RATIO) / VAC_MAX_SENSE)
#define EMAVG_MACRO(in, out, multiplier) out = ((in - out) * multiplier) + out;

#define AC_FREQ 50
#define UNIVERSAL_GRID_MAX_VRMS 230
#define UNIVERSAL_GRID_MIN_VRMS 80
#define UNIVERSAL_GRID_MAX_FREQ 60
#define UNIVERSAL_GRID_MIN_FREQ 45

/* Control Loop Design */

#define ISR_CONTROL_FREQUENCY (INV_PWM_SWITCHING_FREQUENCY)/(CNTRL_ISR_FREQ_RATIO)
#define	CNTRL_ISR_FREQ_RATIO	1

#define PI_VALUE            3.141592653589
#define KPV_1H        		0.75 
#define KIV_1H        		100
#define WRCV_1H        		3.14159   //1.256637
// we cannot tune harmonics until the fundamental 50Hz is perfectly stable.
#define KIV_3H        		0.0
#define WRCV_3H        		0.031415
#define KIV_5H        		0.0
#define WRCV_5H        		0.031415
#define KIV_7H        		0.0
#define WRCV_7H        		0.031415

#define GV_LEAD_LAG_IMIN -1.0
#define GV_LEAD_LAG_MAX 1.0
#define GV_LEAD_LAG_MIN -1.0
#define GV_LEAD_LAG_B0 0.0197895827
#define GV_LEAD_LAG_B1 0.0395791653
#define GV_LEAD_LAG_B2 0.0197895827
#define GV_LEAD_LAG_A1 -1.5645039861
#define GV_LEAD_LAG_A2 0.6436623168

#define INV_PWM1_BASE 		        EPWM1_BASE
#define INV_PWM1_H_GPIO             0
#define INV_PWM1_H_GPIO_PIN_CONFIG  GPIO_0_EPWM1A
#define INV_PWM1_L_GPIO             1
#define INV_PWM1_L_GPIO_PIN_CONFIG  GPIO_1_EPWM1B

#define INV_PWM2_BASE 		        EPWM2_BASE
#define INV_PWM2_H_GPIO             2
#define INV_PWM2_H_GPIO_PIN_CONFIG  GPIO_2_EPWM2A
#define INV_PWM2_L_GPIO             3
#define INV_PWM2_L_GPIO_PIN_CONFIG  GPIO_3_EPWM2B

//
//1.Inverter Output Ac current sense
//
#define INV_invACI_ADC_MODULE         ADCA_BASE
#define INV_invACI_ADC_SOC_NO_1       ADC_SOC_NUMBER0
#define INV_invACI_ADC_SOC_NO_2       ADC_SOC_NUMBER1
#define INV_invACI_ADC_PIN            ADC_CH_ADCIN6
#define INV_invACI_ADC_TRIG_SOURCE    ADC_TRIGGER_EPWM1_SOCA
#define INV_invACI_ADC_ACQPS_SYS_CLKS  25
#define INV_invACI_ADCRESULTREGBASE   ADCARESULT_BASE

//
//2.Inverter Output ac voltage sense
//
#define INV_invACV_ADC_MODULE         ADCA_BASE
#define INV_invACV_ADC_SOC_NO_1       ADC_SOC_NUMBER2
#define INV_invACV_ADC_SOC_NO_2       ADC_SOC_NUMBER3
#define INV_invACV_ADC_PIN            ADC_CH_ADCIN5
#define INV_invACV_ADC_TRIG_SOURCE    ADC_TRIGGER_EPWM1_SOCA
#define INV_invACV_ADC_ACQPS_SYS_CLKS  25
#define INV_invACV_ADCRESULTREGBASE   ADCARESULT_BASE

//
//3.Mains ac voltage sense
//
#define INV_MAINS_ADC_MODULE         ADCB_BASE
#define INV_MAINS_ADC_SOC_NO_1       ADC_SOC_NUMBER0
#define INV_MAINS_ADC_SOC_NO_2       ADC_SOC_NUMBER1
#define INV_MAINS_ADC_PIN            ADC_CH_ADCIN6
#define INV_MAINS_ADC_TRIG_SOURCE    ADC_TRIGGER_EPWM1_SOCA
#define INV_MAINS_ADC_ACQPS_SYS_CLKS  25
#define INV_MAINS_ADCRESULTREGBASE   ADCBRESULT_BASE

//
//4.DC voltage sense 
//
#define INV_DCV_ADC_MODULE         ADCB_BASE
#define INV_DCV_ADC_SOC_NO_1       ADC_SOC_NUMBER2
#define INV_DCV_ADC_SOC_NO_2       ADC_SOC_NUMBER3
#define INV_DCV_ADC_PIN            ADC_CH_ADCIN1
#define INV_DCV_ADC_TRIG_SOURCE    ADC_TRIGGER_EPWM1_SOCA
#define INV_DCV_ADC_ACQPS_SYS_CLKS  25
#define INV_DCV_ADCRESULTREGBASE   ADCBRESULT_BASE

//
//5.DC current sense 
//
#define INV_DCI_ADC_MODULE         ADCB_BASE
#define INV_DCI_ADC_SOC_NO_1       ADC_SOC_NUMBER4
#define INV_DCI_ADC_SOC_NO_2       ADC_SOC_NUMBER5
#define INV_DCI_ADC_PIN            ADC_CH_ADCIN2
#define INV_DCI_ADC_TRIG_SOURCE    ADC_TRIGGER_EPWM1_SOCA
#define INV_DCI_ADC_ACQPS_SYS_CLKS  25
#define INV_DCI_ADCRESULTREGBASE   ADCBRESULT_BASE

#define II_SENSE_CMPSS_BASE             	CMPSS3_BASE
#define II_SENSE_CMPSS_ASYSCTRL_CMPHPMUX	ASYSCTL_CMPHPMUX_SELECT_3
#define II_SENSE_CMPSS_ASYSCTRL_CMPLPMUX	ASYSCTL_CMPLPMUX_SELECT_3
#define II_SENSE_CMPSS_ASYSCTRL_MUX_VALUE	0

#define II_SENSE_XBAR_MUX               XBAR_MUX04
#define II_SENSE_XBAR_MUX_VAL           XBAR_EPWM_MUX04_CMPSS3_CTRIPH

#define INV_ISR_TRIG_PWM_BASE  	 		EPWM1_BASE
#define INV_ISR		                	INT_EPWM1

#define INV_ISR_PIE_GROUP_NO   			INTERRUPT_ACK_GROUP3

#define GPIO_RELAY              	5
#define GPIO_RELAY_PIN_CONFIG   	GPIO_5_GPIO5

#define GPIO_PROFILING1             40
#define GPIO_PROFILING1_SET         GPIO_GPASET_GPIO40
#define GPIO_PROFILING1_CLEAR       GPIO_GPACLEAR_GPIO40
#define GPIO_PROFILING1_PIN_CONFIG  GPIO_40_GPIO40

#define GPIO_LED1                   31
#define GPIO_LED1_SET               GPIO_GPASET_GPIO31
#define GPIO_LED1_CLEAR             GPIO_GPACLEAR_GPIO31
#define GPIO_LED1_PIN_CONFIG        GPIO_31_GPIO31

#define GPIO_INV_SWITCH             12
#define GPIO_INV_SWITCH_PIN_CONFIG  GPIO_12_GPIO12

#define REFERENCE_VDAC     0
#define REFERENCE_VREF     1

#define ADC_PU_SCALE_FACTOR  (float32_t)(0.000244140625)

#define GET_TASK_A_TIMER_OVERFLOW_STATUS    CPUTimer_getTimerOverflowStatus(CPUTIMER0_BASE)
#define CLEAR_TASK_A_TIMER_OVERFLOW_FLAG    CPUTimer_clearOverflowFlag(CPUTIMER0_BASE)

#define GET_TASK_B_TIMER_OVERFLOW_STATUS    CPUTimer_getTimerOverflowStatus(CPUTIMER1_BASE)
#define CLEAR_TASK_B_TIMER_OVERFLOW_FLAG    CPUTimer_clearOverflowFlag(CPUTIMER1_BASE)

// #define GET_TASK_C_TIMER_OVERFLOW_STATUS    CPUTimer_getTimerOverflowStatus(CPUTIMER2_BASE)
// #define CLEAR_TASK_C_TIMER_OVERFLOW_FLAG    CPUTimer_clearOverflowFlag(CPUTIMER2_BASE)


//*******************************globals***************************************
//ADC measurement related 
//
extern volatile float32_t Mains_raw_pu;
extern volatile float32_t INV_Mains_sensed_pu;

extern volatile float32_t invACV_raw_pu;
extern volatile float32_t INV_invACV_sensed_pu;

extern volatile float32_t invACI_raw_pu;
extern volatile float32_t INV_invACI_sensed_pu;

extern volatile float32_t INV_DCV_sensed_pu;
extern volatile float32_t INV_DCI_sensed_pu;

extern float32_t INV_Mains_offset_pu;
extern float32_t INV_invACV_offset_pu;
extern float32_t INV_invACI_offset_pu;

extern int16_t i;
extern volatile float32_t invVoRef;
extern volatile float32_t invVoRefInst;
extern volatile float32_t voltage_error;

//
// Display Values
//
extern float32_t guiVbus;
extern float32_t guiVbus_ema;
extern float32_t guiACFreq;
extern float32_t guiPrms;
extern float32_t guiIrms;
extern volatile float32_t guiVrms;
extern float32_t guiVavg;
extern float32_t guiVo;
extern float32_t guiIi;
extern float32_t guiIo;
extern float32_t guiPowerFactor;
extern float32_t guiVA;
extern float32_t guiFreqAvg;
extern float32_t guiVema;
extern float32_t gui_Idc;

// Variables used to calibrate measurement offsets
//Offset filter coefficient K1: 0.05/(T+0.05);
extern float32_t k1;
//Offset filter coefficient K2: T/(T+0.05)
extern float32_t k2;
extern int16_t offsetCalCounter;
//
extern float32_t invDutyPU, invDutyPUPrev;
extern int16_t invDuty;

//
// Flags for clearing trips and closing the loops and the Relay
extern int16_t closeVLoopInv, clearInvTrip, rlyConnect;
// Flags for detecting ZCD
extern float32_t invSine, invSinePrev;
extern int16_t zeroCrossDetectFlag;
extern volatile int16_t period;
extern uint16_t guiInvStart;
extern uint16_t guiInvStop;

//
// Sine analyzer block for RMS Volt, Curr and Power measurements
extern POWER_MEAS_SINE_ANALYZER sine_mains;

enum enum_boardStatus {
    boardStatus_Idle = 0,
    boardStatus_NoFault = 1,
    boardStatus_OverCurrentTrip = 2,
    boardStatus_EmulatorStopTrip = 3,
    boardStatus_DCoverVoltageTrip = 4,
    boardStatus_DCunderVoltageTrip = 5,
    boardStatus_ACoverCurrentTrip = 6,
};
extern enum enum_boardStatus boardStatus;

enum enum_boardState {
    boardState_InverterOFF = 0,
    boardState_CheckDCBus = 1,
    boardState_RlyConnect = 2,
    boardState_InverterON = 3,
    boardState_TripCondition = 4,
};
extern enum enum_boardState boardState = boardState_InverterOFF ;

//
// function prototypes
//
void setupInverterPWM(uint32_t base1,uint32_t base2, uint16_t pwm_period_ticks,
                      uint16_t pwm_dbred_ticks, uint16_t pwm_dbfed_ticks);
void setupBoardProtection( float32_t current_limit, float32_t current_max_sense);
void INV_calibrateOffset(volatile float32_t *ac_sensedOffset,
                             float32_t k1, float32_t k2, uint32_t adc_result_base, ADC_SOCNumber soc_number);
void computeDF22_PRcontrollerCoeff(DCL_DF22 *v, float32_t kp, float32_t ki,
                                   float32_t wo, float32_t fs, float32_t wrc);
void computeDF22_PIcontrollerCoeff(DCL_DF22 *v, float32_t gain, float32_t z0,
                                   float32_t fsw);
static inline void detectZeroCrossingClearPWMTrip(uint32_t base1,
                                                  uint32_t base2);
static inline void updateInverterPWM(uint32_t base1, uint32_t base2,
                                     float32_t duty);
void setupCMPSS(uint32_t base1, float32_t current_limit, float32_t current_max_sense );

void setupADC(void);
void setupADCtrigg(void);
void setupProfilingGPIO(void);
void setupRelayGPIO(void);
void CpuTimers(void);
void updateBoardStatus(void);
void initGlobalVariables(void);
void setupSwitchGPIO(void);

void A0(void);  //state A0
void B0(void);  //state B0
void A1(void);  //state A1
void B1(void);  //state B1
void B2(void);  // state B2

static inline void openRelay(void);
static inline void closeRelay(void);

#ifdef _FLASH
#pragma CODE_SECTION(inverterISR, ".TI.ramfunc");
#endif
#pragma INTERRUPT (inverterISR, HPI)
interrupt void inverterISR(void);

//
// ADC reading static fcn
//


static inline void Mains_ACVColtage()    // for the mains detation only
{
    uint16_t raw_Mains_soc1 = ADC_readResult(INV_MAINS_ADCRESULTREGBASE, INV_MAINS_ADC_SOC_NO_1);
    uint16_t raw_Mains_soc2 = ADC_readResult(INV_MAINS_ADCRESULTREGBASE, INV_MAINS_ADC_SOC_NO_2);
    float32_t  avg_raw_Mains = (float32_t)(raw_Mains_soc1 + raw_Mains_soc2) * 0.5f ;
    Mains_raw_pu = avg_raw_Mains * ADC_PU_SCALE_FACTOR;
    INV_Mains_sensed_pu = (Mains_raw_pu - INV_Mains_offset_pu ) * 2.0f ;
}
static inline void INV_Out_ACVoltage()  // for the ac sense of the inverter output // control loop is here
{
    uint16_t raw_invACV_soc1 = ADC_readResult(INV_invACV_ADCRESULTREGBASE, INV_invACV_ADC_SOC_NO_1);
    uint16_t raw_invACV_soc2 = ADC_readResult(INV_invACV_ADCRESULTREGBASE, INV_invACV_ADC_SOC_NO_2);
    float32_t  avg_raw_invACV = (float32_t)(raw_invACV_soc1 + raw_invACV_soc2) * 0.5f ;
    invACV_raw_pu = avg_raw_invACV * ADC_PU_SCALE_FACTOR;
    INV_invACV_sensed_pu = (invACV_raw_pu - INV_invACV_offset_pu ) * 2.0f ;

}
static inline void INV_Out_ACCurrent()
{
    uint16_t raw_invACI_soc1 = ADC_readResult(INV_invACI_ADCRESULTREGBASE, INV_invACI_ADC_SOC_NO_1);
    uint16_t raw_invACI_soc2 = ADC_readResult(INV_invACI_ADCRESULTREGBASE, INV_invACI_ADC_SOC_NO_2);
    float32_t  avg_raw_invACI = (float32_t)(raw_invACI_soc1 + raw_invACI_soc2) * 0.5f ;
    invACI_raw_pu = avg_raw_invACI * ADC_PU_SCALE_FACTOR;
    INV_invACI_sensed_pu = (invACI_raw_pu - INV_invACI_offset_pu ) * 2.0f ;
}

static inline void INV_DCVoltage()
{
    uint16_t raw_DCV_soc1 = ADC_readResult(INV_DCV_ADCRESULTREGBASE, INV_DCV_ADC_SOC_NO_1);
    uint16_t raw_DCV_soc2 = ADC_readResult(INV_DCV_ADCRESULTREGBASE, INV_DCV_ADC_SOC_NO_2); 
    float32_t avg_DCV_raw = (float32_t)(raw_DCV_soc1 + raw_DCV_soc2) * 0.5f;
    INV_DCV_sensed_pu = avg_DCV_raw * ADC_PU_SCALE_FACTOR;
}

static inline void INV_DCCurrent()
{
    uint16_t raw_DCI_soc1 = ADC_readResult(INV_DCI_ADCRESULTREGBASE, INV_DCI_ADC_SOC_NO_1);
    uint16_t raw_DCI_soc2 = ADC_readResult(INV_DCI_ADCRESULTREGBASE, INV_DCI_ADC_SOC_NO_2); 
    float32_t avg_DCI_raw = (float32_t)(raw_DCI_soc1 + raw_DCI_soc2) * 0.5f;
    INV_DCI_sensed_pu = avg_DCI_raw * ADC_PU_SCALE_FACTOR;
}

static inline void detectZeroCrossingClearPWMTrip(uint32_t base1,
                                                  uint32_t base2)
{
    if((invSinePrev <= (float32_t)(0.00)) && (invSine > (float32_t)(0.00)))
    {
        zeroCrossDetectFlag = 1;
    }
    else
    {
        zeroCrossDetectFlag = 0;
    }
    if(clearInvTrip == 1 && zeroCrossDetectFlag == 1)
    {
        //
        // clear all the configured trip sources for the PWM module
        EALLOW;
        EPWM_clearTripZoneFlag(base1, EPWM_TZ_FLAG_OST);
        EPWM_clearTripZoneFlag(base2, EPWM_TZ_FLAG_OST);
        EPWM_clearTripZoneFlag(base1, EPWM_TZ_FLAG_CBC);
        EPWM_clearTripZoneFlag(base2, EPWM_TZ_FLAG_CBC);
        EPWM_clearTripZoneFlag(base1, EPWM_TZ_FLAG_DCAEVT1);
        EPWM_clearTripZoneFlag(base2, EPWM_TZ_FLAG_DCAEVT1);
        EDIS;

        clearInvTrip = 0;
        closeVLoopInv = 1;
    }

    if(invSinePrev < -0.95f && invSine > -0.95f)
    {
        if(rlyConnect == 1)
        {
            closeRelay();
        }
    }

    if(rlyConnect == 0)
    {
        openRelay();
        invVoRef = 0;
    }

    invSinePrev = invSine;
}

static inline void updateInverterPWM(uint32_t base1, uint32_t base2, float32_t duty)
{
    float32_t tbprd = (float32_t)EPWM_getTimeBasePeriod(base1);

    // Conventional Unipolar pwm
    // Leg 1 modulates the positive sine wave
    uint16_t cmpA_Leg1 = (uint16_t)(tbprd * (1.0f - duty) * 0.5f);
    // Leg 2 modulates the inverted sine wave
    uint16_t cmpA_Leg2 = (uint16_t)(tbprd * (1.0f + duty) * 0.5f);
    EPWM_setCounterCompareValue(base1, EPWM_COUNTER_COMPARE_A, cmpA_Leg1);
    EPWM_setCounterCompareValue(base2, EPWM_COUNTER_COMPARE_A, cmpA_Leg2);
}

//TODO closeRelay
static inline void closeRelay(void)
{
    GPIO_writePin(GPIO_RELAY,1);
}

//TODO openRelay
static inline void openRelay(void)
{
    GPIO_writePin(GPIO_RELAY,0);
}

// //temperay for testing purpose only
// static inline void setDynamicCurrentLimit(float32_t new_limit_amps, float32_t max_sense_amps)
// {
//     // Calculate new 12-bit DAC value based on unidirectional DC math
//     uint16_t dac_val = (uint16_t)((new_limit_amps / max_sense_amps) * 4095.0f);
    
//     // Prevent 12-bit overflow
//     if(dac_val > 4095) 
//     {
//         dac_val = 4095;
//     }

//     // Update the High Comparator DAC on the fly
//     CMPSS_setDACValueHigh(II_SENSE_CMPSS_BASE, dac_val);
// }

static inline void DC_UnderVoltageProtection()
{
    if(guiVbus_ema <= VDCBUS_MIN)
    {
        EPWM_forceTripZoneEvent(INV_PWM1_BASE,EPWM_TZ_FORCE_EVENT_OST);
        EPWM_forceTripZoneEvent(INV_PWM2_BASE,EPWM_TZ_FORCE_EVENT_OST);
        boardStatus = boardStatus_DCunderVoltageTrip;
        boardState = boardState_InverterOFF;
            rlyConnect = 0;
            invVoRef = 0;
            guiInvStart = 0 ;
    }
}

static inline void DC_OverVoltageProtection()
{
    if(guiVbus >= VDCBUS_MAX)
    {
        EPWM_forceTripZoneEvent(INV_PWM1_BASE,EPWM_TZ_FORCE_EVENT_OST);
        EPWM_forceTripZoneEvent(INV_PWM2_BASE,EPWM_TZ_FORCE_EVENT_OST);
        boardStatus = boardStatus_DCoverVoltageTrip;
        boardState = boardState_InverterOFF;
            rlyConnect = 0;
            invVoRef = 0;
            guiInvStart = 0 ;
    }
}

static inline void AC_OverCurrentProtection()
{
    if(guiIi >= PEAK_IAC_MAX_LIMIT)
    {
        EPWM_forceTripZoneEvent(INV_PWM1_BASE,EPWM_TZ_FORCE_EVENT_OST);
        EPWM_forceTripZoneEvent(INV_PWM2_BASE,EPWM_TZ_FORCE_EVENT_OST);
        boardStatus = boardStatus_ACoverCurrentTrip;
        boardState= boardState_TripCondition;
            rlyConnect = 0;
            invVoRef = 0;
            guiInvStart = 0 ;
    }
}

#endif
