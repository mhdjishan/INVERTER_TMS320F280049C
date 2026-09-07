#ifndef ICUBE_H
#define ICUBE_H

#include "driverlib.h"
#include "device.h"
#include "DCLF32.h"
#include "rampgen.h"
//#include "spll_1ph_sogi.h"
#include "DCLF32.h"
#include "power_meas_sine_analyzer.h"

#define PWMSYSCLOCK_FREQ (100*1000000)
#define INV_PWM_SWITCHING_FREQUENCY ((float)20*1000)
#define INV_DEADBAND_US 0.2
#define INV_PWM_PERIOD (PWMSYSCLOCK_FREQ)/(INV_PWM_SWITCHING_FREQUENCY)
#define INV_DEADBAND_PWM_COUNT (int)((float)INV_DEADBAND_US*(float)PWMSYSCLOCK_FREQ*(float)0.000001)

#define VAC_MAX_SENSE 620.152
#define VDCBUS_MAX_SENSE 620.152
#define I_MAX_SENSE 15.6
#define I_TRIP_LIMIT 10
#define VAC_TYPICAL 220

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
#define KIV_1H        		2000
#define WRCV_1H        		0.00628
#define KIV_3H        		1000
#define WRCV_3H        		0.031415
#define KIV_5H        		1000
#define WRCV_5H        		0.031415
#define KIV_7H        		500
#define WRCV_7H        		0.031415

#define GI_A1 -1.0000000000
#define GI_A2 0.0000000000
#define GI_B0 0.5467500000
#define GI_B1 -0.4252500000
#define GI_B2 0.0000000000

#define GV_LEAD_LAG_A1 -0.8789881828
#define GV_LEAD_LAG_A2 0.0000000000
#define GV_LEAD_LAG_B0 4.3590034523
#define GV_LEAD_LAG_B1 -4.2308212342
#define GV_LEAD_LAG_B2 0.0000000000
#define GV_LEAD_LAG_IMIN -1.0
#define GV_LEAD_LAG_MAX 1.0
#define GV_LEAD_LAG_MIN -1.0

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

#define ADC_SOC_TRIG		     ADC_TRIGGER_EPWM1_SOCA

//
//1.Inverter Output Ac current sense
//
#define INV_invACI_ADC_MODULE         ADCA_BASE
#define INV_invACI_ADC_SOC_NO_1       ADC_SOC_NUMBER0
#define INV_invACI_ADC_SOC_NO_2       ADC_SOC_NUMBER1
#define INV_invACI_ADC_PIN            ADC_CH_ADCIN6
#define INV_invACI_ADC_TRIG_SOURCE    ADC_TRIGGER_EPWM1_SOCA
#define INV_invACI_ADC_ACQPS_SYS_CLKS  50
#define INV_invACI_ADCRESULTREGBASE   ADCARESULT_BASE

//
//2.Inverter Output ac voltage sense
//
#define INV_invACV_ADC_MODULE         ADCA_BASE
#define INV_invACV_ADC_SOC_NO_1       ADC_SOC_NUMBER2
#define INV_invACV_ADC_SOC_NO_2       ADC_SOC_NUMBER3
#define INV_invACV_ADC_PIN            ADC_CH_ADCIN5
#define INV_invACV_ADC_TRIG_SOURCE    ADC_TRIGGER_EPWM1_SOCA
#define INV_invACV_ADC_ACQPS_SYS_CLKS  50
#define INV_invACV_ADCRESULTREGBASE   ADCARESULT_BASE

//
//3.Mains ac voltage sense
//
#define INV_Mains_ADC_MODULE         ADCB_BASE
#define INV_Mains_ADC_SOC_NO_1       ADC_SOC_NUMBER0
#define INV_Mains_ADC_SOC_NO_2       ADC_SOC_NUMBER1
#define INV_Mains_ADC_PIN            ADC_CH_ADCIN6
#define INV_Mains_ADC_TRIG_SOURCE    ADC_TRIGGER_EPWM1_SOCA
#define INV_Mains_ADC_ACQPS_SYS_CLKS  50
#define INV_Mains_ADCRESULTREGBASE   ADCBRESULT_BASE

//
//4.DC voltage sense 
//
#define INV_DCV_ADC_MODULE         ADCB_BASE
#define INV_DCV_ADC_SOC_NO_1       ADC_SOC_NUMBER2
#define INV_DCV_ADC_SOC_NO_2       ADC_SOC_NUMBER3
#define INV_DCV_ADC_PIN            ADC_CH_ADCIN5
#define INV_DCV_ADC_TRIG_SOURCE    ADC_TRIGGER_EPWM1_SOCA
#define INV_DCV_ADC_ACQPS_SYS_CLKS  50
#define INV_DCV_ADCRESULTREGBASE   ADCBRESULT_BASE

//
//5.DC current sense 
//
#define INV_DCI_ADC_MODULE         ADCB_BASE
#define INV_DCI_ADC_SOC_NO_1       ADC_SOC_NUMBER4
#define INV_DCI_ADC_SOC_NO_2       ADC_SOC_NUMBER5
#define INV_DCI_ADC_PIN            ADC_CH_ADCIN4
#define INV_DCI_ADC_TRIG_SOURCE    ADC_TRIGGER_EPWM1_SOCA
#define INV_DCI_ADC_ACQPS_SYS_CLKS  50
#define INV_DCI_ADCRESULTREGBASE   ADCBRESULT_BASE

//
//default
#define II_ADC_BASE          	 ADCA_BASE
#define II_ADCRESULT_BASE    	 ADCARESULT_BASE
#define II_ADC_PIN           	 ADC_CH_ADCIN4
#define II_ADC_TRIG_SOURCE   	 ADC_SOC_TRIG

#define II_1_ADC_SOC_NO        	 ADC_SOC_NUMBER0
#define II_2_ADC_SOC_NO        	 ADC_SOC_NUMBER1
#define II_3_ADC_SOC_NO       	 ADC_SOC_NUMBER2
#define II_4_ADC_SOC_NO        	 ADC_SOC_NUMBER3

#define II_SENSE_CMPSS_BASE             	CMPSS1_BASE
#define II_SENSE_CMPSS_ASYSCTRL_CMPHPMUX	ASYSCTL_CMPHPMUX_SELECT_1
#define II_SENSE_CMPSS_ASYSCTRL_CMPLPMUX	ASYSCTL_CMPLPMUX_SELECT_1
#define II_SENSE_CMPSS_ASYSCTRL_MUX_VALUE	0

#define II_SENSE_XBAR_MUX               XBAR_MUX00
#define II_SENSE_XBAR_MUX_VAL           XBAR_EPWM_MUX00_CMPSS1_CTRIPH_OR_L

#define VO_ADC_BASE           	 ADCA_BASE
#define VO_ADCRESULT_BASE    	 ADCARESULT_BASE
#define VO_ADC_SOC_NO         	 ADC_SOC_NUMBER4
#define VO_ADC_PIN            	 ADC_CH_ADCIN6
#define VO_ADC_TRIG_SOURCE    	 ADC_SOC_TRIG

#define VBUS_ADC_BASE            ADCA_BASE
#define VBUS_ADCRESULT_BASE      ADCARESULT_BASE
#define VBUS_ADC_SOC_NO          ADC_SOC_NUMBER5
#define VBUS_ADC_PIN             ADC_CH_ADCIN5
#define VBUS_ADC_TRIG_SOURCE     ADC_SOC_TRIG

#define I_DC_ADC_BASE            ADCA_BASE
#define I_DC_ADCRESULT_BASE      ADCARESULT_BASE
#define I_DC_ADC_SOC_NO          ADC_SOC_NUMBER6
#define I_DC_ADC_PIN             ADC_CH_ADCIN3
#define I_DC_ADC_TRIG_SOURCE     ADC_SOC_TRIG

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

#define II_FB1 ADC_readResult(II_ADCRESULT_BASE, II_1_ADC_SOC_NO)
#define II_FB2 ADC_readResult(II_ADCRESULT_BASE, II_2_ADC_SOC_NO)
#define II_FB3 ADC_readResult(II_ADCRESULT_BASE, II_3_ADC_SOC_NO)
#define II_FB4 ADC_readResult(II_ADCRESULT_BASE, II_4_ADC_SOC_NO)

#define VAC_FB  ADC_readResult(VO_ADCRESULT_BASE, VO_ADC_SOC_NO)
#define VBUS_FB ADC_readResult(VBUS_ADCRESULT_BASE, VBUS_ADC_SOC_NO)
#define V_DC165_FB ADC_readResult(I_DC_ADCRESULT_BASE, I_DC_ADC_SOC_NO)

#define ACQPS_SYS_CLKS     50
#define REFERENCE_VDAC     0
#define REFERENCE_VREF     1

#define ADC_PU_SCALE_FACTOR  (float32_t)(0.000244140625)

#define GET_TASK_A_TIMER_OVERFLOW_STATUS    CPUTimer_getTimerOverflowStatus(CPUTIMER0_BASE)
#define CLEAR_TASK_A_TIMER_OVERFLOW_FLAG    CPUTimer_clearOverflowFlag(CPUTIMER0_BASE)

#define GET_TASK_B_TIMER_OVERFLOW_STATUS    CPUTimer_getTimerOverflowStatus(CPUTIMER1_BASE)
#define CLEAR_TASK_B_TIMER_OVERFLOW_FLAG    CPUTimer_clearOverflowFlag(CPUTIMER1_BASE)

// #define GET_TASK_C_TIMER_OVERFLOW_STATUS    CPUTimer_getTimerOverflowStatus(CPUTIMER2_BASE)
// #define CLEAR_TASK_C_TIMER_OVERFLOW_FLAG    CPUTimer_clearOverflowFlag(CPUTIMER2_BASE)


//*****************************************************************************globals*****************************************************************************

//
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
float32_t invIiInst;
extern float32_t invVoInst;

//
// Inverter Side Inductor Current Measurement Offset
//
extern volatile float32_t invIiOffset;
//
// Output current measurement
//
extern float32_t invIoInst;

//
// Output current measurement
//
extern volatile float32_t invIoSDOffset;
extern volatile float32_t invVoOffset, invVoSDOffset;

//
// Inv DC Bus Voltage Measurement
//
extern volatile float32_t invVbusInst;
extern volatile float32_t invVbusOffset, invVbusSDOffset;
extern volatile float32_t invVbusAvg;
extern volatile float32_t invModIndex;

//
// Peak value of the Ii/ Io current set point
//
extern volatile float32_t invIiRef, invIoRef;
extern volatile float32_t invVoRef;

//
// Instantaneous Ii, Io reference = invIiRef* Angle
//
extern float32_t invIiRefInst, invIoRefInst;

//
// Instantaneous Vo reference = invVoRef* Angle
//
extern volatile float32_t invVoRefInst;

//
// DC bus reference
//
extern volatile float32_t invVbusRef;

//
// Voltage Error
//
extern volatile float32_t voltage_error;

//
// Display Values
//
extern float32_t guiVbus;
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

// Variables used to calibrate measurement offsets
//Offset filter coefficient K1: 0.05/(T+0.05);
extern float32_t k1;
//Offset filter coefficient K2: T/(T+0.05)
extern float32_t k2;
extern int16_t offsetCalCounter;
extern float32_t offset165;

//
// Duty variables for inverter (per unit and compare register values)
// per unit duty value
extern float32_t invDutyPU, invDutyPUPrev;
//
extern int16_t invDuty, invDutyCompl;


//
// Flags for clearing trips and closing the loops and the Relay
extern int16_t closeILoopInv, closeVLoopInv, clearInvTrip, rlyConnect;
// Flags for detecting ZCD
extern float32_t invSine, invSinePrev;
extern int16_t zeroCrossDetectFlag;
extern volatile int16_t period;

//
// Sine analyzer block for RMS Volt, Curr and Power measurements
extern POWER_MEAS_SINE_ANALYZER sine_mains;

enum enum_boardStatus {
    boardStatus_Idle = 0,
    boardStatus_NoFault = 1,
    boardStatus_OverCurrentTrip = 2,
    boardStatus_EmulatorStopTrip = 3,
};
extern enum enum_boardStatus boardStatus;

//
// function prototypes
//
void setupInverterPWM(uint32_t base1,uint32_t base2, uint16_t pwm_period_ticks,
                      uint16_t pwm_dbred_ticks, uint16_t pwm_dbfed_ticks);
void setupBoardProtection( float32_t current_limit, float32_t current_max_sense);
void calibrateOffset(volatile float32_t *invIiOffset, float32_t k1, float32_t k2);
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
void setupProfilingGPIO(void);
void setupRelayGPIO(void);
void CpuTimers(void);
void updateBoardStatus(void);
void initGlobalVariables(void);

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
    uint16_t raw_Mains_soc1 = ADC_readResult(INV_Mains_ADCRESULTREGBASE, INV_Mains_ADC_SOC_NO_1);
    uint16_t raw_Mains_soc2 = ADC_readResult(INV_Mains_ADCRESULTREGBASE, INV_Mains_ADC_SOC_NO_2);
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

static inline void readCurrVolADCSignals(volatile float32_t *offset,
                                         volatile float32_t *VBUS_inst,
                                         volatile float32_t *VBUS_offset,
                                         volatile float32_t *VO_inst,
                                         volatile float32_t *II_inst,
                                         volatile float32_t *II_offset)
{
    (*offset) = ((float32_t) (V_DC165_FB))*ADC_PU_SCALE_FACTOR;
    (*VBUS_inst) = ((float32_t)(VBUS_FB))*ADC_PU_SCALE_FACTOR+(*VBUS_offset);

    (*VO_inst)= (((float32_t)(VAC_FB))*ADC_PU_SCALE_FACTOR - 0.5f)*2.0f;
    (*II_inst) = (((float32_t) ((II_FB1 + II_FB2 + II_FB3 + II_FB4))*
                                 ADC_PU_SCALE_FACTOR*0.25f - (*II_offset)))*2.0f;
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
        closeILoopInv = 1;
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
        invIiRef = 0;
    }

    invSinePrev = invSine;
}

static inline void updateInverterPWM(uint32_t base1, uint32_t base2,
                                     float32_t duty)
{
    uint16_t invDuty;

    invDuty= ((float32_t)(INV_PWM_PERIOD/2.0f)) * (1.0f-fabsf(duty));

    if(invDuty==(EPWM_getTimeBasePeriod(base1)))
    {
        invDuty=invDuty-1;
    }

    EPWM_setCounterCompareValue(base1,EPWM_COUNTER_COMPARE_A,invDuty);
    EPWM_setCounterCompareValue(base2,EPWM_COUNTER_COMPARE_A,1);

    // Used for debugging purposes
    // wait for the PWM to start counting down
    // make sure the PWM is counting down
	// if(EPWM_getTimeBaseCounterDirection(base1)==0)
	// {
    if(duty>=0)
    {
        // CTR = CMPA@UP , set to 1
        EPWM_setActionQualifierAction(base1, EPWM_AQ_OUTPUT_A ,
                EPWM_AQ_OUTPUT_HIGH, EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);
        // CTR = CMPA@Down , toggle
        EPWM_setActionQualifierAction(base1, EPWM_AQ_OUTPUT_A ,
                EPWM_AQ_OUTPUT_TOGGLE, EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA);
        // CTR=0, clear to 0
        EPWM_setActionQualifierAction(base1, EPWM_AQ_OUTPUT_A ,
                EPWM_AQ_OUTPUT_LOW, EPWM_AQ_OUTPUT_ON_TIMEBASE_ZERO);
        // CTR = CMPA@Down , clear
        EPWM_setActionQualifierAction(base2, EPWM_AQ_OUTPUT_A ,
                EPWM_AQ_OUTPUT_LOW, EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA);
    }
    else
    {
        // CTR = CMPA@UP , clear to 0
        EPWM_setActionQualifierAction(base1, EPWM_AQ_OUTPUT_A ,
                EPWM_AQ_OUTPUT_LOW, EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);
        // CTR = CMPA@Down , toggle
        EPWM_setActionQualifierAction(base1, EPWM_AQ_OUTPUT_A ,
                EPWM_AQ_OUTPUT_TOGGLE, EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA);
        // CTR=0, set to 1
        EPWM_setActionQualifierAction(base1, EPWM_AQ_OUTPUT_A ,
                EPWM_AQ_OUTPUT_HIGH, EPWM_AQ_OUTPUT_ON_TIMEBASE_ZERO);
        // CTR = CMPA@Down , set
        EPWM_setActionQualifierAction(base2, EPWM_AQ_OUTPUT_A ,
                EPWM_AQ_OUTPUT_HIGH, EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA);
    }
	// }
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

#endif
