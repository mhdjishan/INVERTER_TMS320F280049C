#include "i_cube.h"

RAMPGEN rgen1;

// DF22
DCL_DF22 gv_pr1 = DF22_DEFAULTS;
DCL_DF22 gv_r3 = DF22_DEFAULTS;
DCL_DF22 gv_r5 = DF22_DEFAULTS;
DCL_DF22 gv_r7 = DF22_DEFAULTS;
DCL_DF22 gv_r9 = DF22_DEFAULTS;
DCL_DF22 gv_r11 = DF22_DEFAULTS;
DCL_DF22 gv_lead_lag = DF22_DEFAULTS;

float32_t gv_out;
float32_t gv_lead_lag_out;

//
// for tuning PR and R controllers
float32_t kpV_1H;
float32_t kiV_1H, kiV_3H, kiV_5H, kiV_7H;
float32_t woV_1H, woV_3H, woV_5H, woV_7H;
float32_t wrcV_1H, wrcV_3H, wrcV_5H, wrcV_7H;

uint16_t guiInvStart;
uint16_t InvStart;
uint16_t gpio_value;
uint16_t guiInvStop;
int16_t slewState;

enum enum_boardState {
    boardState_InverterOFF = 0,
    boardState_CheckDCBus = 1,
    boardState_RlyConnect = 2,
    boardState_InverterON = 3,
    boardState_TripCondition = 4,
};
enum enum_boardState boardState = boardState_InverterOFF;

// extern to access tables in ROM
extern long FPUsinTable[];

//
// Variable declarations for state machine
void (*Alpha_State_Ptr)(void);  // Base States pointer
void (*A_Task_Ptr)(void);       // State pointer A branch
void (*B_Task_Ptr)(void);       // State pointer B branch
void (*C_Task_Ptr)(void);       // State pointer C branch

//
//ADC measurement related 
//
volatile float32_t Mains_raw_pu;
volatile float32_t INV_Mains_sensed_pu;

volatile float32_t invACV_raw_pu;
volatile float32_t INV_invACV_sensed_pu;

volatile float32_t invACI_raw_pu;
volatile float32_t INV_invACI_sensed_pu;

volatile float32_t INV_DCV_sensed_pu;
volatile float32_t INV_DCI_sensed_pu;

float32_t INV_Mains_offset_pu;
float32_t INV_invACV_offset_pu;
float32_t INV_invACI_offset_pu;

volatile float32_t invVoRef;
volatile float32_t invVoRefInst;
volatile float32_t voltage_error;

// Display Values
float32_t guiVbus;
float32_t guiACFreq;
float32_t guiPrms;
float32_t guiIrms;
volatile float32_t guiVrms;
float32_t guiVavg;
float32_t guiVo;
float32_t guiIi;
float32_t guiIo;
float32_t guiPowerFactor;
float32_t guiVA;
float32_t guiFreqAvg;
float32_t guiVema;

//
// Variables used to calibrate measurement offsets
//Offset filter coefficient K1: 0.05/(T+0.05);
float32_t k1 = 0.998;
//Offset filter coefficient K2: T/(T+0.05)
float32_t k2 = 0.001999;
int16_t offsetCalCounter;

float32_t invDutyPU,invDutyPUPrev;
int16_t invDuty;

// Flags for clearing trips and closing the loops and the Relay
int16_t closeVLoopInv, clearInvTrip, rlyConnect;

// Flags for detecting ZCD
float32_t invSine, invSinePrev;
int16_t zeroCrossDetectFlag;
volatile int16_t period;

// Sine analyzer block for RMS Volt, Curr and Power measurements
POWER_MEAS_SINE_ANALYZER sine_mains;

int16_t i;
enum enum_boardStatus boardStatus = boardStatus_Idle;

//////////////////////////////////////////////////////////////////////////////////////////////////////////


// // // ADC timer_isr variables
volatile float32_t temp_sum_squares_ac_pu = 0.0f;    // Changed to float to avoid casting in ISR
volatile float32_t sum_squares_ac_pu = 0.0f;      // Changed to float
volatile uint16_t sample_counter = 0;
volatile bool data_ready_flag = false;
volatile float32_t guiVrms_Volts;
volatile float32_t guiVrms_Volts_pu;



////////////////////////////////////////////////////////////////////////////////////////////////////////////

//
// Main
//
void main(void)
{
    // Initialize device clock and peripherals
    //
    Device_init();
    // Disable pin locks and enable internal pull-ups.
    //
    Device_initGPIO();
    // Initialize PIE and clear PIE registers. Disables CPU interrupts.
    //
    Interrupt_initModule();
    Interrupt_initVectorTable();

    // initialize CPU timers
    CpuTimers();

    // Tasks State-machine init
    Alpha_State_Ptr = &A0;
    A_Task_Ptr = &A1;
    B_Task_Ptr = &B1;

    // Stop all PWM mode clock
    SysCtl_disablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC); // disable PWM CLK Counting

    setupInverterPWM(INV_PWM1_BASE,INV_PWM2_BASE, INV_PWM_PERIOD,INV_DEADBAND_PWM_COUNT, INV_DEADBAND_PWM_COUNT);
    setupADC();
    setupProfilingGPIO();
    setupRelayGPIO();
    setupSwitchGPIO();

    //
    // Control Variable specific to the voltage source inverter Initialization
    //
    // RAMPGEN
    RAMPGEN_reset(&rgen1);
    rgen1.freq = (float32_t)(AC_FREQ);
    rgen1.stepAngleMax = (float32_t)(1.0/INV_PWM_SWITCHING_FREQUENCY);

    kpV_1H = KPV_1H;
    kiV_1H = KIV_1H;
    wrcV_1H= WRCV_1H;
    woV_1H = 2.0*PI_VALUE*AC_FREQ;
    computeDF22_PRcontrollerCoeff(&gv_pr1, kpV_1H,kiV_1H,woV_1H,
                                   ISR_CONTROL_FREQUENCY,wrcV_1H);

    kiV_3H = KIV_3H;
    wrcV_3H = WRCV_3H;
    woV_3H = 2.0*PI_VALUE*AC_FREQ*3;
    computeDF22_PRcontrollerCoeff(&gv_r3, 0,kiV_3H,woV_3H,
                                   ISR_CONTROL_FREQUENCY,wrcV_3H);

    kiV_5H = KIV_5H;
    wrcV_5H = WRCV_5H;
    woV_5H = 2.0*PI_VALUE*AC_FREQ*5;
    computeDF22_PRcontrollerCoeff(&gv_r5, 0,kiV_5H,woV_5H,
                                   ISR_CONTROL_FREQUENCY,wrcV_5H);

    kiV_7H = KIV_7H;
    wrcV_7H = WRCV_7H;
    woV_7H = 2.0*PI_VALUE*AC_FREQ*7;
    computeDF22_PRcontrollerCoeff(&gv_r7, 0,kiV_7H,woV_7H,
                                   ISR_CONTROL_FREQUENCY,wrcV_7H);

    gv_lead_lag.a1=(float32_t)(GV_LEAD_LAG_A1);
    gv_lead_lag.a2=(float32_t)(GV_LEAD_LAG_A2);
    gv_lead_lag.b0=(float32_t)(GV_LEAD_LAG_B0);
    gv_lead_lag.b1=(float32_t)(GV_LEAD_LAG_B1);
    gv_lead_lag.b2=(float32_t)(GV_LEAD_LAG_B2);
    gv_lead_lag.x1 = 0;
    gv_lead_lag.x2 = 0;

    //
    // sine analyzer initialization
    //
    POWER_MEAS_SINE_ANALYZER_reset(&sine_mains);
    sine_mains.sampleFreq = (float32_t)(ISR_CONTROL_FREQUENCY);
    sine_mains.threshold = (float32_t)(0.25);
    sine_mains.nSamplesMax = ISR_CONTROL_FREQUENCY/UNIVERSAL_GRID_MIN_FREQ;
    sine_mains.nSamplesMin = ISR_CONTROL_FREQUENCY/UNIVERSAL_GRID_MAX_FREQ;
    sine_mains.emaFilterMultiplier = 2.0f/ISR_CONTROL_FREQUENCY;

    //
    // Initialize global variables generic to the board like ones used
    // to read current values etc
    initGlobalVariables();

    // Enable PWM Clocks
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);  // enable PWM CLK Counting

    setupADCtrigg();
    //
    // Offset Calibration Routine and set up
    // INV_calibrateOffset(&INV_invACI_offset_pu, 
    //                         k1, k2, INV_invACI_ADCRESULTREGBASE, INV_invACI_ADC_SOC_NO_1);
    // INV_calibrateOffset(&INV_invACV_offset_pu, 
    //                         k1, k2, INV_invACV_ADCRESULTREGBASE, INV_invACV_ADC_SOC_NO_1);                       
    // INV_calibrateOffset(&INV_Mains_offset_pu,
    //                         k1, k2, INV_MAINS_ADCRESULTREGBASE, INV_MAINS_ADC_SOC_NO_1);
    INV_invACI_offset_pu = 0.5f;
    INV_invACV_offset_pu = 0.5f;    // FOR HARD CODING THE offsets in case needed temporary
    INV_Mains_offset_pu = 0.5f;

    // setup protection and trips for the board
    // setupBoardProtection( I_TRIP_LIMIT,I_MAX_SENSE);

    // ISR Mapping

    //PWM11 INT is used to trigger the ISR
    Interrupt_register(INV_ISR, &inverterISR);

    // INT on PRD event
    EPWM_setInterruptSource(INV_ISR_TRIG_PWM_BASE,EPWM_INT_TBCTR_U_CMPB); // change here if you see see any distortion on the peak of the sine wave = piont no 1/5
    EPWM_setInterruptEventCount(INV_ISR_TRIG_PWM_BASE,CNTRL_ISR_FREQ_RATIO);
    EPWM_enableInterrupt(INV_ISR_TRIG_PWM_BASE);
    EPWM_clearEventTriggerInterruptFlag(INV_ISR_TRIG_PWM_BASE);
    Interrupt_clearACKGroup(INV_ISR_PIE_GROUP_NO);
    EPWM_clearEventTriggerInterruptFlag(INV_ISR_TRIG_PWM_BASE);
    Interrupt_enable(INV_ISR);

    EINT;  // Enable Global interrupt INTM
    ERTM;  // Enable Global realtime interrupt DBGM

    // IDLE loop. Just sit and loop forever, periodically will branch into
    // A0-A3, B0-B3, C0-C3 tasks
    // Frequency of this branching is set in setupDevice routine:
    EPWM_forceTripZoneEvent(INV_PWM1_BASE, EPWM_TZ_FORCE_EVENT_OST);
    EPWM_forceTripZoneEvent(INV_PWM2_BASE, EPWM_TZ_FORCE_EVENT_OST);
    while(1)
    {
        (*Alpha_State_Ptr)();   // jump to an Alpha state (A0,B0,...)
        if(data_ready_flag)
        {
            data_ready_flag = false;
            // Calculate RMS
        // Using the double-underscore intrinsic forces the TMU hardware instruction!
            guiVrms_Volts_pu = __sqrt(sum_squares_ac_pu * 0.005f) ;
            guiVrms_Volts =guiVrms_Volts_pu * VAC_MAX_SENSE;
        }
    }
}

//TODO Inverter ISR Code
interrupt void inverterISR(void)
{
    GPIO_writePin(GPIO_PROFILING1,1);

    // Read inverter Current and Voltage Measurements
    INV_Out_ACCurrent();
    INV_Out_ACVoltage();
    INV_DCVoltage();
    //
    // Generate the RAMP angle
    
    RAMPGEN_run(&rgen1);
    
    //
    // Use the angle value to compute the sine value
    //
    invSine = sinf((rgen1.out)*6.283185307f);
    if (guiInvStart == 1 )
    {
        detectZeroCrossingClearPWMTrip(INV_PWM1_BASE,INV_PWM2_BASE);

        invVoRefInst = invSine * invVoRef;

        if(closeVLoopInv==1)
        {
            voltage_error = invVoRefInst - INV_invACV_sensed_pu;
            
            gv_out = DCL_runDF22_C1(&gv_pr1, voltage_error)
                   + DCL_runDF22_C1(&gv_r3, voltage_error)
                   + DCL_runDF22_C1(&gv_r5, voltage_error)
                   + DCL_runDF22_C1(&gv_r7, voltage_error);

            //gv_lead_lag_out= DCL_runDF22_C1(&gv_lead_lag, gv_out);
            
            invDutyPU = (gv_out + invVoRefInst) / (INV_DCV_sensed_pu * DC_TO_AC_SCALE_RATIO);
            invDutyPU = (invDutyPU > (float32_t)(0.98)) ? (float32_t)(0.98) : invDutyPU;
            invDutyPU = (invDutyPU < (float32_t)(-0.98)) ? (float32_t)(-0.98) : invDutyPU;
        }
        else
        {
            invDutyPU = 0;
        }
        updateInverterPWM(INV_PWM1_BASE,INV_PWM2_BASE, invDutyPU);
    }
    //ac calculation
    temp_sum_squares_ac_pu += (INV_invACV_sensed_pu * INV_invACV_sensed_pu);
    sample_counter++;
    if(sample_counter >= 200)
    {
        sum_squares_ac_pu = temp_sum_squares_ac_pu; 
        temp_sum_squares_ac_pu = 0.0f; 
        sample_counter = 0;
        data_ready_flag = true;
    }
    //
    invDutyPUPrev = invDutyPU;
    guiVbus = INV_DCV_sensed_pu * VDCBUS_MAX_SENSE; 
    guiVo = INV_invACV_sensed_pu * VAC_MAX_SENSE;
    guiIi = INV_invACI_sensed_pu*I_MAX_SENSE;
    //
    // Calculate RMS input voltage and input frequency
    sine_mains.i = INV_invACI_sensed_pu;
    sine_mains.v = INV_invACV_sensed_pu;
    POWER_MEAS_SINE_ANALYZER_run(&sine_mains);
    guiIrms = sine_mains.iRms*I_MAX_SENSE;
    guiVrms = sine_mains.vRms*VAC_MAX_SENSE;
    guiPrms = sine_mains.pRms*VAC_MAX_SENSE*I_MAX_SENSE;
    guiPowerFactor = sine_mains.powerFactor;
    guiVA = sine_mains.vaRms*VAC_MAX_SENSE*I_MAX_SENSE;
    guiFreqAvg = sine_mains.acFreqAvg;

    EPWM_clearEventTriggerInterruptFlag(INV_ISR_TRIG_PWM_BASE);
    Interrupt_clearACKGroup(INV_ISR_PIE_GROUP_NO);

    GPIO_writePin(GPIO_PROFILING1,0);
}// MainISR Ends Here

//=============================================================================
//  STATE-MACHINE SEQUENCING AND SYNCRONIZATION FOR SLOW BACKGROUND TASKS
//=============================================================================

//--------------------------------- SFRAMEWORK --------------------------------
void A0(void)
{
    //
    // loop rate synchronizer for A-tasks
    if(GET_TASK_A_TIMER_OVERFLOW_STATUS == 1)   //controllling factor of this task , check the time and comment it
    {
        CLEAR_TASK_A_TIMER_OVERFLOW_FLAG;   // clear flag
        (*A_Task_Ptr)();        // jump to an A Task (A1,A2,A3,...)
    }

    Alpha_State_Ptr = &B0;      // Comment out to allow only A tasks
}

void B0(void)
{
    // loop rate synchronizer for B-tasks
    if(GET_TASK_B_TIMER_OVERFLOW_STATUS == 1)
    {
        CLEAR_TASK_B_TIMER_OVERFLOW_FLAG;               // clear flag
        (*B_Task_Ptr)();        // jump to a B Task (B1,B2,B3,...)
    }

    Alpha_State_Ptr = &A0;      // back to task A
}

//=============================================================================
//  A - TASKS (executed in every 1 msec)
//=============================================================================

void A1(void)
{
    // if(GPIO(10)==1) // if there is an switch and i want to give that condition here 
    // {

    // }
    if(rlyConnect==1)
    {
        closeRelay();
    }
    else
    {
        openRelay();
        invVoRef = 0;
    }
    gpio_value = GPIO_readPin(GPIO_INV_SWITCH) ;
    //-------------------
    //the next time CpuTimer0 'counter' reaches Period value go to A2
    A_Task_Ptr = &A1; // if i have the task A2 then point the pointer to that task since there is no such task we just point to the same task instead so that task will repeat based on the timer0
    //-------------------
}
//=============================================================================
//  B - TASKS (executed in every 5 msec)
//=============================================================================

//----------------------------------------
void B1(void)
//----------------------------------------
{
    updateBoardStatus();
    //
    // the next time CpuTimer1 'counter' reaches Period value go to B2
    B_Task_Ptr = &B2;
}

//----------------------------------------
void B2(void)
//----------------------------------------
{
    switch(boardState)
    {
        case boardState_InverterOFF:
            if (InvStart == 1)
                {
                    InvStart = 0;
                    boardState = boardState_CheckDCBus;
                }
            break;
        case boardState_CheckDCBus:
            if(guiVbus > VDCBUS_MIN && guiVbus < VDCBUS_MAX) // maximum and minimum voltage should be set here.
            {
                boardState = boardState_RlyConnect;
                rlyConnect = 1;
                slewState = 20;
            }
            break;
        case boardState_RlyConnect:
            slewState--;
            if(slewState==0)
            {
                boardState = boardState_InverterON;
                invVoRef = 0;
                clearInvTrip = 1;
            }
            break;
        case boardState_InverterON:

             if (GPIO_readPin(GPIO_INV_SWITCH) == 0)
             {  
                guiInvStart = 1;
                if(invVoRef<((float32_t)VAC_TYPICAL*(float32_t)1.414/(float32_t)VAC_MAX_SENSE))
                {
                    invVoRef = invVoRef+0.005f;
                }
             }
             else 
             {
                guiInvStart = 0;
               // guiInvStop = 1; // this is an imp flag use this in the protection code 
                EPWM_forceTripZoneEvent(INV_PWM1_BASE, EPWM_TZ_FORCE_EVENT_OST);
                EPWM_forceTripZoneEvent(INV_PWM2_BASE, EPWM_TZ_FORCE_EVENT_OST);
                boardState = boardState_CheckDCBus;
             }
            if(guiInvStop==1)
                {
                    guiInvStop = 0;
                    boardState = boardState_InverterOFF;
                    invVoRef = 0;
                    rlyConnect = 0;
                    closeVLoopInv = 0;
                }
            if(boardStatus==boardStatus_OverCurrentTrip ||
               boardStatus== boardStatus_EmulatorStopTrip)
            {
                boardState= boardState_TripCondition;
                guiInvStart = 0 ;
                boardState = boardState_InverterOFF;
            }
            break;
        case boardState_TripCondition: break;
    }
    B_Task_Ptr = &B1;
}

void initGlobalVariables(void)
{
    // Gui Variables
    guiVbus = 0;
    guiACFreq = 0;
    guiPrms = 0;
    guiIrms = 0;
    guiVrms = 0;
    guiVavg = 0;
    guiFreqAvg = 0;
    guiVema = 0;
    // Variable initialization
    invVoRef = 0;
    invVoRefInst = 0;
    offsetCalCounter = 0;
    invDutyPU = 0;
    invDuty = 0;
    closeVLoopInv = 0;
    clearInvTrip = 0;
    rlyConnect = 0;
    invSine = 0;
    invSinePrev = 0;
    zeroCrossDetectFlag = 0;

    //
    //ADC measurement related 
    //
    Mains_raw_pu= 0;
    INV_Mains_sensed_pu = 0;

    invACV_raw_pu = 0;
    INV_invACV_sensed_pu = 0;

    invACI_raw_pu = 0;
    INV_invACI_sensed_pu = 0;

    INV_DCV_sensed_pu = 0;
    INV_DCI_sensed_pu = 0;

    INV_Mains_offset_pu = 0;
    INV_invACV_offset_pu = 0;
    INV_invACI_offset_pu = 0;
    
    guiInvStart = 0;
    guiInvStop = 0;
    InvStart = 1;
}

// TODO computeDF22_PIcontrollerCoeff()
void computeDF22_PIcontrollerCoeff(DCL_DF22 *v, float32_t gain, float32_t z0,
                                   float32_t fsw)
{
    float32_t temp1;
    temp1 = gain/(2*fsw);

    v->b0=(2.0f*fsw+z0)*temp1;
    v->b1=(-2.0f*fsw+z0)*temp1;
    v->b2 = 0;
    v->a1=-1.0f;
    v->a2 = 0;
    v->x1 = 0;
    v->x2 = 0;
}

//TODO computeDF22_PRcontrollerCoeff(
void computeDF22_PRcontrollerCoeff(DCL_DF22 *v, float32_t kp, float32_t ki,
                                   float32_t wo, float32_t fs, float32_t wrc )
{
    float32_t temp1, temp2, wo_adjusted;
    wo_adjusted = 2.0f*fs*tanf(wo/(2.0f*fs));

    temp1 = 4.0f*fs*fs+wo_adjusted*wo_adjusted+4.0f*fs*wrc;
    temp2 = 4.0f*ki*wrc*fs/temp1;
    v->b0 = temp2;
    v->b1 = 0;
    v->b2=-temp2;
    v->a1=((-8.0f*fs*fs+2.0f*wo_adjusted*wo_adjusted)/temp1);
    v->a2=((temp1-8.0f*fs*wrc)/temp1);
    v->x1 = 0;
    v->x2 = 0;

    if(kp!=0)
    {
        v->b0+=kp;
        v->b1+=kp*v->a1;
        v->b2+=kp*v->a2;
    }

    v->a1=(v->a1);
    v->a2=(v->a2);
}

void updateBoardStatus(void)
{
    if(EPWM_getTripZoneFlagStatus(INV_PWM1_BASE)==0 &&
       EPWM_getTripZoneFlagStatus(INV_PWM2_BASE)==0)
    {
        boardStatus = boardStatus_NoFault;
    }
    else
    {
        if((EPWM_getTripZoneFlagStatus(INV_PWM1_BASE)&EPWM_TZ_INTERRUPT_DCAEVT1)!=0 ||
           (EPWM_getTripZoneFlagStatus(INV_PWM2_BASE)&EPWM_TZ_INTERRUPT_DCAEVT1)!=0)
        {
            boardStatus = boardStatus_OverCurrentTrip;
            if(closeVLoopInv==1)
            {
                rlyConnect = 0;
                openRelay();
                invVoRef = 0;
            }

        }
        else if((EPWM_getTripZoneFlagStatus(INV_PWM1_BASE)&EPWM_TZ_INTERRUPT_CBC)!=0 || (EPWM_getTripZoneFlagStatus(INV_PWM2_BASE)&EPWM_TZ_INTERRUPT_CBC)!=0)
        {
            boardStatus = boardStatus_EmulatorStopTrip;
            rlyConnect = 0;
            openRelay();
            invVoRef = 0;
        }
        else if ((EPWM_getTripZoneFlagStatus(INV_PWM1_BASE)& EPWM_TZ_INTERRUPT_OST)!=0 &&
                 (EPWM_getTripZoneFlagStatus(INV_PWM2_BASE)&EPWM_TZ_INTERRUPT_OST)!=0 )
        {
            boardStatus = boardStatus_Idle;
        }
    }
}

//calibration
void INV_calibrateOffset(volatile float32_t *sensedOffset,
                         float32_t k1, float32_t k2, uint32_t adc_result_base, ADC_SOCNumber soc_number)
{
    int16_t offsetCalCounter = 0;
    
    // Match the new timing: CMPB = 50, counting UP
    EPWM_setCounterCompareValue(INV_ISR_TRIG_PWM_BASE, EPWM_COUNTER_COMPARE_B, 50);  // change here if you see see any distortion on the peak of the sine wave = piont no 4/5
    EPWM_setInterruptSource(INV_ISR_TRIG_PWM_BASE, EPWM_INT_TBCTR_U_CMPB);  // change here if you see see any distortion on the peak of the sine wave = piont no 5/5
    EPWM_setInterruptEventCount(INV_ISR_TRIG_PWM_BASE, 1);
    EPWM_enableInterrupt(INV_ISR_TRIG_PWM_BASE);
    EPWM_clearEventTriggerInterruptFlag(INV_ISR_TRIG_PWM_BASE);

    offsetCalCounter = 0;
    while(offsetCalCounter < 20000)
    {
        if(EPWM_getEventTriggerInterruptStatus(INV_ISR_TRIG_PWM_BASE) == 1)
        {
            DEVICE_DELAY_US(2); // Wait for ADC to finish before reading

            if(offsetCalCounter > 1000)
            {
                uint16_t raw_adc_x1 = ADC_readResult(adc_result_base, soc_number);
                *sensedOffset =  k1 * (*sensedOffset) +
                                        k2 * raw_adc_x1 * ADC_PU_SCALE_FACTOR;     
            }
            EPWM_clearEventTriggerInterruptFlag(INV_ISR_TRIG_PWM_BASE);
            offsetCalCounter++;
        }
    }
}

//
//Initialization code from here
//

void CpuTimers(void)
{
    // Initialize timer period to maximum
    CPUTimer_setPeriod(CPUTIMER0_BASE, DEVICE_SYSCLK_FREQ/1000 ); // 1Khz
    // Initialize timer period to maximum
    CPUTimer_setPeriod(CPUTIMER1_BASE, DEVICE_SYSCLK_FREQ/100 ); // 100Hz

    // Initialize pre-scale counter to divide by 1 (SYSCLKOUT)
    CPUTimer_setPreScaler(CPUTIMER0_BASE, 0);
    // Initialize pre-scale counter to divide by 1 (SYSCLKOUT)
    CPUTimer_setPreScaler(CPUTIMER1_BASE, 0);

    // Make sure timer is stopped
    CPUTimer_stopTimer(CPUTIMER0_BASE);
    CPUTimer_stopTimer(CPUTIMER1_BASE);

    CPUTimer_setEmulationMode(CPUTIMER0_BASE,
                              CPUTIMER_EMULATIONMODE_STOPAFTERNEXTDECREMENT);
    CPUTimer_setEmulationMode(CPUTIMER1_BASE,
                              CPUTIMER_EMULATIONMODE_STOPAFTERNEXTDECREMENT);

    // Reload all counter register with period value
    CPUTimer_reloadTimerCounter(CPUTIMER0_BASE);
    CPUTimer_reloadTimerCounter(CPUTIMER1_BASE);

    CPUTimer_resumeTimer(CPUTIMER0_BASE);
    CPUTimer_resumeTimer(CPUTIMER1_BASE);
}

void setupInverterPWM(uint32_t base1, uint32_t base2, uint16_t pwm_period_ticks,
                      uint16_t pwm_dbred_ticks, uint16_t pwm_dbfed_ticks)
{
    //
    // PWM clock on F2837x is divided by 2
    // Deadband needs to be 0.5us => 10ns*50=500ns
    // Time Base SubModule Registers
    //
    EPWM_setPeriodLoadMode(base1,EPWM_PERIOD_SHADOW_LOAD);
    EPWM_setTimeBasePeriod(base1,pwm_period_ticks >>1);
    EPWM_setTimeBaseCounter(base1,0);
    EPWM_setPhaseShift(base1,0);
    EPWM_setTimeBaseCounterMode(base1,EPWM_COUNTER_MODE_UP_DOWN);
    EPWM_setClockPrescaler(base1,EPWM_CLOCK_DIVIDER_1,EPWM_HSCLOCK_DIVIDER_1);

    EPWM_setPeriodLoadMode(base2,EPWM_PERIOD_SHADOW_LOAD);
    EPWM_setTimeBasePeriod(base2,pwm_period_ticks >>1);
    EPWM_setTimeBaseCounter(base2,0);
    EPWM_setPhaseShift(base2,0);
    EPWM_setTimeBaseCounterMode(base2,EPWM_COUNTER_MODE_UP_DOWN);
    EPWM_setClockPrescaler(base2,EPWM_CLOCK_DIVIDER_1,EPWM_HSCLOCK_DIVIDER_1);

    //
    // Counter Compare Submodule Registers
    //
    EPWM_setCounterCompareValue(base1,EPWM_COUNTER_COMPARE_A,0); // set duty 0% initially
    EPWM_setCounterCompareShadowLoadMode(base1,EPWM_COUNTER_COMPARE_A,EPWM_COMP_LOAD_ON_CNTR_ZERO);

    EPWM_setCounterCompareValue(base2,EPWM_COUNTER_COMPARE_A,0); // set duty 0% initially

    //
    // set as immediate mode
    //
    EPWM_disableCounterCompareShadowLoadMode(base2,EPWM_COUNTER_COMPARE_A);

    //
    // Action Qualifier SubModule Registers
    //

    //
    // to start don't configure the PWM to do anything
    //
    HWREGH(base1 + EPWM_O_AQCTLA) = 0 ;
    HWREGH(base2 + EPWM_O_AQCTLA) = 0 ;
    HWREGH(base1 + EPWM_O_AQCTLB) = 0 ;
    HWREGH(base2 + EPWM_O_AQCTLB) = 0 ;

    //
    // CTR = CMPA@Down , clear
    //

    EPWM_setActionQualifierAction(base1, EPWM_AQ_OUTPUT_A, 
                    EPWM_AQ_OUTPUT_HIGH, EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);
    EPWM_setActionQualifierAction(base1, EPWM_AQ_OUTPUT_A, 
                    EPWM_AQ_OUTPUT_LOW, EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA);

    // Leg 2 (Phase B) - Behaves exactly the same, but receives inverted math later
    EPWM_setActionQualifierAction(base2, EPWM_AQ_OUTPUT_A, 
                    EPWM_AQ_OUTPUT_HIGH, EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);
    EPWM_setActionQualifierAction(base2, EPWM_AQ_OUTPUT_A, 
                    EPWM_AQ_OUTPUT_LOW, EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA); 

    //
    // Active high complementary PWMs - Set up the deadband
    //
    EPWM_setDeadBandCounterClock(base1,EPWM_DB_COUNTER_CLOCK_FULL_CYCLE);
    EPWM_setRisingEdgeDelayCount(base1,pwm_dbred_ticks);
    EPWM_setFallingEdgeDelayCount(base1,pwm_dbred_ticks);
    EPWM_setDeadBandDelayMode(base1,EPWM_DB_RED,true);
    EPWM_setDeadBandDelayMode(base1,EPWM_DB_FED,true);
    EPWM_setRisingEdgeDeadBandDelayInput(base1,EPWM_DB_INPUT_EPWMA);
    EPWM_setFallingEdgeDeadBandDelayInput(base1,EPWM_DB_INPUT_EPWMA);
    EPWM_setDeadBandDelayPolarity(base1,EPWM_DB_FED,EPWM_DB_POLARITY_ACTIVE_LOW);
    EPWM_setDeadBandDelayPolarity(base1,EPWM_DB_RED,EPWM_DB_POLARITY_ACTIVE_HIGH);

    EPWM_setDeadBandCounterClock(base2,EPWM_DB_COUNTER_CLOCK_FULL_CYCLE);
    EPWM_setRisingEdgeDelayCount(base2,pwm_dbred_ticks);
    EPWM_setFallingEdgeDelayCount(base2,pwm_dbred_ticks);
    EPWM_setDeadBandDelayMode(base2,EPWM_DB_RED,true);
    EPWM_setDeadBandDelayMode(base2,EPWM_DB_FED,true);
    EPWM_setRisingEdgeDeadBandDelayInput(base2,EPWM_DB_INPUT_EPWMA);
    EPWM_setFallingEdgeDeadBandDelayInput(base2,EPWM_DB_INPUT_EPWMA);
    EPWM_setDeadBandDelayPolarity(base2,EPWM_DB_FED,EPWM_DB_POLARITY_ACTIVE_LOW);
    EPWM_setDeadBandDelayPolarity(base2,EPWM_DB_RED,EPWM_DB_POLARITY_ACTIVE_HIGH);

    //
    // configure PWM 1 as master and Phase 2 as slaves and let it
    // pass the sync in pulse from PWM1
    //
    EPWM_disablePhaseShiftLoad(base1);
    EPWM_setSyncOutPulseMode(base1,EPWM_SYNC_OUT_PULSE_ON_COUNTER_ZERO);
    EPWM_enablePhaseShiftLoad(base2);
    EPWM_setSyncOutPulseMode(base2,EPWM_SYNC_OUT_PULSE_ON_SOFTWARE);
    EPWM_setPhaseShift(base2,2);
    EPWM_setCountModeAfterSync(base2, EPWM_COUNT_MODE_UP_AFTER_SYNC);

    GPIO_setDirectionMode(INV_PWM1_H_GPIO,GPIO_DIR_MODE_OUT);
    GPIO_setPadConfig(INV_PWM1_H_GPIO,GPIO_PIN_TYPE_STD); // disable pull up
    GPIO_setPinConfig(INV_PWM1_H_GPIO_PIN_CONFIG);

    GPIO_setDirectionMode(INV_PWM1_L_GPIO,GPIO_DIR_MODE_OUT);
    GPIO_setPadConfig(INV_PWM1_L_GPIO,GPIO_PIN_TYPE_STD); // disable pull up
    GPIO_setPinConfig(INV_PWM1_L_GPIO_PIN_CONFIG);

    GPIO_setDirectionMode(INV_PWM2_H_GPIO,GPIO_DIR_MODE_OUT);
    GPIO_setPadConfig(INV_PWM2_H_GPIO,GPIO_PIN_TYPE_STD); // disable pull up
    GPIO_setPinConfig(INV_PWM2_H_GPIO_PIN_CONFIG);

    GPIO_setDirectionMode(INV_PWM2_L_GPIO,GPIO_DIR_MODE_OUT);
    GPIO_setPadConfig(INV_PWM2_L_GPIO,GPIO_PIN_TYPE_STD); // disable pull up
    GPIO_setPinConfig(INV_PWM2_L_GPIO_PIN_CONFIG);
}


void setupADC(void)
{
    ADC_setVREF(ADCA_BASE, ADC_REFERENCE_INTERNAL, ADC_REFERENCE_3_3V);
    ADC_setVREF(ADCB_BASE, ADC_REFERENCE_INTERNAL, ADC_REFERENCE_3_3V);
    ADC_setVREF(ADCC_BASE, ADC_REFERENCE_INTERNAL, ADC_REFERENCE_3_3V);
    //
    //Set ADCCLK divider to /2.
    //
    ADC_setPrescaler(ADCA_BASE, ADC_CLK_DIV_2_0);
    ADC_setPrescaler(ADCB_BASE, ADC_CLK_DIV_2_0);

    ADC_enableConverter(ADCA_BASE);
    ADC_enableConverter(ADCB_BASE);

    DEVICE_DELAY_US(1000);

    //
    //Setup conversion on ADC 
    //1.output ac current
    //
    ADC_setupSOC(INV_invACI_ADC_MODULE, INV_invACI_ADC_SOC_NO_1,
                 INV_invACI_ADC_TRIG_SOURCE,
                 INV_invACI_ADC_PIN, INV_invACI_ADC_ACQPS_SYS_CLKS);
    ADC_setupSOC(INV_invACI_ADC_MODULE, INV_invACI_ADC_SOC_NO_2,
                 INV_invACI_ADC_TRIG_SOURCE,
                 INV_invACI_ADC_PIN, INV_invACI_ADC_ACQPS_SYS_CLKS);
    //
    //2.output ac voltage
    //
    ADC_setupSOC(INV_invACV_ADC_MODULE, INV_invACV_ADC_SOC_NO_1,
                 INV_invACV_ADC_TRIG_SOURCE,
                 INV_invACV_ADC_PIN, INV_invACV_ADC_ACQPS_SYS_CLKS);
    ADC_setupSOC(INV_invACV_ADC_MODULE, INV_invACV_ADC_SOC_NO_2,
                 INV_invACV_ADC_TRIG_SOURCE,
                 INV_invACV_ADC_PIN, INV_invACV_ADC_ACQPS_SYS_CLKS);

    //3. mains ac voltage
    ADC_setupSOC(INV_MAINS_ADC_MODULE, INV_MAINS_ADC_SOC_NO_1,
                 INV_MAINS_ADC_TRIG_SOURCE,
                 INV_MAINS_ADC_PIN, INV_MAINS_ADC_ACQPS_SYS_CLKS);
    ADC_setupSOC(INV_MAINS_ADC_MODULE, INV_MAINS_ADC_SOC_NO_2,
                 INV_MAINS_ADC_TRIG_SOURCE,
                 INV_MAINS_ADC_PIN, INV_MAINS_ADC_ACQPS_SYS_CLKS);
    //
    //4.DC voltage sense
    //
    ADC_setupSOC(INV_DCV_ADC_MODULE, INV_DCV_ADC_SOC_NO_1,
                 INV_DCV_ADC_TRIG_SOURCE,
                 INV_DCV_ADC_PIN, INV_DCV_ADC_ACQPS_SYS_CLKS);
    ADC_setupSOC(INV_DCV_ADC_MODULE, INV_DCV_ADC_SOC_NO_2,
                 INV_DCV_ADC_TRIG_SOURCE,
                 INV_DCV_ADC_PIN, INV_DCV_ADC_ACQPS_SYS_CLKS);
    //
    //5.DC current sense
    //
    ADC_setupSOC(INV_DCI_ADC_MODULE, INV_DCI_ADC_SOC_NO_1,
                 INV_DCI_ADC_TRIG_SOURCE,
                 INV_DCI_ADC_PIN, INV_DCI_ADC_ACQPS_SYS_CLKS);
    ADC_setupSOC(INV_DCI_ADC_MODULE, INV_DCI_ADC_SOC_NO_2,
                 INV_DCI_ADC_TRIG_SOURCE,
                 INV_DCI_ADC_PIN, INV_DCI_ADC_ACQPS_SYS_CLKS);
}

void setupADCtrigg(void)
{
    EPWM_setADCTriggerSource(INV_ISR_TRIG_PWM_BASE,EPWM_SOC_A, EPWM_SOC_TBCTR_ZERO); // change here if you see see any distortion on the peak of the sine wave = piont no 2/5
    EPWM_setADCTriggerEventPrescale(INV_ISR_TRIG_PWM_BASE,EPWM_SOC_A,1);
    EPWM_enableADCTrigger(INV_ISR_TRIG_PWM_BASE,EPWM_SOC_A);

    EPWM_setCounterCompareValue(INV_ISR_TRIG_PWM_BASE,EPWM_COUNTER_COMPARE_B, 50);  // change here if you see see any distortion on the peak of the sine wave = piont no 3/5
}

void setupProfilingGPIO(void)
{
    GPIO_setDirectionMode(GPIO_PROFILING1,GPIO_DIR_MODE_OUT);
    GPIO_setQualificationMode(GPIO_PROFILING1,GPIO_QUAL_ASYNC);
    GPIO_setPinConfig(GPIO_PROFILING1_PIN_CONFIG);
}

void setupRelayGPIO(void)
{
    GPIO_setDirectionMode(GPIO_RELAY,GPIO_DIR_MODE_OUT);
    GPIO_setQualificationMode(GPIO_RELAY,GPIO_QUAL_ASYNC);
    GPIO_setPinConfig(GPIO_RELAY_PIN_CONFIG);
}

void setupSwitchGPIO(void)
{
    GPIO_setDirectionMode(GPIO_INV_SWITCH, GPIO_DIR_MODE_IN);
    GPIO_setPadConfig(GPIO_INV_SWITCH, GPIO_PIN_TYPE_PULLUP);
    GPIO_setQualificationMode(GPIO_INV_SWITCH, GPIO_QUAL_6SAMPLE);
    GPIO_setQualificationPeriod(GPIO_INV_SWITCH, 510); 
    GPIO_setPinConfig(GPIO_INV_SWITCH_PIN_CONFIG);
}

void setupBoardProtection( float32_t current_limit, float32_t current_max_sense)
{
//Note on F28004x there is an additional MUX on the CMPSS , configured in the analogsysctrl
    ASysCtl_selectCMPHPMux(II_SENSE_CMPSS_ASYSCTRL_CMPHPMUX, II_SENSE_CMPSS_ASYSCTRL_MUX_VALUE);
    ASysCtl_selectCMPLPMux(II_SENSE_CMPSS_ASYSCTRL_CMPLPMUX, II_SENSE_CMPSS_ASYSCTRL_MUX_VALUE);
    setupCMPSS(II_SENSE_CMPSS_BASE, current_limit, current_max_sense);
    // Enable Muxes for ored input of CMPSS1H and 1L,
    XBAR_setEPWMMuxConfig(XBAR_TRIP4,II_SENSE_XBAR_MUX_VAL);
    // Disable all the muxes first
    XBAR_disableEPWMMux(XBAR_TRIP4, 0xFFFF);
    // Enables mux value of IO to be passed to X-BAR trip signal to generate TRIP
    XBAR_enableEPWMMux(XBAR_TRIP4, II_SENSE_XBAR_MUX);
    
    //Trip 4 is the input to the DCAHCOMPSEL
    EPWM_selectDigitalCompareTripInput(INV_PWM1_BASE, EPWM_DC_TRIP_TRIPIN4, EPWM_DC_TYPE_DCAH);
    EPWM_selectDigitalCompareTripInput(INV_PWM2_BASE, EPWM_DC_TRIP_TRIPIN4, EPWM_DC_TYPE_DCAH);

    // Trip when DCAH goes HIGH (which happens when CMPSS detects overcurrent)
    EPWM_setTripZoneDigitalCompareEventCondition(INV_PWM1_BASE,EPWM_TZ_DC_OUTPUT_A1,EPWM_TZ_EVENT_DCXH_HIGH);
    EPWM_setTripZoneDigitalCompareEventCondition(INV_PWM2_BASE, EPWM_TZ_DC_OUTPUT_A1, EPWM_TZ_EVENT_DCXH_HIGH);

    EPWM_setDigitalCompareEventSource(INV_PWM1_BASE, EPWM_DC_MODULE_A, EPWM_DC_EVENT_1, EPWM_DC_EVENT_SOURCE_ORIG_SIGNAL);
    EPWM_setDigitalCompareEventSyncMode(INV_PWM1_BASE, EPWM_DC_MODULE_A ,EPWM_DC_EVENT_1, EPWM_DC_EVENT_INPUT_NOT_SYNCED);
    EPWM_enableTripZoneSignals(INV_PWM1_BASE, EPWM_TZ_SIGNAL_DCAEVT1);

    EPWM_setDigitalCompareEventSource(INV_PWM2_BASE, EPWM_DC_MODULE_A, EPWM_DC_EVENT_1, EPWM_DC_EVENT_SOURCE_ORIG_SIGNAL);
    EPWM_setDigitalCompareEventSyncMode(INV_PWM2_BASE, EPWM_DC_MODULE_A ,EPWM_DC_EVENT_1, EPWM_DC_EVENT_INPUT_NOT_SYNCED);
    EPWM_enableTripZoneSignals(INV_PWM2_BASE, EPWM_TZ_SIGNAL_DCAEVT1);

    // Enable trip code
    //enableTRIP(INV_PWM1_BASE);
    //enableTRIP(INV_PWM2_BASE);
    EPWM_enableTripZoneSignals(INV_PWM1_BASE,EPWM_TZ_SIGNAL_CBC6); // Emulator Stop
    EPWM_enableTripZoneSignals(INV_PWM2_BASE,EPWM_TZ_SIGNAL_CBC6); // Emulator Stop

    //
    // TZA events can force EPWMxA
    // TZB events can force EPWMxB
    //
    EPWM_setTripZoneAction(INV_PWM1_BASE, EPWM_TZ_ACTION_EVENT_TZA,
                           EPWM_TZ_ACTION_LOW);
    EPWM_setTripZoneAction(INV_PWM1_BASE, EPWM_TZ_ACTION_EVENT_TZB,
                           EPWM_TZ_ACTION_LOW);
    EPWM_setTripZoneAction(INV_PWM2_BASE, EPWM_TZ_ACTION_EVENT_TZA,
                           EPWM_TZ_ACTION_LOW);
    EPWM_setTripZoneAction(INV_PWM2_BASE, EPWM_TZ_ACTION_EVENT_TZB,
                           EPWM_TZ_ACTION_LOW);

    // Clear any spurious trip
    EPWM_clearTripZoneFlag(INV_PWM1_BASE,(EPWM_TZ_FLAG_OST |
                                          EPWM_TZ_FLAG_DCAEVT1|
                                          EPWM_TZ_FLAG_DCBEVT1));
    EPWM_clearTripZoneFlag(INV_PWM2_BASE,(EPWM_TZ_FLAG_OST |
                                          EPWM_TZ_FLAG_DCAEVT1|
                                          EPWM_TZ_FLAG_DCBEVT1));

    EPWM_forceTripZoneEvent(INV_PWM1_BASE,EPWM_TZ_FORCE_EVENT_OST);
    EPWM_forceTripZoneEvent(INV_PWM2_BASE,EPWM_TZ_FORCE_EVENT_OST);
}

void setupCMPSS(uint32_t base1, float32_t current_limit, float32_t current_max_sense )
{
    //Enable CMPSS1
    CMPSS_enableModule(base1);

    //Use VDDA as the reference for comparator DACs
    CMPSS_configDAC(base1, CMPSS_DACVAL_SYSCLK | CMPSS_DACREF_VDDA | CMPSS_DACSRC_SHDW);

    //Set DAC to H~75% and L ~25% values
    CMPSS_setDACValueHigh(base1, 2048+(int16_t)((float32_t)current_limit*(float32_t)2048.0/(float32_t)current_max_sense));
    CMPSS_setDACValueLow(base1, 2048-(int16_t)((float32_t)current_limit*(float32_t)2048.0/(float32_t)current_max_sense));

    // Make sure the asynchronous path compare high and low event
    // does not go to the OR gate with latched digital filter output
    // hence no additional parameter CMPSS_OR_ASYNC_OUT_W_FILT  is passed
    // comparator oputput is "not" inverted for high compare event
    CMPSS_configHighComparator(base1, CMPSS_INSRC_DAC );

    // Comparator output is inverted for for low compare event
    CMPSS_configLowComparator(base1, CMPSS_INSRC_DAC | CMPSS_INV_INVERTED);

    CMPSS_configFilterHigh(base1,2,10,7);
    CMPSS_configFilterLow(base1,2,10,7);

    //Reset filter logic & start filtering
    CMPSS_initFilterHigh(base1);
    CMPSS_initFilterLow(base1);

    // Configure CTRIPOUT path
    CMPSS_configOutputsHigh(base1, CMPSS_TRIPOUT_FILTER | CMPSS_TRIP_FILTER);
    CMPSS_configOutputsLow(base1, CMPSS_TRIPOUT_FILTER | CMPSS_TRIP_FILTER);

    //Comparator hysteresis control , set to 2x typical value
    CMPSS_setHysteresis(base1, 2);

    // Clear the latched comparator events
    CMPSS_clearFilterLatchHigh(base1);
    CMPSS_clearFilterLatchLow(base1);
}
//
// End of File
//
