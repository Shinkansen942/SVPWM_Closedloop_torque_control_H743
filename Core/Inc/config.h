#ifndef __CONFIG_H__
#define __CONFIG_H__

// Code Config Options
// #define SDDEBUG           //undefine to disable debug
// #define CAL_ZERO_ANGLE  //undefine to disable zero electrical angle calibration
// #define TIMING          //undefine to disable loop timing
#define CAN_OT_FAULT    //undefine to disable CAN OVERTIME Falut
// #define RMSOCP          //undefine to disable RMS overcurrent protection
// #define WAIT_GATE_READY //undefine to not wait for gate ready signal
// #define OVERRIDE_OCP    //define to enable hardware ocp override
// #define CAN_CONFIG      //define to enable use CAN to change variables
// #define SIXSTEP         //define to enable six step comutation
// #define VQ_LEQ_0        //define to use Vq less than 0 (not used)
#define MIDDLE_CLAMP    //define to use middle clamp
#define SVPWM           //define to use SVPWM
#define LINEAR_LIMITED_SVPWM //define to use linear limited SVPWM (corrects duty scaleing)
#define ANGLE_LAG_FIX  //define to enable angle lag fix cause by sampling and controller delay at high speed
#define DECOUPLING    //define to enable decoupling in current controller
#define ANTI_WINDUP     //define to enable anti windup in PID controllers
#define MOT_TEMP_DERATE //define to enable motor temperature derate
#define FIELD_WEAKENING //define to enable field weakening control
// #define FIELD_WEAKENING_ANGLE // define to enable field weakening angle control //not verified yet
// #define MTPA            //define to enable MTPA control
// #define DISABLE_MOT_OT //define to disable motor overtemperature fault
// #define OVERSPEED_PROT  //define to enable overspeed protection
#define FW_STARTUP_ID_FIX   //define to enable fixed d-axis current during field weakening startup
// #define PERMANENT_FLUX      //define to always apply maximum flux weakening current
// #define MAX_600V            //600V sensing, undefine to use 400V sensing
#define TORQUE_CONVERSION_MTPA //define to enable torque to current conversion using iterative MTPA


// Motor number
// #define MOT_FL
// #define MOT_FR //use FR board with MAX_600V
#define MOT_RR 
// #define MOT_RL 
// #define MOT_CAL

//NOTE: Different mianboard may have different INA333 gain, so the ACAPLSB value should be adjusted accordingly.

// Protections
#define SOFTOCP 70
#define LEVEL_1_ACAOCP 85 //Amp
#define LEVEL_2_ACAOCP 120 //Amp
#define MOVRMSOCP (uint32_t)36000000 //should be 10000*OCP^2
#define MOS_OTP 1000        //should be 10 times otp temp in deg C
#define MOT_OTP 900         //should be 10 times otp temp in deg C
#define MOT_UTP 50        //should be 10 times utp temp in deg C
#define ENC_UV 50           //should be 3~5% Encoder adc full range
#define PID_P 1.0f
#define PID_I 0.02f
#define PID_D 0.0f
#define PID_RAMP 100000.0f
#define PID_LIMIT 20.0f
// #define RAMP_TIME 1.0f
#define HW_OC_TIME          2300    //should be in pwm cycles, 2300 is 100ms
#define LEVEL_1_SOFT_OC_TIME        100      //should be in pwm cycles, 100 is 4ms
#define LEVEL_2_SOFT_OC_TIME       24      //should be in pwm cycles, 24 is 1ms
#define ENC_TIME            50      //should be in pwm cycles, 50 is 2ms
#define MAX_FLUX_ID         70.0f   //60A                                                                                                          .0f   //40A
#define MAX_TORQUE_FW_ID    70.0f   //40A
#define MINIMUM_FW_ID       2.0f    //2A

// #define QKP     0.8f   // 2.3f //4.8f //1.4f (new)
// #define DKP     3.0f   // 2.3f //3.84f //0.92f (new)
// #define QKI     200.0f // 724.5f //3.0f //466f (new)
// #define DKI     25.0f // 724.5f //3.0f // 466f (new)
#define FWKP    0.0f //not used
#define FWKI    1000.0f //not used

//SIMULINK tuned PID values
#define QKP              1.24f//1.4f
#define DKP              0.81f//0.92f
#define QKI              402.0f//466.0f 
#define DKI              402.0f//466.0f

//MATLAB tuned PID values
// #define QKP             0.226f
// #define DKP             0.1725f
// #define QKI             72.45f
// #define DKI             72.45f

#define QKD             0.0f
#define DKD             0.0f
// #define QKP             1.5f
// #define DKP             0.9f
// #define QKI             0.625f
// #define DKI             0.625f
// #define QKD             0.0f
// #define DKD             0.0f
#define DCKP            1.0f
#define DCKI            1.0f
#define DERATE_START        9000    //should be in RPM, 1000 is 1000RPM
#define DERATE_END          13000   //should be in RPM, 12000 is 12000RPM
#define RAMP_TIME_DERATE    5       //time from 0 to 100 percent
#define T_DERATE_START      800      //should be 10 times in deg C, 500 is 50 deg C
#define T_DERATE_END        900      //should be 10 times in deg C, 800 is 80 deg C

#define FREQ_23KHZ

#ifdef FREQ_11KHZ
#define FREQ 11000
#define DEF_CCR 10908 // 11000Hz PWM frequency
#define QTF 0.0008f
#define DTF 0.0008f
#define ABCTF 0.00008f
#define RPMTF 0.1f
#define DCTF 0.1f
#endif

#ifdef FREQ_13KHZ
#define FREQ 13000
#define DEF_CCR 9230 // 13000Hz PWM frequency
#define QTF 0.000677f
#define DTF 0.000677f
#define ABCTF 0.0000677f
#define RPMTF 0.846f
#define DCTF 0.846f
#endif

#ifdef FREQ_23KHZ
#define FREQ 23000
#define DEF_CCR 5127 // 23000Hz PWM frequency
#define QTF 0.00003826f
#define DTF 0.00003826f
#define ABCTF 0.00003826f
#define RPMTF 0.04783f
#define DCTF 0.04783f
#define FWTF 0.04783f
#define REPORTDCTF 0.004783f
#endif

#ifdef CAL_ZERO_ANGLE
#define ZERO_ELECTRIC_ANGLE 0.0f //should be in radians
#define MOT_CURR 1.0f
#define FILENAME "MOT_CAL_%04d%02d%02d_%02d%02d%02d_NEW_V2_5.bin"
#define MOT_ID 0
#else
#ifdef MOT_CAL
#define ZERO_ELECTRIC_ANGLE 5.75f //should be in radians
#define MOT_CURR 1.084f
#define FILENAME "MOT_CAL_%04d%02d%02d_%02d%02d%02d_NEW_V2_5.bin"
#endif
#ifdef MOT_FL
#define ZERO_ELECTRIC_ANGLE 1.618f//1.93f //should be in radians
#define MOT_CURR 1.156f
#define FILENAME "MOT_FL_%04d%02d%02d_%02d%02d%02d_NEW_V2_5.bin"
#endif
#ifdef MOT_FR
#define ZERO_ELECTRIC_ANGLE 4.31f // should be in radians
#define MOT_CURR 1.156f
#define FILENAME "MOT_FR_%04d%02d%02d_%02d%02d%02d_NEW_V2_5.bin"
#define MAX_600V //define to use 600V sensing, undefine to use 400V sensing

#endif
#ifdef MOT_RR
#define ZERO_ELECTRIC_ANGLE 3.98f//3.86f //should be in radians
#define MOT_CURR 0.907f
#define FILENAME "MOT_RR_%04d%02d%02d_%02d%02d%02d_NEW_V2_5.bin"
#define MAX_600V //define to use 600V sensing, undefine to use 400V sensing
#endif
#ifdef MOT_RL
#define ZERO_ELECTRIC_ANGLE 3.57f //should be in radians
#define MOT_CURR 0.991f
#define FILENAME "MOT_RL_%04d%02d%02d_%02d%02d%02d_NEW_V2_5.bin"
// #define MAX_600V //define to use 600V sensing, undefine to use 400V sensing
#endif
#endif

#endif