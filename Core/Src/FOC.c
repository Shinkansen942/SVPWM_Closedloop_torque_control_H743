#include "FOC.h"
#include <math.h>
#include "config.h"
#include "motor_control.h"
#include "pid.h"
#include  "lowpass_filter.h"

#define FIELD_WEAKENING_DC_VOLTAGE_LIMIT 0.9f // 90% of DC bus voltage

// every motor constant and derived value should be line to neutral value

extern const float Ld;
extern const float Lq;
extern const float flux_linkage_m;
extern const float torque_constant;
extern const float electrical_constant;
extern const float max_torque;
extern const float Rs;
extern const float max_current;
const int pole_multipler = 4; // for 4 pole motor
const float modulation_ref = 0.9f;

pidc_t pid_controller_fw = {.P = FWKP, .I = FWKI, .D = PID_D, .output_ramp = PID_RAMP, .limit = 1, .error_prev = 0, .output_prev = 0, .integral_prev = 0};
extern lpf_t filter_Idfw;

float torque_to_iq(float last_percent, float Id)
{
    float T_cmd = max_torque * last_percent;
    float T_constant = 1.5f * pole_multipler * (flux_linkage_m + (Ld - Lq) * Id);
    T_constant = _constrain(T_constant, torque_constant * 0.8f, torque_constant * 1.3f); // prevent division by zero
    float Iq = T_cmd / T_constant;
    return Iq;
}

void torque_to_current(float last_percent, float* Id, float* Iq)
{
    const float dL  = Ld - Lq;                       // < 0 for this IPMSM
    const float psi = flux_linkage_m;
    const float k   = 1.5f * pole_multipler;
    float T_cmd = max_torque * last_percent;
    float id = 0.0f;
    float iq = 0.0f;

    // 1) MTPA point for the requested torque (fixed-point iteration, converges in 3-4 steps)
    for (int i = 0; i < 6; i++)
    {
        iq = T_cmd / (k * (psi + dL * id));
        id = (-psi + sqrtf(psi * psi + 4.0f * dL * dL * iq * iq)) / (2.0f * dL);
    }

    // 2) Current limit: MTPA point on the circle |is| = max_current
    if (id * id + iq * iq > max_current * max_current)
    {
        id = (-psi + sqrtf(psi * psi + 8.0f * dL * dL * max_current * max_current)) / (4.0f * dL);
        float iq_max = sqrtf(_constrain(max_current * max_current - id * id, 0.0f, max_current * max_current));
        iq = (T_cmd >= 0.0f) ? iq_max : -iq_max;
    }

    *Id = id;
    *Iq = iq;
}

float current_to_torque(float Iq, float Id)
{
    float T_constant = 1.5f * pole_multipler * (flux_linkage_m + (Ld - Lq) * Id);
    // T_constant = _constrain(T_constant, torque_constant * 0.7f, torque_constant * 1.4f); // prevent division by zero
    float T = Iq * T_constant;
    return T;
}

float field_weaking_control(float rpm, float Iq, float Vd, float Vdc)
{
    float omega_e = fabsf(rpm * pole_multipler * 2.0f * M_PI / 60.0f);
    
    Vdc = Vdc * FIELD_WEAKENING_DC_VOLTAGE_LIMIT / sqrtf(3); // convert DC bus voltage to line-neutral peak voltage and limit to 90%
    
    omega_e = _constrain(omega_e, 1.0f, infinity()); // prevent division by zero
    
    float Vq = sqrtf(_constrain(Vdc * Vdc - Vd * Vd,0,infinity()));
    float Emag = rpm * electrical_constant * sqrtf(2) / sqrtf(3); // convert to phase peak voltage
    float sign = (rpm >= 0.0f) ? 1.0f : -1.0f;
    
    float idfw_numerator = Vq - Rs * fabsf(Iq) * sign - Emag;
    
    float Idfw = 0.0f;
    if ( idfw_numerator < 0.0f)
    {
        Idfw = idfw_numerator / (omega_e * Ld);
        _constrain(Idfw, -MAX_FLUX_ID, -MINIMUM_FW_ID);

    }
    Idfw = LowPassFilter_operator(Idfw,&filter_Idfw);
    Idfw = _constrain(Idfw, -MAX_FLUX_ID, 0.0f);
    return Idfw;
}

float MTPA_control(float Iq)
{
    float L1 = 0.5*(Ld - Lq);
    float Id_optimal = (-flux_linkage_m + sqrtf(flux_linkage_m * flux_linkage_m + 16 * L1 * L1 * Iq * Iq))/(4 * L1);
    Id_optimal = _constrain(Id_optimal,-MAX_FLUX_ID,0.0f);
    return Id_optimal;
}

float field_weaking_angle_control(float *Iq, float *Id, float Vq, float Vd, float Vdc)
{
    Vdc = Vdc * FIELD_WEAKENING_DC_VOLTAGE_LIMIT; // convert DC bus voltage to line-line RMS voltage and limit to 90%
    Vq = Vq * 0.707f;
    Vd = Vd * 0.707f;
    float Vs = sqrtf(Vq * Vq + Vd * Vd);
    float modulation_index = Vs / Vdc;
    float angle_coefficient = 0.0f;
    angle_coefficient = PID_operator(modulation_index - modulation_ref, &pid_controller_fw);
    angle_coefficient = _constrain(angle_coefficient, -0.0f, 1.0f);

    float Is = sqrtf((*Iq) * (*Iq) + (*Id) * (*Id));
    float angle = M_PI - (M_PI - atan2(*Iq, *Id)) * angle_coefficient;
    *Id = Is * cosf(angle);
    *Iq = Is * sinf(angle);
    return angle;
}