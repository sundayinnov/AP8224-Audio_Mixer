/***************************************************
 * @file     user_effect_flow_demo.h                      
 * @brief   auto generated                          
 * @author  ACPWorkbench: 3.10.6                 
 * @version V1.2.0                                  
 * @Created 2026-07-01T16:29:32                                      

 * @copy; Shanghai Mountain View Silicon Technology Co.,Ltd. All rights reserved.
 ***************************************************/


#ifndef __USER_EFFECT_FLOW_DEMO_H__
#define __USER_EFFECT_FLOW_DEMO_H__

#include "stdio.h"
#include "type.h"
#include "roboeffect_api.h"

#define DEMO_ROBOEFFECT_LIB_VER "2.22.0"

typedef enum _DEMO_roboeffect_io_enum
{
    DEMO_SOURCE_I2S0_RX,
    DEMO_SOURCE_AP82_MIC,

    DEMO_SINK_I2S0_TX,
    DEMO_SINK_AP82_DAC0,
} DEMO_roboeffect_io_enum;


typedef enum _DEMO_roboeffect_effect_list_enum{

    DEMO_gain_control0_ADDR = 0x81,
    DEMO_channel_selector0_ADDR,
    DEMO_channel_combiner0_ADDR,
    DEMO_eq8_ADDR,
    DEMO_drc1_ADDR,
    DEMO_gain_control2_ADDR,
    DEMO_channel_selector1_ADDR,
    DEMO_mic_sel_ADDR,
    DEMO_gain_control1_ADDR,
    DEMO_filter_butterworth0_ADDR,
    DEMO_compander0_ADDR,
    DEMO_noise_suppressor_expander1_ADDR,
    DEMO_freq_shifter0_ADDR,
    DEMO_howling_suppressor0_ADDR,
    DEMO_eq0_ADDR,
    DEMO_echo0_ADDR,
    DEMO_drc0_ADDR,
    DEMO_gain_control9_ADDR,
    DEMO_eq6_ADDR,
    DEMO_reverb0_ADDR,
    DEMO_reverb_plate0_ADDR,
    DEMO_COUNT_ADDR,

} DEMO_roboeffect_effect_list_enum;

extern const unsigned char user_effects_script_demo[];

extern roboeffect_effect_list_info user_effect_list_demo;

extern const roboeffect_effect_steps_table user_effect_steps_demo;

extern uint32_t get_user_effects_script_len_demo(void);

extern char *parameter_group_name_demo[1];
extern const unsigned char user_effect_parameters_demo_NewMode[];
extern const unsigned char user_module_parameters_demo_NewMode[];
#endif/*__USER_EFFECT_FLOW_DEMO_H__*/
