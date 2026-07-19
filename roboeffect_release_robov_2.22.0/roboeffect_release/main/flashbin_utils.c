/**
 **************************************************************************************
 * @file    flashbin_utils.c
 * @brief
 *
 * @author
 * @version V1.0.0
 *
 * &copy; Shanghai Mountain View Silicon Technology Co.,Ltd. All rights reserved.
 **************************************************************************************
 */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <nds32_intrinsic.h>

#include "audio_effect_library.h"
#include "roboeffect_api.h"
#include "communication.h"
#include "user_config.h"

#include "roboeffect_prot.h"
#include "user_effect_flow_demo.h"
#include "roboeffect_adapt.h"

#define PARAM_SUB_TYPE(index) ((0x01 << 8) | (index))
#define PRESET_SUB_TYPE(index) ((0x02 << 8) | (index))

extern uint8_t  tx_buf[];

extern roboeffect_effect_list_info *g_user_effect_list;
extern const roboeffect_effect_steps_table *g_user_effect_steps;
extern const unsigned char *g_user_effect_parameters;

int32_t comm_ret_sample_rate_enum(uint32_t samplerate);
void Communication_Effect_Send(uint8_t *buf, uint32_t len);

extern uint16_t sizeof_effect_property_for_display(void);
extern uint32_t get_user_effects_script_len_demo(void);

bool roboeffect_flashbin_get_bin_header(uint8_t *flashbin_data, uint32_t *data_size);
bool roboeffect_flashbin_check_whole_bin(uint8_t *flashbin_data, uint32_t *data_size);
uint8_t *roboeffect_flashbin_get_flow_by_index(uint8_t *flashbin_data, uint32_t flow_index, uint32_t *data_size);
uint8_t *roboeffect_flashbin_get_flow_by_name(uint8_t *flashbin_data, char *name, uint32_t *data_size);
uint8_t *roboeffect_flashbin_get_sub_type(uint8_t *flashbin_data, uint32_t flow_index, uint32_t sub_type, bool is_raw, uint32_t *data_size);
uint32_t roboeffect_flashbin_estimate_frame_size(const uint8_t *flashbin_flow, uint32_t param_index);
int32_t roboeffect_estimate_memory_size_by_flashbin(const uint8_t *flashbin_flow, uint32_t param_index);
ROBOEFFECT_ERROR_CODE roboeffect_init_by_flashbin(void *context, uint32_t context_size, const uint8_t *flashbin_flow, uint32_t param_index);

extern uint16_t g_flow_index;
extern uint16_t g_param_mode_index;

extern char *graph_name;

typedef struct _comm_status_table
{
	uint8_t old_cmd;
	int32_t total_len;
	int32_t remain_len;
	const uint8_t *data;
	uint8_t package_id;
}comm_status_table;

static comm_status_table g_status_machine = {0xff, 0, 0, 0, 0};

static void init_status_matchin(comm_status_table *machine)
{
	memset(machine, 0x00, sizeof(comm_status_table));
	machine->old_cmd = 0xff;
}

void roboeffect_effect_enquiry_stream(uint8_t *buf, uint32_t tlen)
{
	uint8_t *temp;

  temp = tx_buf;

	if(buf[0] == V3_PACKAGE_TYPE_PARAM)//query params
	{

		temp[0] = 0xA5;
		temp[1] = 0x5A;
		temp[2] = 0x80;
		temp[3] = 10 + 1 + strlen(graph_name);//len including EOM
		temp[4] = 0x00;//package id
		temp[5] = 0xFF;
		temp[6] = 0x00;
		temp[7] = buf[0];//type

		temp[8] = 0x01;//graph count

		*(uint16_t *)&temp[9] = g_user_effect_list->frame_size;
		*(uint16_t *)&temp[11] = comm_ret_sample_rate_enum(g_user_effect_list->sample_rate);
		*(uint8_t *)&temp[13] = strlen(graph_name);
		strcpy(&temp[14], graph_name);

		
		temp[13 + 1 + strlen(graph_name)] = 0x01;//EOM
		temp[14 + 1 + strlen(graph_name)] = 0x16;
		Communication_Effect_Send(temp, temp[3] + 5);
	}
	else if(buf[0] == V3_PACKAGE_TYPE_FLOW_INDEX_QUERY || buf[0] == V3_PACKAGE_TYPE_MODE_INDEX_QUERY)//query/set flow chart index or parameter mode index
	{
		if(tlen == 1)//query
		{
			temp[0] = 0xA5;
			temp[1] = 0x5A;
			temp[2] = 0x80;
			temp[3] = 7;
			temp[4] = 0x00;//package id
			temp[5] = 0xFF;
			temp[6] = 0x00;
			temp[7] = buf[0];//type

			temp[8] = 0x00;
			if(buf[0] == V3_PACKAGE_TYPE_FLOW_INDEX_QUERY)
				temp[9] = g_flow_index;
			else if(buf[0] == V3_PACKAGE_TYPE_MODE_INDEX_QUERY)
				temp[9] = g_param_mode_index;

			temp[10] = 0x01;//EOM
			temp[11] = 0x16;

			Communication_Effect_Send(temp, temp[3] + 5);
		}
		else if(tlen == 2)//set
		{
			if(buf[0] == V3_PACKAGE_TYPE_FLOW_INDEX_QUERY)
				g_flow_index = buf[1];
			else if(buf[0] == V3_PACKAGE_TYPE_MODE_INDEX_QUERY)
				g_param_mode_index = buf[1];
			
			//todo: setup switch flag to run a new flow-chart or a new parameter mode

		}
	}
	else if(buf[0] == V3_PACKAGE_TYPE_FLOW_NAME_QUERY)
	{
		if(roboeffect_flashbin_check_whole_bin(ROBO_FLASHBIN_ADDRESS, NULL))
		{
			uint8_t *data_ptr;
			if((data_ptr = roboeffect_flashbin_get_flow_by_index(ROBO_FLASHBIN_ADDRESS, g_flow_index, NULL)) != NULL)
			{
				temp[0] = 0xA5;
				temp[1] = 0x5A;
				temp[2] = 0x80;
				temp[3] = 5 + 32;
				temp[4] = 0x00;//package id
				temp[5] = 0xFF;
				temp[6] = 0x00;
				temp[7] = buf[0];//type

				memcpy(&temp[8], data_ptr, 32);

				temp[40] = 0x01;//EOM
				temp[41] = 0x16;

				Communication_Effect_Send(temp, temp[3] + 5);
			}
		}
	}
	else if(buf[0] == V3_PACKAGE_TYPE_LIB || buf[0] == V3_PACKAGE_TYPE_STREAM || buf[0] == V3_PACKAGE_TYPE_FLASHBIN_DATA || buf[0] == V3_PACKAGE_TYPE_MODE_ALL_NAME)//enquiry stream
	{
		temp[0] = 0xA5;
		temp[1] = 0x5A;
		temp[2] = 0x80;
		//len later

		if(g_status_machine.old_cmd != buf[0])//if not get EOM, a new cmd is alway the first package
		{
			uint16_t len;

			init_status_matchin(&g_status_machine);
			g_status_machine.old_cmd = buf[0];

			//package type dispatch
			if(buf[0] == V3_PACKAGE_TYPE_LIB)
			{
				g_status_machine.data = effect_property_for_display;
				g_status_machine.total_len = sizeof_effect_property_for_display();
				// printf("first audio effect info\n");
			}
			else if(buf[0] == V3_PACKAGE_TYPE_STREAM)
			{
				g_status_machine.data = user_effects_script_demo;
				g_status_machine.total_len = (uint16_t)get_user_effects_script_len_demo();
				// printf("first script\n");
			}
			else if(buf[0] == V3_PACKAGE_TYPE_FLASHBIN_DATA)//flash bin process
			{
				uint32_t tSize = 0;
				if(buf[1] == 0x00)//whole flash bin data
				{
					if(roboeffect_flashbin_check_whole_bin(ROBO_FLASHBIN_ADDRESS, &tSize))
					{
						g_status_machine.data = ROBO_FLASHBIN_ADDRESS;
						g_status_machine.total_len = tSize;
					}
				}
				else if(buf[1] == 0x01)//flash bin header data
				{
					if(roboeffect_flashbin_get_bin_header(ROBO_FLASHBIN_ADDRESS, &tSize))
					{
						g_status_machine.data = ROBO_FLASHBIN_ADDRESS;
						g_status_machine.total_len = tSize;
					}
				}
				else if(buf[1] == 0x02)//flow chart block data 
				{
					if(roboeffect_flashbin_check_whole_bin(ROBO_FLASHBIN_ADDRESS, &tSize))
					{
						uint8_t *data_ptr;
						if((data_ptr = roboeffect_flashbin_get_flow_by_index(ROBO_FLASHBIN_ADDRESS, buf[2], &tSize)) != NULL)
						{
							g_status_machine.data = data_ptr;
							g_status_machine.total_len = tSize;
						}
					}
				}
				else if(buf[1] == 0x03)//sub-type block data
				{
					uint8_t *data_ptr;
					if((data_ptr = roboeffect_flashbin_get_sub_type(ROBO_FLASHBIN_ADDRESS, buf[2], *((uint32_t*)&buf[3]), FALSE, &tSize)) != NULL)
					{
						g_status_machine.data = data_ptr;
						g_status_machine.total_len = tSize;
					}
				}
			}
			else if(buf[0] == V3_PACKAGE_TYPE_MODE_ALL_NAME)//all mode name under current flow-chart
			{
				uint32_t tSize = 0;
				uint8_t *data_ptr;
				if((data_ptr = roboeffect_flashbin_get_sub_type(ROBO_FLASHBIN_ADDRESS, g_flow_index, 0x07, FALSE, &tSize)) != NULL)
				{
					g_status_machine.data = data_ptr + 4 + 4 + 4;
					g_status_machine.total_len = data_ptr + 4 + 4 + *((uint32_t*)(data_ptr + 4));
				}
			}
			else
			{
				//no such command existed.
				return;
			}

			g_status_machine.remain_len = g_status_machine.total_len;//init remain_len
			if(g_status_machine.remain_len >= STREAM_CLIPS_LEN)
				len = STREAM_CLIPS_LEN;
			else
				len = g_status_machine.remain_len;
			
			temp[3] = len + 7;

			//[package_id, 0xFF, 0x00, type, len_H, len_L, data...data, EOM]
			temp[4] = g_status_machine.package_id;
			temp[5] = 0xFF;
			temp[6] = 0x00;
			temp[7] = buf[0];//message type

			*((uint16_t*)(&temp[8])) = g_status_machine.total_len;

			memcpy(&temp[10], g_status_machine.data, len);

			g_status_machine.remain_len -= len;
			g_status_machine.data += len;

			if(g_status_machine.remain_len > 0)
			{
				temp[10 + len] = 0x00;//not EOM
				g_status_machine.package_id ++;
			}
			else
			{
				temp[10 + len] = 0x01;//EOM
				init_status_matchin(&g_status_machine);//reset for next field
			}
			
			temp[10 + len + 1] = 0x16;

			Communication_Effect_Send(temp, len + 12);
		}
		else
		{
			uint16_t len;
			if(g_status_machine.remain_len >= STREAM_CLIPS_LEN)
				len = STREAM_CLIPS_LEN;
			else
				len = g_status_machine.remain_len;

			temp[3] = len + 2;
			temp[4] = g_status_machine.package_id;
			memcpy(&temp[5], g_status_machine.data, len);

			g_status_machine.remain_len -= len;
			g_status_machine.data += len;

			if(g_status_machine.remain_len > 0)
			{
				temp[5 + len] = 0x00;//not EOM
				g_status_machine.package_id ++;
			}
			else
			{
				temp[5 + len] = 0x01;//EOM
				init_status_matchin(&g_status_machine);//reset for next field

				//switch to next graph
			}
			
			temp[5 + len + 1] = 0x16;

			Communication_Effect_Send(temp, len + 7);
		}
	}
}