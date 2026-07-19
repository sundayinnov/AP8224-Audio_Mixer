/**
 **************************************************************************************
 * @file    roboeffect_demo_main.c
 * @brief
 *
 * @author
 * @version V1.0.0
 *
 * &copy; Shanghai Mountain View Silicon Technology Co.,Ltd. All rights reserved.
 **************************************************************************************
 */

#include <stdint.h>
#include <string.h>
#include <nds32_intrinsic.h>
#include "sys.h"
#include "remap.h"
#include "spi_flash.h"
#include "powercontroller.h"
#include "gpio.h"
#include "uarts.h"
#include "irqn.h"
#include "uarts_interface.h"
#include "timeout.h"
#include "debug.h"
#include "watchdog.h"
#include "clk.h"
#include "audio_adc.h"
#include "dac.h"
#include "adc.h"
#include "i2s.h"
#include "i2s_interface.h"
#include "user_config.h"
#include "adc_interface.h"
#include "dac_interface.h"
#include "sadc_interface.h"
#include "chip_info.h"
#include "delay.h"
#include "audio_effect_library.h"
#include "audio_decoder_api.h"
#include "flash_boot.h"
#include "timer.h"

//?
#include "otg_device_standard_request.h"

#include "roboeffect_prot.h"
#include "roboeffect_api.h"
#include "user_effect_flow_demo.h"
#include "roboeffect_config.h"

#include "heap.h"
#include "adc_key.h"

#include "audio_decoder_api.h"
#include "communication.h"
#include "roboeffect_adapt.h"
#include <stdlib.h>
#ifdef ADC_KEY_SCAN
#include "auto_gen_msg_process.h"
#endif

const uint8_t DmaChannelMap[28] =
{
	255, //PERIPHERAL_ID_SPIS_RX = 0,		//0
	255, //PERIPHERAL_ID_SPIS_TX,			//1
	255, //PERIPHERAL_ID_TIMER3,				//2
	255, //PERIPHERAL_ID_SDIO0_RX,			//3
	255, //PERIPHERAL_ID_SDIO0_TX,			//4
	255, //PERIPHERAL_ID_UART0_RX,			//5
	255, //PERIPHERAL_ID_SDIO1_RX,			//6
	255, //PERIPHERAL_ID_SDIO1_TX,			//7
	255, //PERIPHERAL_ID_SDPIF_RX,			//8 SPDIF_RX /TX???????????????????¨??????
	255, //PERIPHERAL_ID_SDPIF_TX,			//9
	255, //PERIPHERAL_ID_SPIM_RX,			//10
	255, //PERIPHERAL_ID_SPIM_TX,			//11
	255, //PERIPHERAL_ID_UART0_TX,			//12
	255, //PERIPHERAL_ID_UART1_RX,			//13
	8,	 //PERIPHERAL_ID_UART1_TX,			//14
	255, //PERIPHERAL_ID_PSRAM_CONTROL_TX,	//15
	255, //PERIPHERAL_ID_PSRAM_CONTROL_RX,	//16
	255, //PERIPHERAL_ID_TIMER4,				//17
	0,	 //PERIPHERAL_ID_AUDIO_ADC0_RX,		//18
	1,	 //PERIPHERAL_ID_AUDIO_ADC1_RX,		//19
	2,	 //PERIPHERAL_ID_AUDIO_DAC0_TX,		//20
	3,	 //PERIPHERAL_ID_AUDIO_DAC1_TX,		//21
	4,	 //PERIPHERAL_ID_I2S0_TX,				//22
	5,	 //PERIPHERAL_ID_I2S0_RX,				//23
	6,	 //PERIPHERAL_ID_I2S1_TX,		//24
	7,	 //PERIPHERAL_ID_I2S1_RX,		//25//////8
	255, //PERIPHERAL_ID_ADC,     			//26
	255, //PERIPHERAL_ID_SOFTWARE,			//27
};


#define roboeffect_malloc T_PortMalloc
#define roboeffect_free T_PortFree
#define roboeffect_free_space T_PortGetFreeHeapSize
#define roboeffect_mm_init T_HeapInit

#define PLL_FREQ 480000 //480000, 360000
#define FLASH_FREQ 75000000 //75000000, 60000000

//--function declare---------------------------------------------//
const uint8_t dummy_stack_data[1996] __attribute__((section(".dummy_stack, \"aw\", @nobits!")));

#if defined(CFG_APP_USB_AUDIO_MODE_EN)
void OtgMicFifoConfig(uint8_t * Buf, uint16_t Len);
void OtgMicFifoDataSet(uint8_t *Buf, uint16_t Samples);
bool OtgMicOpen(void);
uint16_t OtgMicFifoSpaceLenGet(void);

uint32_t AudioOtgMicBuf[DMA_BUFFER_LEN + DMA_BUFFER_LEN/2] = {0}; //frame size * 1.5 samples
#endif

uint8_t *context_memory = NULL;
// uint8_t context_memory[196*1024];
uint32_t cpu_mips;
extern uint8_t need_update_status;

uint16_t g_flow_index = 0;
uint16_t g_param_mode_index = 0;

uint8_t s_tx_buf[512];
uint8_t s_rx_buf[512];

extern void iic_data_entry(void);
extern void IIC_Communication_Init(void);
extern void uart_data_init(void);
extern void uart_data_entry(void);

uint8_t small_buf[64];
uint8_t dummy_dma_buffer[16];//16
//uint8_t dummy_dma_buffer1[48];
int connect_mode = MODE_HID;

roboeffect_effect_list_info *g_user_effect_list;
const roboeffect_effect_steps_table *g_user_effect_steps;
const unsigned char *g_user_effect_parameters;
const unsigned char *g_user_codec_parameters;
const unsigned char *g_user_flow_script;
const roboeffect_adapt_device_table *g_adapter;

extern const unsigned char user_effect_parameters_demo_NewMode[];
extern const unsigned char user_module_parameters_demo_NewMode[];

bool need_switch_mode = FALSE;
bool robo_init_err = TRUE;

uint8_t mic_vol = 0;

extern volatile uint32_t ota_upgrade_count;

int32_t roboeffect_size = 0, roboeffect_size_max = 0, one_effect_size = 0;

char graph_name[4] = {0};

static char *err_str[] = {
	"ROBOEFFECT_EFFECT_NOT_EXISTED",
	"ROBOEFFECT_EFFECT_PARAMS_NOT_FOUND",
	"ROBOEFFECT_INSUFFICIENT_MEMORY",
	"ROBOEFFECT_EFFECT_INIT_FAILED",
	"ROBOEFFECT_ILLEGAL_OPERATION",
	"ROBOEFFECT_EFFECT_LIB_NOT_MATCH_1",
	"ROBOEFFECT_EFFECT_LIB_NOT_MATCH_2",
	"ROBOEFFECT_ADDRESS_NOT_EXISTED",
	"ROBOEFFECT_PARAMS_ERROR",
	"ROBOEFFECT_FRAME_SIZE_ERROR",
	"ROBOEFFECT_MEMORY_SIZE_QUERY_ERROR",
	"ROBOEFFECT_EFFECT_VER_NOT_MATCH_ERROR",
	"ROBOEFFECT_LIB_VER_NOT_MATCH_ERROR",
	"ROBOEFFECT_3RD_PARTY_LIB_NOT_MATCH_ERROR",
};

void *dac0_dma_ptr = NULL, *dac1_dma_ptr = NULL, *adc0_dma_ptr = NULL, *adc1_dma_ptr = NULL;
void *i2s0_tx_dma_ptr = NULL, *i2s0_rx_dma_ptr = NULL, *i2s1_tx_dma_ptr = NULL, *i2s1_rx_dma_ptr = NULL;
#define MAP_BIT_WIDTH(param) \
    ((param == BITS_16) ? 1 : ((param == BITS_24) ? 2 : -1))

#define GET_SOURCE_BUFFER(context_memory, adapter) \
	roboeffect_get_source_buffer(context_memory, adapter->io_id)

#define GET_SINK_BUFFER(context_memory, adapter) \
	roboeffect_get_sink_buffer(context_memory, adapter->io_id)

#ifdef CFG_LOW_POWER_MODE
void InterruptAudio_CallBack(void)
{
	DMA_InterruptEnable(PERIPHERAL_ID_AUDIO_ADC0_RX, DMA_THRESHOLD_INT, 0);
	DMA_InterruptFlagClear(PERIPHERAL_ID_AUDIO_ADC0_RX, DMA_THRESHOLD_INT);
}
#endif



static void led_init(void)
{
	//LED init
	GPIO_PortAModeSet(GPIOA5, 0);
	GPIO_RegOneBitClear(GPIO_A_IE, GPIO_INDEX5);
	GPIO_RegOneBitSet(GPIO_A_OE, GPIO_INDEX5);
	GPIO_RegOneBitClear(GPIO_A_DS, GPIO_INDEX5);
	GPIO_RegOneBitClear(GPIO_A_OUT, GPIO_INDEX5);

	GPIO_PortAModeSet(GPIOA6, 0);
	GPIO_RegOneBitClear(GPIO_A_IE, GPIO_INDEX6);
	GPIO_RegOneBitSet(GPIO_A_OE, GPIO_INDEX6);
	GPIO_RegOneBitClear(GPIO_A_DS, GPIO_INDEX6);
	GPIO_RegOneBitClear(GPIO_A_OUT, GPIO_INDEX6);
}

static void led_play(void)
{
	//play LED
	if(roboeffect_get_effect_status(context_memory, 0x83))
		GPIO_RegOneBitSet(GPIO_A_OUT, GPIO_INDEX5);
	else
		GPIO_RegOneBitClear(GPIO_A_OUT, GPIO_INDEX5);
}

static char *get_graph_name(const uint8_t *script)
{
	static char graph_name[32] = {0};

	memset(graph_name, 0x00, sizeof(graph_name));
	if(script[3] == 0)//unencrypted
	{
		strncpy(graph_name, (char*)(&script[5]), (script[4]>sizeof(graph_name)-1)?(sizeof(graph_name)-1):(script[4])); 
	}
	else
	{
		strcpy(graph_name, "N/A");
	}

	return graph_name;
}

void demo_patameter_configure(char c)
{
	static bool enable = TRUE;
	static int16_t param0 = 0;
		#if 0
	if(c == 'e')
	{
		enable = !enable;

		roboeffect_enable_effect(context_memory, KARAOKE_reverb_plate0_ADDR, enable);

		need_update_status = 2;//tell acpworkbench to refresh effects data
		printf("%s reverb_plate effect.\n", enable?("enable"):("disable"));

	}
	else if(c == 'p')
	{
		param0 = (param0 == 0)?(0):(5);

		roboeffect_set_effect_parameter(context_memory, 0x82, 0x00, &param0);
		
		need_update_status = 2;//tell acpworkbench to refresh effects data
		printf("reverb_plate effect param0 set: %d.\n", param0);
	}
	else if(c == 'q')
	{
		const int16_t *param_get;
		param_get = roboeffect_get_effect_parameter(context_memory, KARAOKE_reverb_plate0_ADDR, 0x00);
		
		printf("reverb_plate effect param0 get: %d.\n", param_get[0]);
	}

	else if(c == 't')//show how to switch to a brand new parameters
	{
		for(uint32_t i = 0; i < user_effect_list.count; i++)
		{
			uint8_t enable, length;
			int16_t *params_new, *params_old;
			params_new = roboeffect_get_param_by_raw_data(i + 0x81, &enable, &length, user_effect_parameters_ex);
			if(length != roboeffect_get_effect_parameter_count(context_memory, i + 0x81))
			{
				printf("error: param not match.\n");
				return;
			}

			// printf("%02X: %d, %d\n", i + 0x81, enable, length);

			//just change different enable/disable status
			if(roboeffect_get_effect_status(context_memory, i + 0x81) != enable)
			{
				roboeffect_enable_effect(context_memory, i + 0x81, enable);
			}

			//just change different parameters
			params_old = roboeffect_get_effect_parameter(context_memory, i + 0x81, 0xff);
			if(memcmp(params_new, params_old, length*2) != 0)
			{
				roboeffect_set_effect_parameter(context_memory, i + 0x81, 0xff, params_new);
			}
		}
		need_update_status = 1;
	}
	#endif

}

const roboeffect_adapt_device_node *adapt_get_item(const roboeffect_adapt_device_table *table, char *name)
{
	const roboeffect_adapt_device_node *item = table->table;
	for(uint32_t i = 0; i < table->count; i++, item++)
	{
		if(strcmp(name, item->name) == 0)
		{
			return item;
		}
	}

	return NULL;
}

void roboeffect_adapt_process_source(void *context_memory, const roboeffect_adapt_device_table *table, uint32_t frame_size)
{
	const roboeffect_adapt_device_node *adapt = table->table;
	for(uint32_t i = 0; i < table->count; i++, adapt++)
	{
		if(strcmp("SOURCE_AP82_MIC", adapt->name) == 0)
		{
			AudioADC_DataGet(ADC0_MODULE, GET_SOURCE_BUFFER(context_memory, adapt), frame_size * MAP_BIT_WIDTH(adapt->width));
		}
		else if(strcmp("SOURCE_LINEIN2", adapt->name) == 0)
		{
			AudioADC_DataGet(ADC1_MODULE, GET_SOURCE_BUFFER(context_memory, adapt), frame_size * MAP_BIT_WIDTH(adapt->width));
		}
		else if(strcmp("SOURCE_I2S0_RX", adapt->name) == 0)
		{
			AudioI2S_GetData(I2S0_MODULE, GET_SOURCE_BUFFER(context_memory, adapt), frame_size * MAP_BIT_WIDTH(adapt->width));
		}
		else if(strcmp("SOURCE_I2S1_RX", adapt->name) == 0)
		{
			AudioI2S_GetData(I2S1_MODULE, GET_SOURCE_BUFFER(context_memory, adapt), frame_size * MAP_BIT_WIDTH(adapt->width));
		}
		else
		{
			int16_t *buffer = GET_SOURCE_BUFFER(context_memory, adapt);
			if(buffer)
				memset(buffer, 0x00, frame_size * adapt->ch * 2 * MAP_BIT_WIDTH(adapt->width));
		}
	}
}

void roboeffect_adapt_process_sink(void *context_memory, const roboeffect_adapt_device_table *table, uint32_t frame_size)
{
	const roboeffect_adapt_device_node *adapt = table->table;
	for(uint32_t i = 0; i < table->count; i++, adapt++)
	{
		if(strcmp("SINK_AP82_DAC0", adapt->name) == 0)
		{
			AudioDAC_DataSet(DAC0, GET_SINK_BUFFER(context_memory, adapt), frame_size * MAP_BIT_WIDTH(adapt->width));
		}
		else if(strcmp("SINK_AP82_DAC1", adapt->name) == 0)
		{
			AudioDAC_DataSet(DAC1, GET_SINK_BUFFER(context_memory, adapt), frame_size * MAP_BIT_WIDTH(adapt->width));
		}
		else if(strcmp("SINK_I2S0_TX", adapt->name) == 0)
		{
			AudioI2S_DataSet(I2S0_MODULE, GET_SINK_BUFFER(context_memory, adapt), frame_size * MAP_BIT_WIDTH(adapt->width));
		}
		else if(strcmp("SINK_I2S1_TX", adapt->name) == 0)
		{
			AudioI2S_DataSet(I2S1_MODULE, GET_SINK_BUFFER(context_memory, adapt), frame_size * MAP_BIT_WIDTH(adapt->width));
		}
#ifdef CFG_APP_USB_AUDIO_MODE_EN
		else if(strcmp("SINK_USB_OUT", adapt->name) == 0)
		{
				if(OtgMicOpen())
				{
					OtgMicFifoDataSet((uint8_t*)GET_SINK_BUFFER(context_memory, adapt), frame_size * MAP_BIT_WIDTH(adapt->width));
				}
		}
#endif
	}
}

//CC_TODO: hardware_pipe_reset, malloc DMA buffer here
void hardware_pipe_reset(uint32_t SampleRate, uint32_t FrameSize)
{
	const roboeffect_adapt_device_node *device_node;
	I2S_DATA_LENGTH i2s0_data_length, i2s1_data_length;

	if(dac0_dma_ptr != NULL) roboeffect_free(dac0_dma_ptr); dac0_dma_ptr = NULL;
	if(dac1_dma_ptr != NULL) roboeffect_free(dac1_dma_ptr); dac1_dma_ptr = NULL;
	if(adc0_dma_ptr != NULL) roboeffect_free(adc0_dma_ptr); adc0_dma_ptr = NULL;
	if(adc1_dma_ptr != NULL) roboeffect_free(adc1_dma_ptr); adc1_dma_ptr = NULL;

	if(i2s0_tx_dma_ptr != NULL) roboeffect_free(i2s0_tx_dma_ptr); i2s0_tx_dma_ptr = NULL;
	if(i2s0_rx_dma_ptr != NULL) roboeffect_free(i2s0_rx_dma_ptr); i2s0_rx_dma_ptr = NULL;
	if(i2s1_tx_dma_ptr != NULL) roboeffect_free(i2s1_tx_dma_ptr); i2s1_tx_dma_ptr = NULL;
	if(i2s1_rx_dma_ptr != NULL) roboeffect_free(i2s1_rx_dma_ptr); i2s1_rx_dma_ptr = NULL;

	//hardware data reset:
	AudioDAC_Disable(DAC0);
	AudioDAC_Disable(DAC1);
	AudioADC_Disable(ADC0_MODULE);
	AudioADC_Disable(ADC1_MODULE);
	I2S_ModuleDisable(I2S1_MODULE);
	I2S_ModuleDisable(I2S0_MODULE);

	DMA_ChannelDisable(PERIPHERAL_ID_AUDIO_DAC0_TX);
	DMA_ChannelDisable(PERIPHERAL_ID_AUDIO_DAC1_TX);
	DMA_ChannelDisable(PERIPHERAL_ID_AUDIO_ADC0_RX);
	DMA_ChannelDisable(PERIPHERAL_ID_AUDIO_ADC1_RX);
	DMA_ChannelDisable(PERIPHERAL_ID_I2S1_TX);
	DMA_ChannelDisable(PERIPHERAL_ID_I2S1_RX);
	DMA_ChannelDisable(PERIPHERAL_ID_I2S0_RX);
	DMA_ChannelDisable(PERIPHERAL_ID_I2S0_TX);

	//each flow chart has different sample rate and frame size. simply switched like this.

#ifdef EXTERNAL_CLK
	Clock_AudioMclkSel(AUDIO_ADC0, GPIO_IN1);
	Clock_AudioMclkSel(AUDIO_ADC1, GPIO_IN1);
	Clock_AudioMclkSel(AUDIO_DAC0, GPIO_IN1);
	Clock_AudioMclkSel(AUDIO_DAC1, GPIO_IN1);
	Clock_AudioMclkSel(AUDIO_I2S0, GPIO_IN1);
	Clock_AudioMclkSel(AUDIO_I2S1, GPIO_IN1);
#else
	if((SampleRate == 11025) || (SampleRate == 22050) || (SampleRate == 44100))
	{
		Clock_AudioMclkSel(AUDIO_ADC0, PLL_CLOCK1);
		Clock_AudioMclkSel(AUDIO_ADC1, PLL_CLOCK1);
		Clock_AudioMclkSel(AUDIO_DAC0, PLL_CLOCK1);
		Clock_AudioMclkSel(AUDIO_DAC1, PLL_CLOCK1);
		Clock_AudioMclkSel(AUDIO_I2S0, PLL_CLOCK1);
		Clock_AudioMclkSel(AUDIO_I2S1, PLL_CLOCK1);
	}
	else
	{
		Clock_AudioMclkSel(AUDIO_ADC0, PLL_CLOCK2);
		Clock_AudioMclkSel(AUDIO_ADC1, PLL_CLOCK2);
		Clock_AudioMclkSel(AUDIO_DAC0, PLL_CLOCK2);
		Clock_AudioMclkSel(AUDIO_DAC1, PLL_CLOCK2);
		Clock_AudioMclkSel(AUDIO_I2S0, PLL_CLOCK2);
		Clock_AudioMclkSel(AUDIO_I2S1, PLL_CLOCK2);
	}
#endif


	AudioDAC_SampleRateSet(DAC0, SampleRate);
	AudioDAC_SampleRateSet(DAC1, SampleRate);
	AudioADC_SampleRateSet(ADC0_MODULE, SampleRate);
	AudioADC_SampleRateSet(ADC1_MODULE, SampleRate);
	I2S_SampleRateSet(I2S1_MODULE, SampleRate);
	I2S_SampleRateSet(I2S0_MODULE, SampleRate);

	//I2S0,1 master/slave mode switch
	if((device_node = adapt_get_item(g_adapter, "SOURCE_I2S0_RX")) != NULL || (device_node = adapt_get_item(g_adapter, "SINK_I2S0_TX")) != NULL)
	{
		i2s0_data_length = (device_node->width == BITS_16)?(I2S_LENGTH_16BITS):(I2S_LENGTH_24BITS);
#ifdef EXTERNAL_CLK
		I2S_SetSlaveMode(I2S0_MODULE, I2S_FORMAT_I2S, i2s0_data_length);
#else
		I2S_SetSlaveMode(I2S0_MODULE, I2S_FORMAT_I2S, i2s0_data_length);
#endif
	}

	if((device_node = adapt_get_item(g_adapter, "SOURCE_I2S1_RX")) != NULL || (device_node = adapt_get_item(g_adapter, "SINK_I2S1_TX")) != NULL)
	{
		i2s1_data_length = (device_node->width == BITS_16)?(I2S_LENGTH_16BITS):(I2S_LENGTH_24BITS);
#ifdef EXTERNAL_CLK
		I2S_SetSlaveMode(I2S1_MODULE, I2S_FORMAT_I2S, i2s1_data_length);
#else
		I2S_SetSlaveMode(I2S1_MODULE,  I2S_FORMAT_I2S, i2s1_data_length);
#endif
	}

	AudioDAC_FuncReset(DAC0);//DAC bug fixed
	AudioDAC_FuncReset(DAC1);//DAC bug fixed
	// AudioADC_FuncReset(ADC0_MODULE);
	// AudioADC_FuncReset(ADC1_MODULE);
	RST_I2SModule(I2S0_MODULE);
	RST_I2SModule(I2S1_MODULE);

	if(FrameSize)
	{
		//dma is in bytes, dma buffer is 1.5 * FrameSize
		FrameSize = FrameSize*4 + (FrameSize*4)/2;

		if((device_node = adapt_get_item(g_adapter, "SINK_AP82_DAC0")) != NULL)
		{
			dac0_dma_ptr = roboeffect_malloc(FrameSize * MAP_BIT_WIDTH(device_node->width));
			memset(dac0_dma_ptr, 0x00, FrameSize * MAP_BIT_WIDTH(device_node->width));
			DMA_CircularConfig(PERIPHERAL_ID_AUDIO_DAC0_TX, FrameSize/2, dac0_dma_ptr, FrameSize * MAP_BIT_WIDTH(device_node->width));
			// DBG("SINK_AP82_DAC0 opened: %d\n", dac0_dma_ptr);
		}

		if((device_node = adapt_get_item(g_adapter, "SINK_AP82_DAC1")) != NULL)
		{
			dac1_dma_ptr = roboeffect_malloc(FrameSize * MAP_BIT_WIDTH(device_node->width));
			memset(dac1_dma_ptr, 0x00, FrameSize * MAP_BIT_WIDTH(device_node->width));
			DMA_CircularConfig(PERIPHERAL_ID_AUDIO_DAC1_TX, FrameSize/2, dac1_dma_ptr, FrameSize * MAP_BIT_WIDTH(device_node->width));
			// DBG("SINK_AP82_DAC1 opened: %d\n", dac1_dma_ptr);
		}

		if((device_node = adapt_get_item(g_adapter, "SOURCE_AP82_MIC")) != NULL)
		{
			adc0_dma_ptr = roboeffect_malloc(FrameSize * MAP_BIT_WIDTH(device_node->width));
			memset(adc0_dma_ptr, 0x00, FrameSize * MAP_BIT_WIDTH(device_node->width));
			DMA_CircularConfig(PERIPHERAL_ID_AUDIO_ADC0_RX, FrameSize/2, adc0_dma_ptr, FrameSize * MAP_BIT_WIDTH(device_node->width));
			// DBG("SOURCE_AP82_MIC opened: %d\n", adc0_dma_ptr);
		}

		if((device_node = adapt_get_item(g_adapter, "SOURCE_LINEIN2")) != NULL)
		{
			adc1_dma_ptr = roboeffect_malloc(FrameSize * MAP_BIT_WIDTH(device_node->width));
			memset(adc1_dma_ptr, 0x00, FrameSize * MAP_BIT_WIDTH(device_node->width));
			DMA_CircularConfig(PERIPHERAL_ID_AUDIO_ADC1_RX, FrameSize/2, adc1_dma_ptr, FrameSize * MAP_BIT_WIDTH(device_node->width));
			// DBG("SOURCE_LINEIN2 opened: %d\n", adc1_dma_ptr);
		}

		if((device_node = adapt_get_item(g_adapter, "SINK_I2S1_TX")) != NULL)
		{
			i2s1_tx_dma_ptr = roboeffect_malloc(FrameSize * MAP_BIT_WIDTH(device_node->width));
			memset(i2s1_tx_dma_ptr, 0x00, FrameSize * MAP_BIT_WIDTH(device_node->width));
			DMA_CircularConfig(PERIPHERAL_ID_I2S1_TX, FrameSize/2, i2s1_tx_dma_ptr, FrameSize * MAP_BIT_WIDTH(device_node->width));
			// DBG("SINK_I2S1_TX opened: %d\n", i2s1_tx_dma_ptr);
		}

		if((device_node = adapt_get_item(g_adapter, "SOURCE_I2S1_RX")) != NULL)
		{
			i2s1_rx_dma_ptr = roboeffect_malloc(FrameSize * MAP_BIT_WIDTH(device_node->width));
			memset(i2s1_rx_dma_ptr, 0x00, FrameSize * MAP_BIT_WIDTH(device_node->width));
			DMA_CircularConfig(PERIPHERAL_ID_I2S1_RX, FrameSize/2, i2s1_rx_dma_ptr, FrameSize * MAP_BIT_WIDTH(device_node->width));
			// DBG("SOURCE_I2S1_RX opened: %d\n", i2s1_rx_dma_ptr);
		}

		if((device_node = adapt_get_item(g_adapter, "SINK_I2S0_TX")) != NULL)
		{
			i2s0_tx_dma_ptr = roboeffect_malloc(FrameSize * MAP_BIT_WIDTH(device_node->width));
			memset(i2s0_tx_dma_ptr, 0x00, FrameSize * MAP_BIT_WIDTH(device_node->width));
			DMA_CircularConfig(PERIPHERAL_ID_I2S0_TX, FrameSize/2, i2s0_tx_dma_ptr, FrameSize * MAP_BIT_WIDTH(device_node->width));
			// DBG("SINK_I2S1_TX opened: %d\n", i2s1_tx_dma_ptr);
		}

		if((device_node = adapt_get_item(g_adapter, "SOURCE_I2S0_RX")) != NULL)
		{
			i2s0_rx_dma_ptr = roboeffect_malloc(FrameSize * MAP_BIT_WIDTH(device_node->width));
			memset(i2s0_rx_dma_ptr, 0x00, FrameSize * MAP_BIT_WIDTH(device_node->width));
			DMA_CircularConfig(PERIPHERAL_ID_I2S0_RX, FrameSize/2, i2s0_rx_dma_ptr, FrameSize * MAP_BIT_WIDTH(device_node->width));
			// DBG("SOURCE_I2S1_RX opened: %d\n", i2s1_rx_dma_ptr);
		}

		// DMA_CircularConfig(PERIPHERAL_ID_I2S0_RX, FrameSize/2, AudioI2S2Buf, FrameSize * 2);
	}
	else
	{
		DMA_CircularFIFOClear(PERIPHERAL_ID_AUDIO_DAC0_TX);
		DMA_CircularFIFOClear(PERIPHERAL_ID_AUDIO_DAC1_TX);
		DMA_CircularFIFOClear(PERIPHERAL_ID_AUDIO_ADC0_RX);
		DMA_CircularFIFOClear(PERIPHERAL_ID_AUDIO_ADC1_RX);
		DMA_CircularFIFOClear(PERIPHERAL_ID_I2S1_TX);
		DMA_CircularFIFOClear(PERIPHERAL_ID_I2S1_RX);
		DMA_CircularFIFOClear(PERIPHERAL_ID_I2S0_TX);
		DMA_CircularFIFOClear(PERIPHERAL_ID_I2S0_RX);
	}

	DMA_InterruptFlagClear(PERIPHERAL_ID_I2S1_RX, DMA_ERROR_INT);
	DMA_InterruptFlagClear(PERIPHERAL_ID_I2S0_RX, DMA_ERROR_INT);

	if(adapt_get_item(g_adapter, "SINK_AP82_DAC0"))
	{
		DMA_ChannelEnable(PERIPHERAL_ID_AUDIO_DAC0_TX);
		AudioDAC_Enable(DAC0);
	}

	if(adapt_get_item(g_adapter, "SINK_AP82_DAC1"))
	{
		DMA_ChannelEnable(PERIPHERAL_ID_AUDIO_DAC1_TX);
		AudioDAC_Enable(DAC1);
	}

	if(adapt_get_item(g_adapter, "SOURCE_AP82_MIC"))
	{
		DMA_ChannelEnable(PERIPHERAL_ID_AUDIO_ADC0_RX);
		AudioADC_Enable(ADC0_MODULE);
		AudioADC_LREnable(ADC0_MODULE, TRUE, TRUE);
	}

	if(adapt_get_item(g_adapter, "SOURCE_LINEIN2")) 
	{
		DMA_ChannelEnable(PERIPHERAL_ID_AUDIO_ADC1_RX);
		AudioADC_Enable(ADC1_MODULE);
		AudioADC_LREnable(ADC1_MODULE, TRUE, TRUE);
	}
	if(adapt_get_item(g_adapter, "SINK_I2S1_TX"))
	{
		DMA_ChannelEnable(PERIPHERAL_ID_I2S1_TX);
		I2S_ModuleEnable(I2S1_MODULE);
	} 
	
	if(adapt_get_item(g_adapter, "SOURCE_I2S1_RX"))
	{
		DMA_ChannelEnable(PERIPHERAL_ID_I2S1_RX);
		I2S_ModuleEnable(I2S1_MODULE);
	}

	if(adapt_get_item(g_adapter, "SINK_I2S0_TX"))
	{
		DMA_ChannelEnable(PERIPHERAL_ID_I2S0_TX);
		I2S_ModuleEnable(I2S0_MODULE);
	} 
	
	if(adapt_get_item(g_adapter, "SOURCE_I2S0_RX"))
	{
		DMA_ChannelEnable(PERIPHERAL_ID_I2S0_RX);
		I2S_ModuleEnable(I2S0_MODULE);
	}

	// DMA_ChannelEnable(PERIPHERAL_ID_I2S0_RX);
	// I2S_ModuleEnable(I2S0_MODULE);

}

static int32_t pll_adjust_step_new = 0;
//static bool SpdifLockFlag = FALSE;

void PLL_Adjust_Init(void)
{
	Clock_AudioPllClockAdjust(PLL_CLK_1, 0, 0);
	Clock_AudioPllClockAdjust(PLL_CLK_2, 0, 0);
}
int is_audio_i2s0_tx_on(void)
{
	return 0;
}
int is_audio_i2s0_rx_on(void)
{
	return 1;
}
//i2s slave samplereate clock adjust
void PLL_Adjust_Loop(void)
{
	Timer_InterruptFlagClear(TIMER4, UPDATE_INTERRUPT_SRC);

	if (is_audio_i2s0_tx_on())
	{
		if (DMA_CircularDataLenGet(PERIPHERAL_ID_I2S0_TX) < 256 * 2 + 256)
		{
			if (pll_adjust_step_new < 0)
			{
				pll_adjust_step_new = 0;
			}
			else
			{
				pll_adjust_step_new += 1;
				if(pll_adjust_step_new > 255) pll_adjust_step_new = 255;
			}
		}
		else
		{
			if (pll_adjust_step_new > 0)
			{
				pll_adjust_step_new = 0;
			}
			else
			{
				pll_adjust_step_new -= 1;
				if(pll_adjust_step_new < -255) pll_adjust_step_new = -255;
			}
		}

		//if(pll_adjust_step_new != pll_adjust_step_old)
		{
			//DBG("%d ", pll_adjust_step_new);
			Clock_AudioPllClockAdjust(PLL_CLK_1, (pll_adjust_step_new >= 0) ? (1) : (0), abs(pll_adjust_step_new));
			Clock_AudioPllClockAdjust(PLL_CLK_2, (pll_adjust_step_new >= 0) ? (1) : (0), abs(pll_adjust_step_new));
		}
	}
	else if (is_audio_i2s0_rx_on())
	{
		if (DMA_CircularDataLenGet(PERIPHERAL_ID_I2S0_RX) > 256 * 2 + 256)
		{
			if (pll_adjust_step_new < 0)
				pll_adjust_step_new = 0;
			else
			{
				pll_adjust_step_new += 1;
				if(pll_adjust_step_new > 255) pll_adjust_step_new = 255;
			}
		}
		else
		{
			if (pll_adjust_step_new > 0)
				pll_adjust_step_new = 0;
			else
			{
				pll_adjust_step_new -= 1;
				if(pll_adjust_step_new < -255) pll_adjust_step_new = -255;
			}
		}

		//if(pll_adjust_step_new != pll_adjust_step_old)
		{
			//DBG("%d ", pll_adjust_step_new);
			Clock_AudioPllClockAdjust(PLL_CLK_1, (pll_adjust_step_new >= 0) ? (1) : (0), abs(pll_adjust_step_new));
			Clock_AudioPllClockAdjust(PLL_CLK_2, (pll_adjust_step_new >= 0) ? (1) : (0), abs(pll_adjust_step_new));
		}
	}
}

static bool has_enough_data(const roboeffect_adapt_device_table *table, uint32_t frame_size)
{
	const roboeffect_adapt_device_node *device_node;

	if((device_node = adapt_get_item(g_adapter, "SOURCE_AP82_MIC")) != NULL)
	{
		if(AudioADC_DataLenGet(ADC0_MODULE) >= frame_size * MAP_BIT_WIDTH(device_node->width))
			return TRUE;
		else
			return FALSE;
	}

	if((device_node = adapt_get_item(g_adapter, "SOURCE_LINEIN2")) != NULL)
	{
		if(AudioADC_DataLenGet(ADC1_MODULE) >= frame_size * MAP_BIT_WIDTH(device_node->width))
			return TRUE;
		else
			return FALSE;
	}

	if((device_node = adapt_get_item(g_adapter, "SOURCE_I2S1_RX")) != NULL)
	{
		if(AudioI2S_GetDataLen(I2S1_MODULE) >= frame_size * MAP_BIT_WIDTH(device_node->width))
			return TRUE;
		else
			return FALSE;
	}

	if((device_node = adapt_get_item(g_adapter, "SOURCE_I2S0_RX")) != NULL)
	{
		if(AudioI2S_GetDataLen(I2S0_MODULE) >= frame_size * MAP_BIT_WIDTH(device_node->width))
			return TRUE;
		else
			return FALSE;
	}

	return FALSE;

}

void agc_config(void)
{
	/*ASDM0*/
	AudioADC_AGCMaxLevel(ADC0_MODULE, AGC_MAXLEVEL);
	AudioADC_AGCTargetLevel(ADC0_MODULE, AGC_TARGETLEVEL);
	AudioADC_AGCMaxGain(ADC0_MODULE, AGC_MAX_GAIN);
	AudioADC_AGCMinGain(ADC0_MODULE, AGC_MIN_GAIN);
	AudioADC_AGCGainOffset(ADC0_MODULE, AGC_GAIN_OFFSET);
	AudioADC_AGCFrameTime(ADC0_MODULE, AGC_FRAME_TIME);
	AudioADC_AGCHoldTime(ADC0_MODULE, AGC_HOLD_TIME);
	AudioADC_AGCAttackStepTime(ADC0_MODULE, AGC_ATTACK_STEPTIME);
	AudioADC_AGCDecayStepTime(ADC0_MODULE, AGC_DECAY_STEPTIME);
	
	AudioADC_AGCNoiseGateEnable(ADC1_MODULE, AGC_NS_GATE_ENABLE);
	AudioADC_AGCNoiseThreshold(ADC1_MODULE, AGC_NS_THRESHOLD);
	AudioADC_AGCNoiseMode(ADC1_MODULE, AGC_NS_MODE);
	AudioADC_AGCNoiseHoldTime(ADC1_MODULE, AGC_NS_HOLD_TIME);
}

void ADCKeyScanProcess_0(void)
{
    AdcKeyMsg KeyMsg;

    KeyMsg = AdcKeyScan();

    if(KeyMsg.index != ADC_KEY_UNKNOW && KeyMsg.type != KEY_UNKOWN_TYPE)
    {
		//printf("Key: %d, %d\n", KeyMsg.index, KeyMsg.type);
        if(KeyMsg.type == KEY_PRESSED || KeyMsg.type == KEY_LONG_PRESS_HOLD)
        {
			
            switch(KeyMsg.index)
            {
            case ADC_KEY_1:
				need_switch_mode = TRUE;
                break;

            case ADC_KEY_2:
                break;

            case ADC_KEY_3:
				if(roboeffect_get_effect_status(context_memory, 0x83))
				{
					roboeffect_enable_effect(context_memory, 0x83, 0);
				}
				else
				{
					roboeffect_enable_effect(context_memory, 0x83, 1);
				}
				need_update_status = 1;//tell acpworkbench to refresh effects data
                break;

            case ADC_KEY_4:
				hardware_pipe_reset(g_user_effect_list->sample_rate, 0);
                break;
				
            case ADC_KEY_5:
				if(mic_vol > 0) mic_vol --;
				AudioADC_PGAGainSet(ADC0_MODULE, CHANNEL_RIGHT, RIGHT_CHANNEL, mic_vol, 4);//30, 12, 44=0dB
				AudioADC_PGAGainSet(ADC0_MODULE, CHANNEL_LEFT, LEFT_CHANNEL, mic_vol, 4);//30, 12, 44=0dB
				printf("vol=%d\n", mic_vol);
                break;

            case ADC_KEY_6:
                if(mic_vol < 63) mic_vol ++;
				AudioADC_PGAGainSet(ADC0_MODULE, CHANNEL_RIGHT, RIGHT_CHANNEL, mic_vol, 4);//30, 12, 44=0dB
				AudioADC_PGAGainSet(ADC0_MODULE, CHANNEL_LEFT, LEFT_CHANNEL, mic_vol, 4);//30, 12, 44=0dB
				printf("vol=%d\n", mic_vol);
                break;

            default:
                break;
            }
        }
    }
}

#ifdef ADC_KEY_SCAN
void ADCKeyScanProcess(void)
{
    AdcKeyMsg KeyMsg;

    KeyMsg = AdcKeyScan();

    if(KeyMsg.index != ADC_KEY_UNKNOW && KeyMsg.type != KEY_UNKOWN_TYPE)
    {
		//printf("Key: %d, %d\n", KeyMsg.index, KeyMsg.type);
        if(KeyMsg.type == KEY_PRESSED || KeyMsg.type == KEY_LONG_PRESS_HOLD)
        {
					need_update_status = msg_process_demo(KeyMsg.index);
				}

    }
}
#endif

extern const unsigned char audio_mp3_data0[29376];
extern const unsigned char audio_mp3_data1[31488];
static void play_audio_data(uint8_t *data, uint32_t length)
{
	uint32_t size;
	MemHandle mmHandle;
	uint8_t *decoder_buf = NULL;
	AudioDecoderContext *decoder_ctn;

	mv_mopen(&mmHandle, (uint8_t*)data, length, NULL);
	mmHandle.mem_len = length;

	decoder_buf = roboeffect_malloc(audio_decoder_get_memory_size(MP3_DECODER));

	if(decoder_buf && RT_SUCCESS == audio_decoder_initialize(decoder_buf, &mmHandle, IO_TYPE_MEMORY, MP3_DECODER))
	{
		uint32_t play_samples = 0;
		
		uint32_t play_sec, last_play_sec = 0, mute_count = 4;
		decoder_ctn = (AudioDecoderContext *)decoder_buf;

		DBG("[SONG_INFO]: ChannelCnt : %6d\n",		  (unsigned int)decoder_ctn->song_info.num_channels);
		DBG("[SONG_INFO]: SampleRate : %6d Hz\n",	  (unsigned int)decoder_ctn->song_info.sampling_rate);
		DBG("[SONG_INFO]: BitRate	 : %6d Kbps\n",   (unsigned int)decoder_ctn->song_info.bitrate / 1000);
		DBG("[SONG_INFO]: DecoderSize: %6d Bytes \n", (unsigned int)decoder_ctn->decoder_size);
		DBG("[SONG_INFO]: Duration	 : %02u:%02u:%02u\n",	  (unsigned int)(decoder_ctn->song_info.duration / 1000) / 3600, (unsigned int)((decoder_ctn->song_info.duration / 1000) % 3600) / 60, (unsigned int)((decoder_ctn->song_info.duration / 1000) % 3600) % 60);
		DBG("[SONG_INFO]: IsVBR 	 : %s\n",		  decoder_ctn->song_info.vbr_flag ? "   YES" : "    NO");

		DBG("[SONG_INFO]: CHARSET	 : %6d\n", (int)decoder_ctn->song_info.char_set);
		DBG("[SONG_INFO]: TITLE 	 : %s\n", decoder_ctn->song_info.title);
		DBG("[SONG_INFO]: ARTIST	 : %s\n", decoder_ctn->song_info.artist);
		DBG("[SONG_INFO]: ALBUM 	 : %s\n", decoder_ctn->song_info.album);
		DBG("[SONG_INFO]: COMMT 	 : %s\n", decoder_ctn->song_info.comment);
		DBG("[SONG_INFO]: GENRE 	 : %s\n", decoder_ctn->song_info.genre_str);
		DBG("[SONG_INFO]: YEAR		 : %s\n", decoder_ctn->song_info.year);
		DBG("[SONG_INFO]: TRACK 	 : %6d\n", decoder_ctn->song_info.track);
		DBG("\n");

		AudioDAC_SoftMute(DAC0, TRUE, TRUE);
		hardware_pipe_reset(decoder_ctn->song_info.sampling_rate, 512);

		while(RT_YES == audio_decoder_can_continue(decoder_ctn))
		{
			if(RT_SUCCESS == audio_decoder_decode(decoder_ctn))
			{
				while(AudioDAC0DataSpaceLenGet() < decoder_ctn->song_info.pcm_data_length);

				//suppose that decoder_ctn->song_info.pcm_addr is stereo buffer
				if(decoder_ctn->song_info.num_channels == 1)
				{
					upmix_1to2_apply((int16_t*)decoder_ctn->song_info.pcm_addr, (int16_t*)decoder_ctn->song_info.pcm_addr, decoder_ctn->song_info.pcm_data_length);
				}
				// DBG("%d\n", decoder_ctn->song_info.pcm_data_length);
				AudioDAC0DataSet(decoder_ctn->song_info.pcm_addr, decoder_ctn->song_info.pcm_data_length);

				play_samples += decoder_ctn->song_info.pcm_data_length;
				play_sec = play_samples / decoder_ctn->song_info.sampling_rate;
				if((play_sec % 3600) % 60 != last_play_sec)
				{
					DBG("play time: %02u:%02u:%02u\n", (unsigned int)play_sec / 3600, (unsigned int)(play_sec % 3600) / 60, (unsigned int)(play_sec % 3600) % 60);
					last_play_sec = (play_sec % 3600) % 60;
				}

				if(mute_count > 0 && --mute_count == 0)
				{
					AudioDAC_DigitalMute(DAC0, FALSE, FALSE);
				}
			}
			else
			{
				DBG("\n[INFO]: ERROR%d\n", (int)decoder_ctn->error_code);
				break;
			}
		}
	}
	else
	{
		DBG("decoder error.\n");
	}

	roboeffect_free(decoder_buf);
}

void determind_comm_mode(void)
{
	//2'b10: no pull-up, no pull-down
	// call these much early to get enough time to be pu
	// GPIO_RegOneBitSet(GPIO_B_PU, GPIO_INDEX1);
	// GPIO_RegOneBitClear(GPIO_B_PD, GPIO_INDEX1);
	// GPIO_RegOneBitSet(GPIO_B_DS, GPIO_INDEX1);

	// GPIO_RegOneBitSet(GPIO_B_PU, GPIO_INDEX8);
	// GPIO_RegOneBitClear(GPIO_B_PD, GPIO_INDEX8);
	// GPIO_RegOneBitSet(GPIO_B_DS, GPIO_INDEX8);

	//decided use iic or use usb-hid
	GPIO_PortBModeSet(GPIO_INDEX1, 0);
	GPIO_PortBModeSet(GPIO_INDEX8, 0);

	GPIO_RegOneBitSet(GPIO_B_IE, GPIO_INDEX1);
	GPIO_RegOneBitClear(GPIO_B_OE, GPIO_INDEX1);
	GPIO_RegOneBitClear(GPIO_B_ANA_EN, GPIO_INDEX1);
	GPIO_RegOneBitSet(GPIO_B_IE, GPIO_INDEX8);
	GPIO_RegOneBitClear(GPIO_B_OE, GPIO_INDEX8);
	GPIO_RegOneBitClear(GPIO_B_ANA_EN, GPIO_INDEX8);
	DelayMs(1); //pull up need time to setup

	DBG("mode0 = %d, mode1 = %d.\n", GPIO_RegOneBitGet(GPIO_B_IN, GPIO_INDEX1), GPIO_RegOneBitGet(GPIO_B_IN, GPIO_INDEX8));

	NVIC_SetPriority(Usb_IRQn, 0);
	NVIC_SetPriority(I2C_InIRQn, 0);
	NVIC_SetPriority(UART0_IRQn, 0);
	NVIC_SetPriority(Timer2_IRQn, 1);
	//NVIC_SetPriority(Timer3_IRQn, 1);
	//NVIC_SetPriority(Timer4_IRQn, 1);

	if (!(GPIO_RegOneBitGet(GPIO_B_IN, GPIO_INDEX8) & 0x01))
	{
		connect_mode = MODE_HID;
		
	}
	else if ((GPIO_RegOneBitGet(GPIO_B_IN, GPIO_INDEX1) & 0x01))
	{
		connect_mode = MODE_UART;
	}
	else if (!(GPIO_RegOneBitGet(GPIO_B_IN, GPIO_INDEX1) & 0x01))
	{
		// IIC_Communication_Init();
		connect_mode = MODE_I2C;
	}
	else
	{
		connect_mode = MODE_NONE;
		DBG("no connect seleceted\n");
	}

	GPIO_RegOneBitClear(GPIO_B_IE, GPIO_INDEX8);
	GPIO_RegOneBitClear(GPIO_B_OE, GPIO_INDEX8);
	GPIO_RegOneBitClear(GPIO_B_PU, GPIO_INDEX8);
	GPIO_RegOneBitClear(GPIO_B_PD, GPIO_INDEX8);
	// GPIO_RegOneBitClear(GPIO_B_DS, GPIO_INDEX8);

	GPIO_RegOneBitClear(GPIO_B_IE, GPIO_INDEX1);
	GPIO_RegOneBitClear(GPIO_B_OE, GPIO_INDEX1);
	GPIO_RegOneBitClear(GPIO_B_PU, GPIO_INDEX1);
	GPIO_RegOneBitClear(GPIO_B_PD, GPIO_INDEX1);
	// GPIO_RegOneBitClear(GPIO_B_DS, GPIO_INDEX1);

	GPIO_PortBModeSet(GPIO_INDEX1, 4);
}

//=============encodekey==============================
static uint8_t ClockWiseCnt_B0B1;
static uint8_t CounterClockWiseCnt_B0B1;

static uint8_t ClockWiseCnt_B2B3;
static uint8_t CounterClockWiseCnt_B2B3;

static unsigned int gpioPinIndex[2] = {0, 0};

//static bool last_A_B0 = 0;   // 记录 B0 上一次电平（用于检测边沿）
//static bool last_A_B2 = 0;   // 记录 B2 上一次电平

// =================================

__attribute__((section(".driver.isr"), weak)) void GpioInterrupt(void)
{
    gpioPinIndex[1] = GPIO_INTFlagGet(GPIO_B_INT);
    if (gpioPinIndex[1])
    {
    	// 4倍频解码查表：+1 = 正转， -1 = 反转， 0 = 无效（抖动）
    	// 如果实际旋转方向与预期相反，请将下面表中的所有 1 和 -1 对调
//    	static const int8_t enc_table[16] = {
//    	    0,   1, -1,  0,  // 0->0, 0->1(CW), 0->2(CCW), 0->3(无效)
//    	   -1,   0,  0,  1,  // 1->0(CCW), 1->1, 1->2(无效), 1->3(CW)
//    	    1,   0,  0, -1,  // 2->0(CW), 2->1(无效), 2->2, 2->3(CCW)
//    	    0,   1, -1,  0   // 3->0(无效), 3->1(CW), 3->2(CCW), 3->3
//    	};

//    	static const int8_t enc_table[16] = {
//    	    0,  -1,  1,  0,  // 0->0, 0->1(CCW), 0->2(CW), 0->3(无效)
//    	    1,   0,  0, -1,  // 1->0(CW), 1->1, 1->2(无效), 1->3(CCW)
//    	   -1,   0,  0,  1,  // 2->0(CCW), 2->1(无效), 2->2, 2->3(CW)
//    	    0,   1, -1,  0   // 3->0(无效), 3->1(CW), 3->2(CCW), 3->3
//    	};
    	// ---------- 处理 B0 (A相) 和 B1 (B相) ----------
//    	        if (gpioPinIndex[1] == GPIOB0)   // 只由 A相 边沿触发中断
//    	        {
//    	            bool cur_A = GPIO_RegOneBitGet(GPIO_B_IN, GPIO_INDEX0); // A相
//    	            bool cur_B = GPIO_RegOneBitGet(GPIO_B_IN, GPIO_INDEX1); // B相

    	            // 检测 A 相是否发生了边沿变化（上升沿或下降沿）
//    	            if (cur_A != last_A_B0)
//    	            {
//    	                if (cur_A == 1 && last_A_B0 == 0)   // 上升沿 (0->1)
//    	                {
//    	                    if (cur_B == 0) {
//    	                        ClockWiseCnt_B0B1++;        // 正转
//    	                    } else {
//    	                        CounterClockWiseCnt_B0B1++; // 反转
//    	                    }
//    	                }
//    	                else if (cur_A == 0 && last_A_B0 == 1)   // 下降沿 (1->0)
//    	                {
//    	                    if (cur_B == 1) {
//    	                        ClockWiseCnt_B0B1++;        // 正转（下降沿时判定相反）
//    	                    } else {
//    	                        CounterClockWiseCnt_B0B1++; // 反转
//    	                    }
//    	                }
//    	                last_A_B0 = cur_A;   // 更新 A 相电平，供下次比较
//    	            }
//    	        }
//
//    	        // ---------- 处理 B2 (A相) 和 B3 (B相) ----------
//    	        if (gpioPinIndex[1] == GPIOB2)   // 只由 A相 边沿触发中断
//    	        {
//    	            bool cur_A = GPIO_RegOneBitGet(GPIO_B_IN, GPIO_INDEX2); // A相
//    	            bool cur_B = GPIO_RegOneBitGet(GPIO_B_IN, GPIO_INDEX3); // B相
//
//    	            if (cur_A != last_A_B2)
//    	            {
//    	                if (cur_A == 1 && last_A_B2 == 0)   // 上升沿
//    	                {
//    	                    if (cur_B == 0) {
//    	                        ClockWiseCnt_B2B3++;
//    	                    } else {
//    	                        CounterClockWiseCnt_B2B3++;
//    	                    }
//    	                }
//    	                else if (cur_A == 0 && last_A_B2 == 1)   // 下降沿
//    	                {
//    	                    if (cur_B == 1) {
//    	                        ClockWiseCnt_B2B3++;
//    	                    } else {
//    	                        CounterClockWiseCnt_B2B3++;
//    	                    }
//    	                }
//    	                last_A_B2 = cur_A;
//    	            }
//    	        }
        // 处理 B0 和 B1
        if (gpioPinIndex[1] == GPIOB0)
        {

            bool b0val = GPIO_RegOneBitGet(GPIO_B_IN, GPIO_INDEX0);
            bool b1val = GPIO_RegOneBitGet(GPIO_B_IN, GPIO_INDEX1);

//            uint8_t cur_state = (b1val << 1) | b0val; // B1高位，B0低位
//
//            uint8_t index = (last_state_B0B1 << 2) | cur_state;
//            int8_t dir = enc_table[index];
//
//            if (dir == 1) {
//                ClockWiseCnt_B0B1++;
//            } else if (dir == -1) {
//                CounterClockWiseCnt_B0B1++;
//                }
//
//             // dir == 0 忽略
//
//            last_state_B0B1 = cur_state; // 保存本次状态供下次比较
//           }

            if ((b0val && b1val) || (!b0val && !b1val))
            {
                ClockWiseCnt_B0B1++;
            }
            else
            {
                CounterClockWiseCnt_B0B1++;
            }
        }

        // 处理 B2 和 B3
        if (gpioPinIndex[1] == GPIOB2)
        {
            bool b2val = GPIO_RegOneBitGet(GPIO_B_IN, GPIO_INDEX2);
            bool b3val = GPIO_RegOneBitGet(GPIO_B_IN, GPIO_INDEX3);

//            uint8_t cur_state = (b3val << 1) | b2val; // B3高位，B2低位
//
//            uint8_t index = (last_state_B2B3 << 2) | cur_state;
//            int8_t dir = enc_table[index];
//
//            if (dir == 1) {
//                ClockWiseCnt_B2B3++;
//            } else if (dir == -1) {
//                CounterClockWiseCnt_B2B3++;
//            }
//            // dir == 0 忽略
//
//            last_state_B2B3 = cur_state;

            if ((b2val && b3val) || (!b2val && !b3val))
            {
                ClockWiseCnt_B2B3++;
            }
            else
            {
                CounterClockWiseCnt_B2B3++;
            }
        }

        GPIO_INTFlagClear(GPIO_B_INT, gpioPinIndex[1]);
    }
}

static TIMER codeKeyScanTimer;
#define CODE_KEY_SCAN_TIME 10

static int16_t micgain = 0;//临时

static bool micmute = FALSE;

extern uint8_t need_update_status;

#define ECHO_STEP     10   // 原为5，客户觉得小，提高至10
#define REVERB_STEP   5   // 同理

void micvol_up(void)
{
	const int16_t *params;
    if((params = roboeffect_get_effect_parameter(context_memory, 0x92, 0x01)) != NULL)
    {
    	memcpy(&micgain, params, 2);
    	DBG("micgain = %d\n", micgain);

    	if(micgain < 1200) {
    	    micgain += 200;
    	    if(micgain > 1200) micgain = 1200;
    	}

//        memcpy(params, &micgain, 2);
		roboeffect_set_effect_parameter(context_memory, 0x92, 0x01, &micgain);

		if(micmute)
		{
    		DBG("NO MUTEMUTEMUTEMUTE\n");
			micmute = FALSE;
			int16_t unmute_val = 0;
//    		params[0] = 0x00;
//    		params[1] = 0x00;
    		roboeffect_set_effect_parameter(context_memory, 0x92, 0x00, &unmute_val);

		}
    }
    need_update_status = 1;
}

void micvol_down(void)
{
	const int16_t *params;
    if((params = roboeffect_get_effect_parameter(context_memory, 0x92, 0x01)) != NULL)
    {
    	memcpy(&micgain, params, 2);
    	DBG("micgain = %d\n", micgain);

    	if(micgain > -9000) micgain -= 200;

//		memcpy(params, &micgain, 2);
		roboeffect_set_effect_parameter(context_memory, 0x92, 0x01, &micgain);

    	if(micgain <= -9000 && micmute == FALSE)//MUTE
    	{
    		DBG("MUTEMUTEMUTEMUTE\n");
    		micmute = TRUE;
    		int16_t mute_val = 1;
//    		params[0] = 0x01;
//    		params[1] = 0x00;
    		roboeffect_set_effect_parameter(context_memory, 0x92, 0x00, &mute_val);
    	}
    }
    need_update_status = 1;
}

// 5 6
void echo_up(void)
{
	const int16_t *params;
    if((params = roboeffect_get_effect_parameter(context_memory, 0x90, 0x06)) != NULL)
    {
//    	memcpy(&micgain, params, 2);
//    	DBG("\necho = %d\n", micgain);
        int16_t wet;
        memcpy(&wet, params, 2);
        DBG("\necho wet = %d\n", wet);

        if (wet < 100) wet += ECHO_STEP;

//        memcpy(params, &micgain, 2);
		roboeffect_set_effect_parameter(context_memory, 0x90, 0x06, &wet);
    }

    if((params = roboeffect_get_effect_parameter(context_memory, 0x90, 0x05)) != NULL)
    {
//    	memcpy(&micgain, params, 2);
//    	DBG("\nechodir = %d\n", micgain);
//
//    	if(micgain > 0) micgain -= 5;
//
//		memcpy(params, &micgain, 2);
        int16_t dry;
        memcpy(&dry, params, 2);
        DBG("\necho dry = %d\n", dry);

        if (dry > 0) dry -= ECHO_STEP;
		roboeffect_set_effect_parameter(context_memory, 0x90, 0x05, &dry);
    }
    need_update_status = 1;
}

// 5 6
void echo_down(void)
{
	const int16_t *params;
    if((params = roboeffect_get_effect_parameter(context_memory, 0x90, 0x06)) != NULL)
    {
//    	memcpy(&micgain, params, 2);
//    	DBG("\necho = %d\n", micgain);
//
//    	if(micgain > 0) micgain -= 5;
//
//		memcpy(params, &micgain, 2);
        int16_t wet;
        memcpy(&wet, params, 2);
        DBG("\necho wet = %d\n", wet);

        if (wet > 0) wet -= ECHO_STEP;
		roboeffect_set_effect_parameter(context_memory, 0x90, 0x06, &wet);
    }

    if((params = roboeffect_get_effect_parameter(context_memory, 0x90, 0x05)) != NULL)
    {
//    	memcpy(&micgain, params, 2);
//    	DBG("\nechodir = %d\n", micgain);
//
//    	if(micgain < 100) micgain += 5;
//
//        memcpy(params, &micgain, 2);
        int16_t dry;
        memcpy(&dry, params, 2);
        DBG("\necho dry = %d\n", dry);

        if (dry < 100) dry += ECHO_STEP;
		roboeffect_set_effect_parameter(context_memory, 0x90, 0x05, &dry);
    }
    need_update_status = 1;
}


// 6
void reverb_up(void)
{
	const int16_t *params;
    if((params = roboeffect_get_effect_parameter(context_memory, 0x95, 0x06)) != NULL)
    {
//    	memcpy(&micgain, params, 2);
//    	DBG("\nreverb = %d\n", micgain);
//
//    	if(micgain < 100) micgain += 5;
//
//        memcpy(params, &micgain, 2);
    	int16_t wetdrymix;
        memcpy(&wetdrymix, params, 2);
        DBG("\nreverb wetdrymix = %d\n", wetdrymix);

        if (wetdrymix < 100) wetdrymix += REVERB_STEP;
		roboeffect_set_effect_parameter(context_memory, 0x95, 0x06, &wetdrymix);
    }
    need_update_status = 1;
}

// 6
void reverb_down(void)
{
	const int16_t *params;
    if((params = roboeffect_get_effect_parameter(context_memory, 0x95, 0x06)) != NULL)
    {
//    	memcpy(&micgain, params, 2);
//    	DBG("\nreverb = %d\n", micgain);
//
//    	if(micgain > 0) micgain -= 5;
//
//		memcpy(params, &micgain, 2);

	    int16_t wetdrymix;
	    memcpy(&wetdrymix, params, 2);
	    DBG("\nreverb wetdrymix = %d\n", wetdrymix);

	    if (wetdrymix > 0) wetdrymix -= REVERB_STEP;
		roboeffect_set_effect_parameter(context_memory, 0x95, 0x06, &wetdrymix);
    }
    need_update_status = 1;
}

#define BETTON_READ() GPIO_RegOneBitGet(GPIO_B_IN, GPIO_INDEX8)

static void CODEKeyScanProcess(void)
{
    if (!IsTimeOut(&codeKeyScanTimer)) return;
    TimeOutSet(&codeKeyScanTimer, CODE_KEY_SCAN_TIME);

    // 处理 B0 和 B1 的计数
    if (ClockWiseCnt_B0B1 || CounterClockWiseCnt_B0B1)
    {
        int diff = 0; // 差值 = 净旋转步数

        if (ClockWiseCnt_B0B1 > CounterClockWiseCnt_B0B1)
        {
            diff = ClockWiseCnt_B0B1 - CounterClockWiseCnt_B0B1;
            DBG("B0B1 Forward, net steps = %d\n", diff);

            // 执行 diff 次，有多少净步进就响应多少次
            while (diff--)
            {
//            	  micvol_up();  // 每次加 50

                if(BETTON_READ())
                {
                    reverb_up();   // 内部步进由 REVERB_STEP 控制
                }
                else
                {
                    echo_up();     // 内部步进由 ECHO_STEP 控制
                }
            }
        }
        else
        {
            diff = CounterClockWiseCnt_B0B1 - ClockWiseCnt_B0B1;
            DBG("B0B1 Backward, net steps = %d\n", diff);

            while (diff--)
            {
 //           	micvol_down(); // 每次减 50

                if(BETTON_READ())
                {
                    reverb_down();
                }
                else
                {
                    echo_down();
                }
            }
        }

        // 清空计数器，准备下一轮统计
        ClockWiseCnt_B0B1 = 0;
        CounterClockWiseCnt_B0B1 = 0;
    }

    // 处理 B2 和 B3 的计数（麦克风音量）
    if (ClockWiseCnt_B2B3 || CounterClockWiseCnt_B2B3)
    {
        int diff = 0;

        if (ClockWiseCnt_B2B3 > CounterClockWiseCnt_B2B3)
        {
            diff = ClockWiseCnt_B2B3 - CounterClockWiseCnt_B2B3;
            DBG("B2B3 Forward, net steps = %d\n", diff);
            if (diff > 2) diff = 2;
            while (diff--)
            {
   //             micvol_up();  // 每次加 50
            	 micvol_down(); // 每次减 50
            }
        }
        else
        {
            diff = CounterClockWiseCnt_B2B3 - ClockWiseCnt_B2B3;
            DBG("B2B3 Backward, net steps = %d\n", diff);
            if (diff > 2) diff = 2;
            while (diff--)
            {
  //              micvol_down(); // 每次减 50
            	 micvol_up();  // 每次加 50
            }
        }

        ClockWiseCnt_B2B3 = 0;
        CounterClockWiseCnt_B2B3 = 0;
    }
}



/*
****************************************************************
*  main()
*
*
****************************************************************
*/
int main(void)//CC_TODO: main
{
	int32_t ret;
	uint32_t temp_data = 0, frame_size;
	
	ROBOEFFECT_ERROR_CODE roboeffect_ret;
	//(*(volatile unsigned long *) 0x40020028) |= 0x80000000;
	//MUTE_ON();
	//LedDisplayOff();
	Chip_Init(1);
	WDG_Disable();
	//Clock_Config(1, 32768);
	HSOC_GPIO_CONFIG(); //
	Clock_Config(1, 12000000);
	//Clock_PllLock(480000);

#ifdef LOW_FRQ_PLL
	cpu_mode = LOWER_CORE_MODE_4;
#endif
	Clock_PllLock(PLL_FREQ);//480000, 360000

	Power_LDO12Config(1200);//1200 1050

	Clock_Module1Enable(ALL_MODULE1_CLK_SWITCH);
	Clock_Module2Enable(ALL_MODULE2_CLK_SWITCH);

	Clock_SysClkSelect(PLL_CLK_MODE);
	Clock_UARTClkSelect(PLL_CLK_MODE);
	Clock_Pll5ClkDivSet(PLL_FREQ / 60000);//480000
	ChipInitTrigTypeSet(0x60);

	//Remap_InitTcm(FLASH_ADDR, TCM_SIZE);
	extern uint32_t __tcm_end;
	Remap_DisableTcm();

#if FLASH_BOOT_EN
	memcpy((void*)0x20000000, (void*)0x10000, (uint32_t)&__tcm_end - 0x10000);
	Remap_AddrRemapSet(0, 0x10000, 0x20000000, 12);
#else
	memcpy((void*)0x20000000, (void*)0x00, (uint32_t)&__tcm_end - 0x00);
	Remap_AddrRemapSet(0, 0x00, 0x20000000, 12);
#endif

#ifdef LOW_FRQ_PLL
	SpiFlashInit(40000000, MODE_4BIT, 0, 1);
#else
	SpiFlashInit(FLASH_FREQ, MODE_4BIT, 0, 1);//75000000
#endif

	GIE_ENABLE();
	SysTickInit();

	DMA_ChannelAllocTableSet((uint8_t*)DmaChannelMap);
//	DelayMs(2000);
//	GPIO_PortBModeSet(GPIOB0, 0x4); //A13 UART TX
//	GPIO_PortBModeSet(GPIOB1, 0x1); //A14 UART RX
//	DbgUartInit(1, 115200, 8, 0, 1);

	roboeffect_prot_init();

	g_user_effect_list = &user_effect_list_demo;
	g_user_effect_steps = &user_effect_steps_demo;
	g_user_effect_parameters = user_effect_parameters_demo_NewMode;
	g_user_codec_parameters = user_module_parameters_demo_NewMode;
	g_user_flow_script = user_effects_script_demo;
	g_adapter = &demo_adapt_device_table;

//	//be early to config MODE0/1
//	GPIO_RegOneBitSet(GPIO_B_PU, GPIO_INDEX1);
//	GPIO_RegOneBitClear(GPIO_B_PD, GPIO_INDEX1);
//	// GPIO_RegOneBitSet(GPIO_B_DS, GPIO_INDEX1);
//
//	GPIO_RegOneBitSet(GPIO_B_PU, GPIO_INDEX8);
//	GPIO_RegOneBitClear(GPIO_B_PD, GPIO_INDEX8);

	PLL_Adjust_Init();

	//HID communication and USB Audio output
//	determind_comm_mode();
	// connect_mode = MODE_I2C;//comment this line of need gpio determind connection mode
	if(connect_mode == MODE_HID)
	{
		extern void OTG_Device_SampleRate_Set(uint32_t sample_rate);
		extern void usb_device_audio_init(uint8_t mode, uint16_t magic_num);

		OTG_Device_SampleRate_Set(g_user_effect_list->sample_rate);
		usb_device_audio_init(OTG_DEVICE_MODE, g_user_effect_list->sample_rate & 0xffff);
		Timer_Config(TIMER2,1000,0);
		Timer_Start(TIMER2);
		NVIC_EnableIRQ(Timer2_IRQn);
	#if 0	//no usb audio
		NVIC_SetPriority(Usb_IRQn, 0);
		OTG_DeviceModeSel(HID, 0x0000, 0x7234 + HID);
		OTG_DeviceInit();
		//NVIC_SetPriority(Usb_IRQn, 0);
		NVIC_EnableIRQ(Usb_IRQn);
	#endif
		DBG("USB mode.\n");
	}
	else if(connect_mode == MODE_UART)
	{
		uart_data_init();
		DBG("UART mode.\n");
	}
	else if(connect_mode == MODE_I2C)
	{
		IIC_Communication_Init();
		DBG("I2C mode.\n");
	}

	roboeffect_mm_init();

	DBG("\n");
	DBG("/---------------------------------------------------------------------------\n");
	DBG("|                        %s   				        		\n", FIRMWARE_NAME);
	DBG("|                                                                			\n");
	DBG("|        Mountain View Silicon Technology Co.,Ltd.               			\n");
	DBG("|        API driver: %s.                             						\n", GetLibVersionDriver());
	DBG("|        Audio Effect  Lib Version: %s                           			\n", AUDIO_EFFECT_LIBRARY_VERSION);
	DBG("|        Roboeffect  Lib Version: %s                           			\n", ROBOEFFECT_LIB_VER);
	DBG("|        Roboeffect  Demo Version: %d.%d.%d                    			\n", ROBOEFFECT_VER_H, ROBOEFFECT_VER_M, ROBOEFFECT_VER_L);
	DBG("|        Chipset Info: %s                                        			\n", CHIPSET_I);
	DBG("|        Graph name: %s                                        			\n", get_graph_name(g_user_flow_script));
	DBG("/---------------------------------------------------------------------------\n");

#ifdef LED_SHOW
	led_init();
#endif

#ifdef ADC_KEY_SCAN
	//SarADC int
	SarADC_Init();
	AdcKeyInit();
#endif

//	GPIO_PortBModeSet(GPIOB6, 2);//dout
//	GPIO_PortBModeSet(GPIOB7, 1);//din

	AudioDAC_Init(ALL, 48000, (void*)dummy_dma_buffer, sizeof(dummy_dma_buffer), (void*)dummy_dma_buffer, sizeof(dummy_dma_buffer));
	//Mic1 Mic2  analog
	AudioADC_AnaInit();

	AudioADC_MicBias1Enable(TRUE);
	AudioADC_MicBias2Enable(TRUE);
	AudioADC_VcomConfig(1);//MicBias en

	AudioADC_PGASel(ADC0_MODULE, CHANNEL_RIGHT, INPUT_NONE);
	AudioADC_PGASel(ADC0_MODULE, CHANNEL_LEFT, INPUT_NONE);

	AudioADC_PGASel(ADC0_MODULE, CHANNEL_RIGHT, RIGHT_CHANNEL);
	AudioADC_PGASel(ADC0_MODULE, CHANNEL_LEFT, LEFT_CHANNEL);

	AudioADC_PGAGainSet(ADC0_MODULE, CHANNEL_RIGHT, RIGHT_CHANNEL, PGA_GAIN, 4);//18, 12, 44=0dB, 32
	AudioADC_PGAGainSet(ADC0_MODULE, CHANNEL_LEFT, LEFT_CHANNEL, PGA_GAIN, 4);//18, 12, 44=0dB, 32

	// agc_config();

	AudioADC_PGASel(ADC1_MODULE, CHANNEL_RIGHT, INPUT_NONE);
	AudioADC_PGASel(ADC1_MODULE, CHANNEL_LEFT, INPUT_NONE);

	AudioADC_PGASel(ADC1_MODULE, CHANNEL_RIGHT, RIGHT_CHANNEL_MUSIC);
	AudioADC_PGASel(ADC1_MODULE, CHANNEL_LEFT, LEFT_CHANNEL_MUSIC);

	AudioADC_PGAGainSet(ADC1_MODULE, CHANNEL_RIGHT, RIGHT_CHANNEL_MUSIC, PGA_GAIN_MUSIC, 4);//18, 12, 44=0dB, 32
	AudioADC_PGAGainSet(ADC1_MODULE, CHANNEL_LEFT, LEFT_CHANNEL_MUSIC, PGA_GAIN_MUSIC, 4);//18, 12, 44=0dB, 32

	//Mic1 Mic2 digital config
	AudioADC_DigitalInit(ADC0_MODULE, 48000, (void*)dummy_dma_buffer, sizeof(dummy_dma_buffer));
	AudioADC_DigitalInit(ADC1_MODULE, 48000, (void*)dummy_dma_buffer, sizeof(dummy_dma_buffer));
#if defined(CFG_APP_USB_AUDIO_MODE_EN)
	extern void OtgMicFifoConfig(uint8_t *Buf, uint16_t Len);
	OtgMicFifoConfig((uint8_t *)AudioOtgMicBuf, sizeof(AudioOtgMicBuf));
#endif

	//I2S1 RX from PCM1808, to CS4344
#ifdef EXTERNAL_CLK
	GPIO_PortAModeSet(GPIOA8, 1);//mclk
#else
//	GPIO_PortAModeSet(GPIOA8, 2);//mclk
#endif
//	GPIO_PortAModeSet(GPIOA9, 1);//lrclk
//	GPIO_PortAModeSet(GPIOA10, 2);//bclk
//	GPIO_PortAModeSet(GPIOA11, 3);//dout
//	GPIO_PortAModeSet(GPIOA12, 2);//din

//	 GPIO_PortAModeSet(GPIOA24, 6);//mclk
	 GPIO_PortAModeSet(GPIOA25, 4);//lrclk
	 GPIO_PortAModeSet(GPIOA26, 4);//bclk
	 GPIO_PortAModeSet(GPIOA27, 6);//dout
	 GPIO_PortAModeSet(GPIOA28, 2);//din

//	GPIO_RegOneBitSet(GPIO_A_DS, GPIO_INDEX8);
//	GPIO_RegOneBitSet(GPIO_A_DS, GPIO_INDEX9);
//	GPIO_RegOneBitSet(GPIO_A_DS, GPIO_INDEX10);
//	GPIO_RegOneBitSet(GPIO_A_DS, GPIO_INDEX11);
//	GPIO_RegOneBitSet(GPIO_A_DS, GPIO_INDEX12);
	// GPIO_RegOneBitSet(GPIO_A_DS, GPIO_INDEX24);
	 GPIO_RegOneBitSet(GPIO_A_DS, GPIO_INDEX25);
	 GPIO_RegOneBitSet(GPIO_A_DS, GPIO_INDEX26);
	 GPIO_RegOneBitSet(GPIO_A_DS, GPIO_INDEX27);
	 GPIO_RegOneBitSet(GPIO_A_DS, GPIO_INDEX28);

//	AudioI2S_TXInit(I2S1_MODULE, 48000, dummy_dma_buffer, sizeof(dummy_dma_buffer));
//	AudioI2S_RXInit(I2S1_MODULE, 48000, dummy_dma_buffer, sizeof(dummy_dma_buffer));
	AudioI2S_TXInit(I2S0_MODULE, 48000, dummy_dma_buffer, sizeof(dummy_dma_buffer));
	AudioI2S_RXInit(I2S0_MODULE, 48000, dummy_dma_buffer, sizeof(dummy_dma_buffer));

#ifdef USE_CODEC_PARAMTERS
	load_hardware_fr_params_raw((uint8_t *)g_user_codec_parameters);
#else
	load_hardware_fr_default();
#endif
	load_params_to_codec();
	mic_vol = gCtrlVars.pga0_r_gain;

	// while(1);
DelayMs(500);//To wait for the stability of the DAC voltage

	//=========编码器===========

	GPIO_PortBModeSet(GPIOB8, 0);//clear
	GPIO_RegOneBitSet(GPIO_B_IE, GPIO_INDEX8);
	GPIO_RegOneBitClear(GPIO_B_OE, GPIO_INDEX8);
	GPIO_RegOneBitSet(GPIO_B_PU, GPIO_INDEX8);
	GPIO_RegOneBitClear(GPIO_B_PD, GPIO_INDEX8);


#define ECODEKEY 3 //0123
#if (ECODEKEY == 1 || ECODEKEY == 3)
	DelayMs(2000);//编码器加入，防止死机,要在开机两秒内下程序
	GPIO_PortBModeSet(GPIOB0, 0);//clear
	GPIO_PortBModeSet(GPIOB1, 0);//clear
#endif
#if (ECODEKEY == 2 || ECODEKEY == 3)
	GPIO_PortBModeSet(GPIOB2, 0);//clear
	GPIO_PortBModeSet(GPIOB3, 0);//clear
#endif

#if (ECODEKEY == 1 || ECODEKEY == 3)
	// B0
	GPIO_RegOneBitSet(GPIO_B_IE, GPIO_INDEX0);
	GPIO_RegOneBitClear(GPIO_B_OE, GPIO_INDEX0);
	GPIO_RegOneBitSet(GPIO_B_PU, GPIO_INDEX0);
	GPIO_RegOneBitClear(GPIO_B_PD, GPIO_INDEX0);
	// B1
	GPIO_RegOneBitSet(GPIO_B_IE, GPIO_INDEX1);
	GPIO_RegOneBitClear(GPIO_B_OE, GPIO_INDEX1);
	GPIO_RegOneBitSet(GPIO_B_PU, GPIO_INDEX1);
	GPIO_RegOneBitClear(GPIO_B_PD, GPIO_INDEX1);
#endif
#if (ECODEKEY == 2 || ECODEKEY == 3)
	// B2
	GPIO_RegOneBitSet(GPIO_B_IE, GPIO_INDEX2);
	GPIO_RegOneBitClear(GPIO_B_OE, GPIO_INDEX2);
	GPIO_RegOneBitSet(GPIO_B_PU, GPIO_INDEX2);
	GPIO_RegOneBitClear(GPIO_B_PD, GPIO_INDEX2);
	// B3
	GPIO_RegOneBitSet(GPIO_B_IE, GPIO_INDEX3);
	GPIO_RegOneBitClear(GPIO_B_OE, GPIO_INDEX3);
	GPIO_RegOneBitSet(GPIO_B_PU, GPIO_INDEX3);
	GPIO_RegOneBitClear(GPIO_B_PD, GPIO_INDEX3);
#endif
#if (ECODEKEY != 0)
	uint8_t triggerType = GPIO_EDGE_TRIGGER;

#if (ECODEKEY == 1 || ECODEKEY == 3)
	GPIO_INTEnable(GPIO_B_INT, GPIO_INDEX0, triggerType);
#endif

#if (ECODEKEY == 2 || ECODEKEY == 3)
	GPIO_INTEnable(GPIO_B_INT, GPIO_INDEX2, triggerType);
#endif

	NVIC_EnableIRQ(Gpio_IRQn);
#endif
	//==========================
#if 1
//	DelayMs(2000);//编码器加入，防止死机,要在开机两秒内下程序

	IIC_Communication_Init();

//	GPIO_PortBModeSet(GPIOB0, 0x4); //A13 UART TX
//	GPIO_PortBModeSet(GPIOB1, 0x1); //A14 UART RX
//	DbgUartInit(1, 115200, 8, 0, 1);
//
//	DBG("---------------------------\n");
//	DBG("---------------------------\n");
#endif
	// play_audio_data(audio_mp3_data1, sizeof(audio_mp3_data1));
	// while(1);

	while(1)
	{
		static uint32_t counter = 0, rst_cnt = 0, mute_count = 16;

		//select current flow chart, now we have two flow charts by user_effect_flow.c and user_effect_flow1.c
		g_user_effect_list = &user_effect_list_demo;
		g_user_effect_steps = &user_effect_steps_demo;
		g_user_effect_parameters = user_effect_parameters_demo_NewMode;
		g_user_codec_parameters = user_module_parameters_demo_NewMode;
		g_user_flow_script = user_effects_script_demo;
		g_adapter = &demo_adapt_device_table;

		//update codec 
		hardware_pipe_reset(g_user_effect_list->sample_rate, g_user_effect_list->frame_size);
//		Clock_AudioPllClockAdjust(PLL_CLK_2, 0, )
		roboeffect_size = roboeffect_estimate_memory_size(g_user_effect_steps, g_user_effect_list, g_user_effect_parameters);
		if(roboeffect_size >= 0)
			DBG("current memory: %d\n", roboeffect_size);
		else
		{
			DBG("Get context size failed, Error: %s\n", err_str[roboeffect_size+256]);
			goto error;
		}
		
		//find the biggest memory in effect list
		for(uint32_t i = 0; i<g_user_effect_list->count; i++)
		{
			int32_t size;
			size = roboeffect_estimate_effect_size(i + 0x81, g_user_effect_list, g_user_effect_parameters);
			// DBG("addr=0x%02X, size=%d\n", i + 0x80, size);
			if(size > one_effect_size)
				one_effect_size = size;
		}

		roboeffect_size_max = roboeffect_free_space() - 16;//consume all remaining memory
		// roboeffect_size_max = roboeffect_size;
		DBG("Heap free space: %d\n", roboeffect_size_max);
		
		/**
		 * malloc context memory
		*/
		if((context_memory = roboeffect_malloc(roboeffect_size_max)) == NULL)
		{
			DBG("context_memory is NULL\n");
			goto error;
		}

		/**
		 * initial roboeffect context memory
		*/
		if(ROBOEFFECT_ERROR_OK != (roboeffect_ret = roboeffect_init(context_memory, roboeffect_size_max, g_user_effect_steps, g_user_effect_list, g_user_effect_parameters)) )
		{
			DBG("roboeffect_init failed. %d\n", roboeffect_ret);
			goto error;
		}
		robo_init_err = FALSE;
		/**
		 * get real-time frame size
		*/
		frame_size = g_user_effect_list->frame_size;
		DBG("frame size = %d, free = %d, sr = %d\n", frame_size, roboeffect_get_free_memory_space(context_memory), g_user_effect_list->sample_rate);

		need_update_status = 1;//tell acpworkbench to refresh effects data

		//get source/sink buffer
	#ifdef CFG_LOW_POWER_MODE
		DMA_InterruptFunSet(PERIPHERAL_ID_AUDIO_ADC0_RX, DMA_THRESHOLD_INT, InterruptAudio_CallBack);
		DMA_InterruptEnable(PERIPHERAL_ID_AUDIO_ADC0_RX, DMA_THRESHOLD_INT, 1);
	#endif
		
		AudioDAC_SoftMute(DAC0, TRUE, TRUE);
		AudioDAC_SoftMute(DAC1, TRUE, TRUE);
		mute_count = 16;
		//[ ] main while
		while(1)
		{
			char c;
			uint32_t frame_size_runtime;
			run_upgrade_process();
#ifdef ADC_KEY_SCAN
			ADCKeyScanProcess();
#endif
			CODEKeyScanProcess();

			// if(++counter > 512)
			// {
			// 	if(DMA_InterruptFlagGet(PERIPHERAL_ID_I2S0_RX, DMA_ERROR_INT) || DMA_InterruptFlagGet(PERIPHERAL_ID_I2S1_RX, DMA_ERROR_INT))
			// 	{
			// 		hardware_pipe_reset(g_user_effect_list->sample_rate, 0);
			// 		// DBG("reset\n");
			// 	}
			// 	counter = 0;
			// }
			frame_size_runtime = frame_size;
			if(has_enough_data(g_adapter, frame_size_runtime))
			{
				uint64_t cycle_value;

				//process source data(input)
				roboeffect_adapt_process_source(context_memory, g_adapter, frame_size_runtime);

				__nds32__mtsr(0, NDS32_SR_PFMC0);
				__nds32__mtsr(1, NDS32_SR_PFM_CTL);

				roboeffect_apply(context_memory);
				__nds32__mtsr(0, NDS32_SR_PFM_CTL);
				cycle_value = __nds32__mfsr(NDS32_SR_PFMC0);
				cpu_mips = cycle_value * (uint64_t)g_user_effect_list->sample_rate / frame_size_runtime / 1000000;

				// printf("*");
				
				//un-mute and switch on AGC
				if(mute_count > 0 && --mute_count == 0)
				{
					AudioDAC_DigitalMute(DAC0, FALSE, FALSE);
					AudioDAC_DigitalMute(DAC1, FALSE, FALSE);
					AudioADC_AGCChannelSel(ADC0_MODULE, FALSE, FALSE);
				}

				//process sink data(output)
				roboeffect_adapt_process_sink(context_memory, g_adapter, frame_size_runtime);


#ifdef LED_SHOW
				led_play();
#endif
				// printf(".");
			}

			//process communication
			if(connect_mode == MODE_HID)
			{
				OTG_DeviceRequestProcess();
			}
			else if(connect_mode == MODE_UART)
			{
				uart_data_entry();
			}
			else if(connect_mode == MODE_I2C)
			{
				iic_data_entry();
			}
			iic_data_entry();//mjt

			if(UART0_RecvByte(&c))//example for force to upgrade by PC_Tools with flashboot
			{
				if(c == 'u')
				{
					DBG("jump to flashboot for upgrade.\n");
					GPIO_PortBModeSet(GPIOB2, 5);//for flashboot usb link detect
					GPIO_PortBModeSet(GPIOB3, 5);
					
					ota_upgrade_count = 6000 * 50;
				}
				else
				{
					/**
					 * demo to show how to configure parameters including enable/disable, group switch, etc.
					*/
					demo_patameter_configure(c);
				}
			}

			if(need_switch_mode)
			{
				printf("switch mode here\n");
				need_switch_mode = FALSE;
				break;
			}

			if(AudioADC_AGCUpdateFlagGet(ADC0_MODULE))
			{
				// printf("%d\n", AudioADC_AGCGainGet(ADC0_MODULE));
				AudioADC_AGCUpdateFlagClear(ADC0_MODULE);
			}

#ifdef CFG_LOW_POWER_MODE
			{
				DMA_InterruptEnable(PERIPHERAL_ID_AUDIO_ADC0_RX, DMA_THRESHOLD_INT, 1);
				__nds32__standby_no_wake_grant();
				__nds32__isb();
			}
#endif
		}

		printf("finished?\n");
		roboeffect_free(context_memory);
		context_memory = NULL;
	}

error:
	DBG("An error occurred.\n");
	while(1);
	while(1)
	{
		//process communication
		if(connect_mode == MODE_HID)
		{
			OTG_DeviceRequestProcess();
		}
		else if(connect_mode == MODE_UART)
		{
			uart_data_entry();
		}
		else if(connect_mode == MODE_I2C)
		{
			iic_data_entry();
		}
	}

	//Just make compiler happy ^_^
	return 0;
}




