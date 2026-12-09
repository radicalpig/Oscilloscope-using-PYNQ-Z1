#include <stdio.h>
#include "xparameters.h"
#include "xil_printf.h"
#include "xadcps.h"
#include "sleep.h"
//defining the XADC
#define XADC_DEVICE_ID  XPAR_ADC_BASEADDR
// Use +1 for Vaux1 (Arduino A0); use +0 if you kept Vaux0
#define ANALOG_CHANNEL      (XSM_CH_AUX_MIN + 1)
//declaring XSysMon
XAdcPs XAdcInst;
int main(){
//Variable declarations
float v_pin, v_in, signed_count;//floats
int adc_12bit, s2 ;//integers
u16 raw_data;//unsigned 16bit ints
    //Calling for the XADC input
    XAdcPs_Config *ConfigPtr = XAdcPs_LookupConfig(XADC_DEVICE_ID);
    if (ConfigPtr == NULL) {
        return XST_FAILURE;
    }
    
    XAdcPs_CfgInitialize(&XAdcInst, ConfigPtr, ConfigPtr->BaseAddress);
    
    while (1) {
        raw_data  = XAdcPs_GetAdcData(&XAdcInst, XADCPS_AUX00_OFFSET);//recives the data
        adc_12bit = raw_data >> 4;//ensures that the data is right bit justified as it comes in as 16bit
        
        //these should force the XADC to be in bipolar mode
        XAdcPs_SetSequencerMode(&XAdcInst, XADCPS_SEQ_MODE_SINGCHAN);
        s2 = XAdcPs_SetSingleChParams(&XAdcInst, XADCPS_CH_AUX_MIN, FALSE, FALSE, TRUE);
    
        //these should force the XADC to be in bipolar mode
        XAdcPs_SetSequencerMode(&XAdcInst, XADCPS_SEQ_MODE_SAFE);
        XAdcPs_SetSingleChParams(&XAdcInst, XADCPS_CH_AUX_MIN, FALSE, TRUE, FALSE);
        XAdcPs_SetSequencerMode(&XAdcInst, XADCPS_SEQ_MODE_SINGCHAN);

        //this is esentally turning the data into an interger
        if (adc_12bit & 0x800) {
            signed_count = adc_12bit - 4096;
        } else {
            signed_count = adc_12bit;
        }
        //calculations to determin the voltage
        v_pin = (signed_count / 2048.0f) * 0.5f;//accounting for bipolar mode
        v_in = v_pin * 31.0f;//inverting the 300k / 10k voltage divider
        printf("The Voltage is: %.3f V\r\n", v_in);//print the voltage
        usleep(500);
    }
}
