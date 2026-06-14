#include "main.h"


//put this at the begining of usbd_cdc_if.c:CDC_Receive_FS()
//   pw_cdc_received(Buf, *Len);
//this to usbd_cdc_if.h:
//   void pw_cdc_received(uint8_t *Buf, uint32_t Len);
//use this to send (may return USBD_BUSY)
//   uint8_t CDC_Transmit_FS(uint8_t* Buf, uint16_t Len);
#include "usbd_cdc_if.h"
extern USBD_HandleTypeDef hUsbDeviceFS;

uint8_t usb_send_timeout(char *data);

volatile uint8_t *usb_rx_buf;
volatile uint32_t usb_rx_len;
volatile uint8_t received_flag = 0;
char txt_buf[64];

/* Independent watchdog, driven via registers (HAL IWDG source is not built).
 * LSI ~40 kHz, prescaler /64 -> 625 Hz, reload 2500 -> ~4 s timeout.
 * Must be kicked at least every ~2.7 s (worst-case fast LSI). */
void iwdg_init(void)
{
    IWDG->KR  = 0x5555;   /* enable write access to PR/RLR */
    IWDG->PR  = 4;        /* prescaler /64 */
    IWDG->RLR = 2500;     /* ~4 s reload */
    IWDG->KR  = 0xAAAA;   /* reload */
    IWDG->KR  = 0xCCCC;   /* start (cannot be stopped except by reset) */
}
#define iwdg_kick() do { IWDG->KR = 0xAAAA; } while (0)

/* Break a wedged IN endpoint: if a transmit-complete interrupt is ever lost,
 * hcdc->TxState stays 1 and every future TransmitPacket returns USBD_BUSY
 * forever. Force it back to idle and flush the EP so the next send recovers. */
void usb_tx_recover(void)
{
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hcdc)
        hcdc->TxState = 0;
    USBD_LL_FlushEP(&hUsbDeviceFS, CDC_IN_EP);
}

void pw_cdc_received(uint8_t *Buf, uint32_t Len)
{
	usb_rx_buf = Buf;
	usb_rx_len = Len;
	received_flag = 1;
    //USBD_CDC_SetRxBuffer(&hUsbDeviceFS, &Buf[0]);
    //USBD_CDC_ReceivePacket(&hUsbDeviceFS);
}

uint8_t usb_send_timeout(char *data)
{
    uint8_t result = USBD_OK;
    int v = 100;
    while(v--)
    {
        USBD_CDC_SetTxBuffer(&hUsbDeviceFS, (uint8_t *)data, strlen(data));
        result = USBD_CDC_TransmitPacket(&hUsbDeviceFS);
        if(result == USBD_OK)
            return result;
        HAL_Delay(1);
    }
    usb_tx_recover();   /* stayed BUSY for the whole window -> EP is wedged */
    return result;
}
uint8_t usb_send_timeout_sz(uint8_t *data, int sz)
{
    uint8_t result = USBD_OK;
    int v = 100;
    while(v--)
    {
        USBD_CDC_SetTxBuffer(&hUsbDeviceFS, data, sz);
        result = USBD_CDC_TransmitPacket(&hUsbDeviceFS);
        if(result == USBD_OK)
            return result;
        HAL_Delay(1);
    }
    usb_tx_recover();   /* stayed BUSY for the whole window -> EP is wedged */
    return result;
}

void print_hex(uint8_t *data, int sz)
{
    int p = 0;
    while(p < sz)
    {
        sprintf(txt_buf, "%02x: %02x %02x %02x %02x %02x %02x %02x %02x\r\n", p, data[p+0], data[p+1], data[p+2], data[p+3], data[p+4], data[p+5], data[p+6], data[p+7]);
        usb_send_timeout(txt_buf);
        p+=8;
    }
}

void Dir_SWDIO_Out(uint8_t v)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    if(v)
    {
        GPIO_InitStruct.Pin = X_IO_Pin;
        GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(X_IO_GPIO_Port, &GPIO_InitStruct);
    } else {
        GPIO_InitTypeDef GPIO_InitStruct = {0};
        GPIO_InitStruct.Pin = X_IO_Pin;
        GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        HAL_GPIO_Init(X_IO_GPIO_Port, &GPIO_InitStruct);
    }
}
void Set_SWDIO(uint8_t v)
{
    HAL_GPIO_WritePin(X_IO_GPIO_Port, X_IO_Pin, v);
}
uint8_t Get_SWDIO(void)
{
    return HAL_GPIO_ReadPin(X_IO_GPIO_Port, X_IO_Pin);
}

void delay_us(void)
{
    uint8_t i;
    for(i=0; i<1/*48/8*/; i++)
    {
        __ASM volatile ("NOP");
        __ASM volatile ("NOP");
        __ASM volatile ("NOP");
        __ASM volatile ("NOP");
        __ASM volatile ("NOP");
        __ASM volatile ("NOP");
        __ASM volatile ("NOP");
        __ASM volatile ("NOP");
    }
}


void Set_SWDCLK(uint8_t v)
{
    HAL_GPIO_WritePin(X_CLK_GPIO_Port, X_CLK_Pin, v);
    delay_us();
}

uint8_t get_parity(uint32_t v)
{
    uint8_t i, r = 0;
    for(i=0;i<32;i++)
    {
        r ^= (v&1); v>>=1;
    }
    return r;
}

uint8_t Send_cmd(uint8_t cmd)
{
    uint8_t i, ack = 0;

    Set_SWDCLK(0);
    Dir_SWDIO_Out(1);
    for(i=0; i<8; i++)
    {
        Set_SWDCLK(0); Set_SWDIO(cmd & 1); cmd >>=1; Set_SWDCLK(1);
    }
    Set_SWDCLK(0);          // Trn0
    Dir_SWDIO_Out(0);
    for(i=0; i<3; i++)
    {
        Set_SWDCLK(1); ack |= Get_SWDIO()<<i; Set_SWDCLK(0);
    }
    // there is no turnaround for read
    return ack;
}

uint8_t Read_cmd(uint8_t cmd, uint32_t *data, uint8_t *pack)
{
    uint8_t i, parity;
    uint32_t res = 0;

    *pack = Send_cmd(cmd);
    if (*pack!=1)
        return 1;

    for(i=0; i<32; i++)
    {
        Set_SWDCLK(1); res |= ((uint32_t)Get_SWDIO())<<i; Set_SWDCLK(0);
    }
    Set_SWDCLK(1); parity = Get_SWDIO(); Set_SWDCLK(0);
    Set_SWDCLK(1);
    *data = res;

    Dir_SWDIO_Out(1);
    Set_SWDCLK(0); Set_SWDIO(0); Set_SWDCLK(1);     // need this
/*    Set_SWDCLK(0); Set_SWDIO(0); Set_SWDCLK(1);
    Set_SWDCLK(0); Set_SWDIO(0); Set_SWDCLK(1);
    Set_SWDCLK(0); Set_SWDIO(0); Set_SWDCLK(1);
    Set_SWDCLK(0); Set_SWDIO(0); Set_SWDCLK(1);
    Set_SWDCLK(0); Set_SWDIO(0); Set_SWDCLK(1);
    Set_SWDCLK(0); Set_SWDIO(0); Set_SWDCLK(1);
    Set_SWDCLK(0); Set_SWDIO(0); Set_SWDCLK(1);*/
    if (get_parity(res) != parity)
    {
        *pack |= 0x80;
        return 1;
    }
    return 0;
}

uint8_t Write_cmd(uint8_t cmd, uint32_t data, uint8_t *pack)
{
    uint8_t i, parity = get_parity(data);
    uint32_t res = 0;

    *pack = Send_cmd(cmd);
    if (*pack!=1)
        return 1;

    Dir_SWDIO_Out(1);
    Set_SWDCLK(1);          // Trn
    Set_SWDCLK(0); Set_SWDIO(0); Set_SWDCLK(1);
    for(i=0; i<32; i++)
    {
        Set_SWDCLK(0); Set_SWDIO(data & 1); data >>=1; Set_SWDCLK(1);
    }
    Set_SWDCLK(0); Set_SWDIO(parity); Set_SWDCLK(1);

    Set_SWDCLK(0); Set_SWDIO(0); Set_SWDCLK(1);
    Set_SWDCLK(0); Set_SWDIO(0); Set_SWDCLK(1);
    Set_SWDCLK(0); Set_SWDIO(0); Set_SWDCLK(1);
/*    Set_SWDCLK(0); Set_SWDIO(0); Set_SWDCLK(1);
    Set_SWDCLK(0); Set_SWDIO(0); Set_SWDCLK(1);
    Set_SWDCLK(0); Set_SWDIO(0); Set_SWDCLK(1);
    Set_SWDCLK(0); Set_SWDIO(0); Set_SWDCLK(1);
    Set_SWDCLK(0); Set_SWDIO(0); Set_SWDCLK(1);*/
    return 0;
}

void Reset_swd_line()
{
    uint8_t i;

    Set_SWDCLK(0);
    Dir_SWDIO_Out(1);
    for(i=0; i<54; i++)
    {
        Set_SWDCLK(0); Set_SWDIO(1); Set_SWDCLK(1);
    }
    Set_SWDCLK(0);
    for(i=0; i<8; i++)
    {
        Set_SWDCLK(0); Set_SWDIO(0); Set_SWDCLK(1);
    }
}

void Send_buffer(uint8_t *buf, int bits)
{
    int i;

    Set_SWDCLK(0);
    Dir_SWDIO_Out(1);
    for(i=0; i<bits; i++)
    {
        Set_SWDCLK(0); 
        Set_SWDIO( (buf[i/8] >> (i%8)) & 1 );
        Set_SWDCLK(1);
    }
}
uint8_t xbuf[] = "\xff\xff\xff\xff\xff\xff\x7b\x9e\xff\xff\xff\xff\xff\xff\x0f\x00";


void main2()
{
    uint8_t res, ack;
    uint32_t v;
    iwdg_init();
    while(1)
    {
        while(hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED)
        {
            iwdg_kick();
            HAL_Delay(1);
        }
        iwdg_kick();
        HAL_Delay(1000);

        while(hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED)
        {
            iwdg_kick();
            if(received_flag)
            {
                switch (usb_rx_buf[0])
                {
                case 'B':
                    Send_buffer(usb_rx_buf+2, usb_rx_buf[1]);
                    break;
                case 'R':
                    res = Read_cmd(usb_rx_buf[1], &v, &ack);
                    //usb_rx_buf[2] - ap_delay_clk
                    txt_buf[0] = ack;
                    txt_buf[1] = v & 0xff;
                    txt_buf[2] = (v>>8) & 0xff;
                    txt_buf[3] = (v>>16) & 0xff;
                    txt_buf[4] = (v>>24) & 0xff;
                    usb_send_timeout_sz(txt_buf, 5);
                    break;
                case 'W':
                    v = usb_rx_buf[3] + usb_rx_buf[4]*256 + usb_rx_buf[5]*256*256 + usb_rx_buf[6]*256*256*256;
                    res = Write_cmd(usb_rx_buf[1], v, &ack);
                    //usb_rx_buf[2] - ap_delay_clk
                    txt_buf[0] = ack;
                    usb_send_timeout_sz(txt_buf, 1);
                    break;
                
                default:
                    break;
                }
                received_flag = 0;
                USBD_CDC_SetRxBuffer(&hUsbDeviceFS, usb_rx_buf);
                USBD_CDC_ReceivePacket(&hUsbDeviceFS);
            }
        }
    }
}

#if 0
void main2()
{
    uint8_t res;
    uint32_t v;
    while(1)
    {
        while(hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED)
            HAL_Delay(1);
        HAL_Delay(1000);

        usb_send_timeout("Hello world!\r\n");
        while(hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED)
        {
            if(received_flag)
            {
                //Reset_swd_line();
                Send_buffer(xbuf, 16*8);
                res = Read_cmd(0xa5, &v);   // SWD DPIDR 0x2ba01477
                sprintf(txt_buf, "ack: %x %x\r\n", (int)res, (int)v);
                usb_send_timeout(txt_buf);

                USBD_CDC_SetRxBuffer(&hUsbDeviceFS, usb_rx_buf);
                USBD_CDC_ReceivePacket(&hUsbDeviceFS);
                received_flag = 0;
            }
        }
    }
}
#endif
#if 0
void main2()
{
    uint8_t result = USBD_OK;
    int i;

    USBD_HandleTypeDef usb_bck;
    USBD_HandleTypeDef usb_bck2;

    while(hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED)
        HAL_Delay(1);
    usb_bck = hUsbDeviceFS;
    //while(!hUsbDeviceFS.ep_in[CDC_IN_EP & 0xFU].is_used)
    //    HAL_Delay(1);

    HAL_Delay(1000);
    usb_bck2 = hUsbDeviceFS;

    print_hex(&usb_bck, sizeof(usb_bck));
    print_hex(&usb_bck.ep_in[1], sizeof(USBD_EndpointTypeDef));
    print_hex(&usb_bck.ep_in[2], sizeof(USBD_EndpointTypeDef));
    print_hex(&usb_bck.ep_in[1].total_length, sizeof(4));
    usb_send_timeout("----\r\n");
    print_hex(&usb_bck2, sizeof(usb_bck));
    print_hex(&usb_bck2.ep_in[1], sizeof(USBD_EndpointTypeDef));
    print_hex(&usb_bck2.ep_in[2], sizeof(USBD_EndpointTypeDef));
    print_hex(&usb_bck2.ep_in[1].total_length, sizeof(4));

    result = usb_send_timeout("Hello world!\r\n");

    while (1)
    {
        result = usb_send_timeout("tick\r\n");
        if(received_count == 16)
        {
            USBD_CDC_SetRxBuffer(&hUsbDeviceFS, usb_rx_buf);
            USBD_CDC_ReceivePacket(&hUsbDeviceFS);
        }
        if(result != USBD_OK)
        {
            //HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
            USBD_LL_ClearStallEP(&hUsbDeviceFS, CDC_OUT_EP);
            HAL_Delay(1000);
            usb_send_timeout("recovery\r\n");
        }
        for(i=0;i<4;i++)
        {
            //HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
            HAL_Delay(1000);
        }
    }
}
#endif