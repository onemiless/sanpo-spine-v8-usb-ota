"""Execute CustomerApp/OTA C as Cortex-M0+ code with mocked UART and USB."""
from pathlib import Path
import argparse
import shutil
import struct
import subprocess
import sys
from elf32 import ELF32

ROOT = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser()
parser.add_argument('--project', type=Path, default=ROOT)
parser.add_argument('--toolchain', type=Path)
args = parser.parse_args()
out = ROOT / 'Validation/customer_c'
out.mkdir(parents=True, exist_ok=True)
harness = r'''
#include "customer_app.h"
#include "customer_protocol.h"
#include "customer_ota.h"
#include "usb_device.h"
#include "usbd_composite.h"
#include "adc.h"
#include "i2c.h"
#include "usart.h"
#include <stddef.h>
ADC_HandleTypeDef hadc1;
I2C_HandleTypeDef hi2c1;
UART_HandleTypeDef huart3;
USBD_HandleTypeDef hUsbDeviceFS;
static uint8_t input[512];
static uint16_t head,tail;
static int replies,bad_reply,ota_acks,bad_ota_ack;
static uint32_t now_ms;
void *memcpy(void *d,const void *s,size_t n) { uint8_t *a=d;const uint8_t *b=s;while(n--)*a++=*b++;return d; }
void *memset(void *d,int c,size_t n) { uint8_t *a=d;while(n--)*a++=(uint8_t)c;return d; }
int memcmp(const void *a,const void *b,size_t n) { const uint8_t *x=a,*y=b;while(n--){if(*x!=*y)return *x-*y;x++;y++;}return 0; }
uint32_t HAL_GetTick(void) { return now_ms; }
HAL_StatusTypeDef HAL_UART_Receive(UART_HandleTypeDef *h,uint8_t *data,uint16_t n,uint32_t timeout)
{ (void)h;(void)timeout;if(n!=1 || tail==head)return HAL_TIMEOUT;*data=input[tail++];return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *h,const uint8_t *data,uint16_t n,uint32_t timeout)
{ (void)timeout;if(h!=&huart3 || n!=6 || memcmp(data,"PONG\r\n",6))bad_reply=1;replies++;return HAL_OK; }
uint8_t CDC_Transmit_FS(uint8_t *data,uint16_t n)
{ if(n!=5)bad_ota_ack|=4;if(memcmp(data,"OTA\r\n",5))bad_ota_ack|=8;ota_acks++;return USBD_OK; }
USBD_StatusTypeDef USBD_DeInit(USBD_HandleTypeDef *h) { (void)h;return USBD_OK; }
HAL_StatusTypeDef HAL_RCC_DeInit(void) { return HAL_OK; }
HAL_StatusTypeDef HAL_DeInit(void) { return HAL_OK; }
static void feed(const uint8_t *data,uint16_t n) { head=n;tail=0;memcpy(input,data,n);CustomerApp_UART3Task(); }
#define CHECK(x) do {if(!(x))return __LINE__;} while(0)
int run_tests(void)
{
    CustomerApp_UART3Stats stats;
    CustomerApp_Init();
    feed((const uint8_t *)"PING\r\n",6);CHECK(replies==1 && !bad_reply);
    feed((const uint8_t *)"PI",2);CHECK(replies==1);
    feed((const uint8_t *)"NG\n",3);CHECK(replies==2);
    feed((const uint8_t *)"PING",4);CHECK(replies==2);
    feed((const uint8_t *)"\n",1);CHECK(replies==3);
    feed((const uint8_t *)"PONG\n",5);CHECK(replies==3);
    const uint8_t binary[]={'P','I','N','G',0,'\n'};
    feed(binary,sizeof(binary));CHECK(replies==3);
    head=301;tail=0;memset(input,'A',300);input[300]='\n';
    for(int i=0;i<6;i++)CustomerApp_UART3Task();
    CustomerApp_GetUART3Stats(&stats);CHECK(stats.dropped_frames>0);
    CHECK(CustomerApp_UART3Send(NULL,1,0)==HAL_ERROR);
    CHECK(CustomerApp_UART3Send((const uint8_t *)"X",0,0)==HAL_ERROR);
    CHECK(CustomerOta_Receive(NULL,0)==0);
    CHECK(CustomerOta_Receive((const uint8_t *)"AT+VER\r\n",8)==0);
    CHECK(CustomerOta_Receive((const uint8_t *)"AT+OTA\r",7)==0);
    CHECK(CustomerOta_Receive((const uint8_t *)"AT+OTA\r\n",8)==1);
    CHECK(ota_acks==1 && !bad_ota_ack);
    CHECK(CustomerOta_Receive((const uint8_t *)"AT+OTA\r\n",8)==1 && ota_acks==1);
    CustomerApp_BackgroundTask();CustomerApp_I2CTask();CustomerApp_ADCTask();
    CustomerApp_GetUART3Stats(NULL);
    CHECK(!bad_reply);
    return 0;
}
'''
(out / 'harness.c').write_text(harness, encoding='utf-8')
includes = ['CustomerApp/Inc', 'Core/Inc', 'USB_Device/App', 'USB_Device/Target',
            'Drivers/STM32G0xx_HAL_Driver/Inc', 'Drivers/STM32G0xx_HAL_Driver/Inc/Legacy',
            'Middlewares/ST/STM32_USB_Device_Library/Core/Inc',
            'Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc',
            'Drivers/CMSIS/Include', 'Drivers/CMSIS/Device/ST/STM32G0xx/Include']
if args.toolchain:
    gcc = args.toolchain / 'arm-none-eabi-gcc.exe'
else:
    gcc = shutil.which('arm-none-eabi-gcc')
    if not gcc:
        raise SystemExit('Missing arm-none-eabi-gcc; pass --toolchain')
command = [str(gcc), '-mcpu=cortex-m0plus', '-mthumb', '-O0', '-ffreestanding',
           '-fno-builtin', '-nostdlib', '-DSTM32G0B1xx', '-DUSE_HAL_DRIVER']
command += ['-I' + str(args.project / p) for p in includes]
command += [str(out / 'harness.c'), str(args.project / 'CustomerApp/Src/customer_app.c'),
            str(args.project / 'CustomerApp/Src/customer_protocol.c'),
            str(args.project / 'CustomerApp/Src/customer_ota.c'),
            '-Wl,-Ttext=0x10000,-Tdata=0x20000000,--entry=run_tests',
            '-o', str(out / 'customer_test.elf')]
subprocess.run(command, check=True)
sys.dont_write_bytecode = True
import unicorn
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_PC
elf = ELF32(out / 'customer_test.elf')
cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
cpu.mem_map(0x10000, 0x10000)
cpu.mem_map(0x20000000, 0x100000)
cpu.mem_map(0x30000000, 0x1000)
cpu.mem_map(0x1FFF0000, 0x1000)
cpu.mem_write(0x1FFF0000, struct.pack('<II', 0x200FFFF0, 0x1FFF0101))
for address, data, size in elf.segments():
    if size:
        cpu.mem_write(address, data)
cpu.reg_write(UC_ARM_REG_SP, 0x200FFFF0)
cpu.reg_write(UC_ARM_REG_LR, 0x30000001)
cpu.emu_start(elf.symbols['run_tests'][1] | 1, 0x30000000, count=1000000)
assert cpu.reg_read(UC_ARM_REG_PC) == 0x30000000, 'Instruction limit reached'
result = cpu.reg_read(UC_ARM_REG_R0)
ota_acks = struct.unpack('<I', cpu.mem_read(elf.symbols['ota_acks'][1], 4))[0]
bad_ota_ack = struct.unpack('<I', cpu.mem_read(elf.symbols['bad_ota_ack'][1], 4))[0]
assert result == 0, f'CustomerApp test failed at harness line {result}; ota_acks={ota_acks}, bad={bad_ota_ack}'
print('PASS: CustomerApp and OTA Cortex-M0+ execution; UART framing, OTA matching, ACK and duplicate suppression')
