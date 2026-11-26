"""Check the linked V83 full-board SDK, using only the local ELF artifact."""
from pathlib import Path
import argparse
import json
import struct
from elf32 import ELF32

ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser()
p.add_argument('--elf',type=Path,default=(ROOT/'sanpo_v8_g0/Release/sanpo_v8_g0.elf' if (ROOT/'sanpo_v8_g0').is_dir() else ROOT/'Firmware/spine_v8_v83_customer_framework.elf'))
p.add_argument('--output',type=Path,default=ROOT/'Validation/artifact_checks.json')
args=p.parse_args()
elf=ELF32(args.elf)
assert elf.header[2]==40
cfg=elf.symbol_bytes('USBD_Composite_CfgDesc')
assert len(cfg)==230 and struct.unpack_from('<H',cfg,2)[0]==230 and cfg[4]==7
offset=0;interfaces=[];endpoints=[];iads=[]
while offset<len(cfg):
    size,kind=cfg[offset:offset+2]
    assert size>=2 and offset+size<=len(cfg)
    item=cfg[offset:offset+size]
    if kind==4:interfaces.append(item[2])
    if kind==5:endpoints.append(item[2])
    if kind==11:iads.append((item[2],item[3]))
    offset+=size
assert interfaces==list(range(7))
assert iads==[(1,2),(3,2),(5,2)]
assert len(set(endpoints))==11
assert set(endpoints)=={0x81,0x02,0x83,0x03,0x84,0x82,0x01,0x86,0x85,0x05,0x87}
device=elf.symbol_bytes('gs_device_config')
assert len(device)==12 and device[3]==1
assert elf.symbol_bytes('cdcATVER')==b'V83\r\n'
timing=elf.symbol_bytes('gs_bt_const_ext')
assert len(timing)==72
features,clock=struct.unpack_from('<II',timing)
required=(1<<8)|(1<<10)|(1<<12)|(1<<13)|(1<<18)
assert features&required==required and clock==60000000
for symbol in ('hfdcan1','hfdcan2','huart1','huart2','hspi2','huart3','hi2c1','hadc1',
               'socketcan_set_channel_features','socketcan_request_bus_off_recovery',
               'HAL_FDCAN_ErrorStatusCallback','HAL_FDCAN_ErrorCallback',
               'USBD_Composite_GSReportError','USBD_Composite_GSReportBusOff','USBD_Composite_GSReportRestarted',
               'CustomerApp_Init','CustomerApp_UART3Task','CustomerApp_I2CTask','CustomerApp_ADCTask',
               'CustomerOta_Init','CustomerOta_Receive','CustomerOta_Process'):
    assert symbol in elf.symbols,symbol
found_ota_command=False
for address,data,size in elf.segments():
    if b'AT+OTA\r\n' in data:found_ota_command=True
    if 0x08000000<=address<0x08040000:assert address+size<=0x0801C000
    if 0x20000000<=address<0x20040000:assert address+size<=0x20024000
assert found_ota_command
report={'result':'PASS','elf':args.elf.name,'version':'V83','interfaces':interfaces,
        'cdc_functions':len(iads),'can_channels_per_mcu':device[3]+1,'can_channels_per_board':4,
        'rs485_channels_per_board':4,'descriptor_bytes':len(cfg),'extended_timing_bytes':len(timing),
        'features':hex(features),'can_clock_hz':clock,
        'checks':['V83 AT reply','AT+OTA command linked','USB descriptor walk','two CAN and three CDC functions per MCU',
                  'V83 bit 12 error reporting and bit 18 recovery','linked recovery/error/callback symbols',
                  'customer resource handles','Flash/RAM bounds']}
args.output.parent.mkdir(parents=True,exist_ok=True)
args.output.write_text(json.dumps(report,indent=2),encoding='utf-8')
print(json.dumps(report,indent=2))
