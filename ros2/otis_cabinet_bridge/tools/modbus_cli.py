#!/usr/bin/env python3
"""Quick non-ROS test client for the OTIS cabinet."""
import argparse, json, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from otis_cabinet_bridge.modbus_tcp import ModbusConfig, ModbusTcpClient
from otis_cabinet_bridge.registers import REGISTERS


def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--host',default='127.0.0.1'); ap.add_argument('--port',type=int,default=1502); sub=ap.add_subparsers(dest='cmd',required=True)
    sub.add_parser('read'); w=sub.add_parser('write'); w.add_argument('address',type=int,choices=[40001,40002]); w.add_argument('value',type=int,choices=[0,1]); args=ap.parse_args()
    c=ModbusTcpClient(ModbusConfig(args.host,args.port,1,2.0))
    try:
        if args.cmd=='read':
            vals=c.read_holding_registers(0,14); print(json.dumps({r.address:v for r,v in zip(REGISTERS,vals)},indent=2,ensure_ascii=False))
        else:
            c.write_single_register(args.address-40001,args.value); print('OK')
    finally: c.close()
if __name__=='__main__': main()
