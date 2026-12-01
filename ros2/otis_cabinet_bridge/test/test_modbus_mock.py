import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from otis_cabinet_bridge.modbus_tcp import (
    ModbusConfig,
    ModbusExceptionResponse,
    ModbusTcpClient,
)
from otis_cabinet_bridge.mock_server import MockModbusServer


def main():
    server = MockModbusServer(host="127.0.0.1", port=0).start()
    _, port = server.address
    c=ModbusTcpClient(ModbusConfig('127.0.0.1',port,1,1.0))
    vals=c.read_holding_registers(0,14); assert len(vals)==14 and vals[0]==0
    c.write_single_register(0,1); time.sleep(1.0); vals=c.read_holding_registers(0,14); assert vals[0]==1 and vals[2]==1
    c.write_single_register(1,1); time.sleep(0.7); vals=c.read_holding_registers(0,14); assert vals[1]==1 and vals[3]==1
    try:
        c.write_single_register(2,1)
        raise AssertionError('expected permission exception')
    except ModbusExceptionResponse as e:
        assert e.exception_code==1
    c.close(); server.stop(); server.state.close(); print('PASS')
if __name__=='__main__': main()
