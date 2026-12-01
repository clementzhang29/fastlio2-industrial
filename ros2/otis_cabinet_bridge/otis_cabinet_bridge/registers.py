"""Register map from JBG-MODBUS-V2.0."""
from dataclasses import dataclass
from typing import Dict


UAV_TO_CABINET = "uav_to_cabinet"
CABINET_TO_UAV = "cabinet_to_uav"


@dataclass(frozen=True)
class RegisterDef:
    address: int
    offset: int
    name: str
    writable_by_uav: bool = False
    chinese_name: str = ""
    direction: str = CABINET_TO_UAV
    semantics: str = ""


REGISTERS = [
    RegisterDef(
        40001,
        0x0000,
        "uav_landing_prepare_request",
        True,
        "无人机降落准备请求",
        UAV_TO_CABINET,
        "0=未请求；1=请求接驳柜准备降落；0 到 1 的上升沿触发",
    ),
    RegisterDef(
        40002,
        0x0001,
        "uav_unload_complete_notice",
        True,
        "无人机卸货完成通知",
        UAV_TO_CABINET,
        "0=未完成；1=无人机已完成卸货；0 到 1 的上升沿触发",
    ),
    RegisterDef(
        40003,
        0x0002,
        "cabinet_landing_ready",
        False,
        "接驳柜降落就绪",
        CABINET_TO_UAV,
        "0=未就绪；1=降落区域已就绪，可进入末端降落流程",
    ),
    RegisterDef(
        40004,
        0x0003,
        "cabinet_elevator_stock_request",
        False,
        "接驳柜电梯备货请求",
        CABINET_TO_UAV,
        "0=无请求；1=接驳柜请求电梯执行备货",
    ),
    RegisterDef(
        40005,
        0x0004,
        "elevator_allow_release",
        False,
        "电梯允许放货",
        CABINET_TO_UAV,
        "0=不允许；1=电梯允许接驳柜执行放货",
    ),
    RegisterDef(
        40006,
        0x0005,
        "cabinet_release_complete",
        False,
        "接驳柜放货完成",
        CABINET_TO_UAV,
        "0=未完成；1=接驳柜已完成向电梯放货",
    ),
    RegisterDef(
        40007,
        0x0006,
        "elevator_global_reset",
        False,
        "电梯运输完成全局复位",
        CABINET_TO_UAV,
        "0=未触发；1=电梯运输完成并触发全局复位流程",
    ),
    RegisterDef(
        40008,
        0x0007,
        "cabinet_global_reset_complete",
        False,
        "接驳柜全局复位完成",
        CABINET_TO_UAV,
        "0=未完成；1=接驳柜全局复位已完成",
    ),
    RegisterDef(
        40009,
        0x0008,
        "cabinet_safe_standby",
        False,
        "接驳柜安全待机",
        CABINET_TO_UAV,
        "0=非安全待机；1=接驳柜处于安全待机状态",
    ),
    RegisterDef(
        40010,
        0x0009,
        "cabinet_fault_code",
        False,
        "接驳柜故障码",
        CABINET_TO_UAV,
        "0=无故障；非 0 值为柜体定义的故障码",
    ),
    RegisterDef(
        40011,
        0x000A,
        "task_id",
        False,
        "任务号",
        CABINET_TO_UAV,
        "当前任务编号；0 的具体含义由现场协议确认",
    ),
    RegisterDef(
        40012,
        0x000B,
        "elevator_fault",
        False,
        "电梯故障",
        CABINET_TO_UAV,
        "0=电梯无故障；非 0 值表示电梯故障状态或故障码",
    ),
    RegisterDef(
        40013,
        0x000C,
        "cabinet_elevator_fault_ack",
        False,
        "接驳柜接收电梯故障确认",
        CABINET_TO_UAV,
        "0=未确认；1=接驳柜已接收电梯故障信息",
    ),
    RegisterDef(
        40014,
        0x000D,
        "cabinet_last_command_ack",
        False,
        "接驳柜最近指令确认",
        CABINET_TO_UAV,
        "最近一次接驳柜指令处理状态，取值含义由柜体协议定义",
    ),
]

BY_ADDRESS: Dict[int, RegisterDef] = {r.address: r for r in REGISTERS}
BY_NAME: Dict[str, RegisterDef] = {r.name: r for r in REGISTERS}
