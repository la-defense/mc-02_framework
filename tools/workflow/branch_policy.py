"""各条线的任务前缀和交付预设；不依赖当前检出的 Git 分支。"""

from typing import NamedTuple


class Target(NamedTuple):
    """真实固件的 CMake 预设、目标名与命令入口。"""

    preset: str
    target: str
    command: str


PREFIX = {"main": "FW", "infantry-chassis": "IC", "infantry-gimbal": "IG",
          "sentry-vision": "SV", "sentry-导航分支": "SN", "Mecanum-Infantry": "MI"}
TARGETS = {
    "Mecanum-Infantry": Target("c-vision", "c-vision", "vehicle/mecanum_robot/board/main.c"),
    "sentry-vision": Target("commission-integrated-vision-rel", "integrated_vision",
                           "application/cmd/vehicle/commissioning_integrated_cmd.c"),
    "sentry-导航分支": Target("commission-navigation-rel", "navigation",
                            "application/cmd/vehicle/commissioning_vehicle_cmd.c"),
}


def canonical(branch: str) -> str:
    """旧标识进视觉线，不能同时代表导航线。"""
    return "sentry-vision" if branch == "sentry" else branch
