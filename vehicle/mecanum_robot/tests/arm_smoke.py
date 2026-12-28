"""用 Unicorn 执行实际 F407 的复位向量与收发路径；模拟寄存器，不连接板卡。

用法：python arm_smoke.py path/to/c-observe.elf path/to/c-vision.elf
需要 unicorn 2.1、pyelftools，同目录需有对应 BIN。只检验软件，不模拟机械响应和总线时序。
"""
from pathlib import Path
from struct import pack, unpack
import math
import sys

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_MCLASS, UC_MODE_THUMB
from unicorn import UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.arm_const import (UC_CPU_ARM_CORTEX_M4, UC_ARM_REG_SP, UC_ARM_REG_LR,
                               UC_ARM_REG_R0, UC_ARM_REG_PC, UC_ARM_REG_FPEXC)

FLASH, SRAM, RETURN = 0x08000000, 0x20000000, 0x080ff800
RCC, TIM2, SPI = 0x40023800, 0x40000000, 0x40013000
UART1, UART3, GPIOA, GPIOB = 0x40011000, 0x40004800, 0x40020000, 0x40020400
IWDG, USB = 0x40003000, 0x50000000
CAN = (0x40006400, 0x40006800)


def require(ok, message):
    """优化模式下也保留全部验证。"""
    if not ok:
        raise RuntimeError(message)


def crc16(data):
    """逐位核对线上帧，独立于固件的查表代码。"""
    crc = 0xffff
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8408 if crc & 1 else 0)
    return crc


class Board:
    """模拟启动所需的少量 F407 响应。受测代码仍从 BIN 执行，符号只用于定位入口和变量。"""
    def __init__(self, path):
        self.arm = u = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        with path.open("rb") as f:
            elf = ELFFile(f)
            self.symbols = {s.name: s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols()}
            self.main_size = elf.get_section_by_name(".symtab").get_symbol_by_name("main")[0]["st_size"]
        for base, length in ((FLASH, 1 << 20), (SRAM, 128 << 10), (0x40000000, 0x30000),
                             (USB, 0x40000), (0x1fff7000, 4096), (0xe000e000, 4096)):
            u.mem_map(base, length)
        data = path.with_suffix(".bin").read_bytes()
        u.mem_write(FLASH, data)
        sp, pc = unpack("<II", data[:8])
        require(sp == 0x20020000 and pc == self.symbols["Reset_Handler"], "错误的复位入口")
        u.reg_write(UC_ARM_REG_SP, sp)
        u.reg_write(UC_ARM_REG_FPEXC, 1 << 30)
        self.chips = [bytearray(256), bytearray(256)]
        self.chips[0][0], self.chips[1][0] = 0x1e, 0x0f
        self.chip = self.reg = None
        self.reply = self.micros = self.t = 0
        self.tx = []
        self.ack = True
        self.bus_off = 0
        self.write(GPIOA+16, 1)  # KEY 未按下。
        # 模拟全速 DWC2 控制器标识和复位结束；不声称已连接真实 USB 主机。
        self.write(USB+0x40, 0x4f54281a)
        self.write(USB+0x48, (1 << 8) | (3 << 10))
        self.write(USB+0x4c, 320 << 16)
        self.write(SPI+8, 3)     # SPI 的收发寄存器随时可用。
        for port in CAN:
            self.write(port+8, 7 << 26)
        for addr in (USB+0x10, RCC, RCC+8, TIM2+0x24, SPI+12, CAN[0]+4, CAN[1]+4, CAN[0]+8, CAN[1]+8):
            u.hook_add(UC_HOOK_MEM_READ, self.on_read, begin=addr, end=addr)
        # 两条 CAN 的六个邮箱都监听，防止非预期帧从未用的邮箱漏过。
        tx_regs = [port+0x180+16*slot for port in CAN for slot in range(3)]
        for addr in (GPIOA+24, GPIOB+24, SPI+12, *tx_regs):
            u.hook_add(UC_HOOK_MEM_WRITE, self.on_write, begin=addr, end=addr)
        main = self.symbols["main"] & ~1
        code = bytes(u.mem_read(main, self.main_size))
        waits = [i for i in range(0, len(code), 2) if code[i:i+2] == b"\x30\xbf"]
        require(len(waits) == 1, "主循环等待点不唯一")
        self.wfi = main + waits[0]
        self.execute(pc, self.wfi, 2500000)
        require((self.read(GPIOA+0x24) >> 12) & 255 == 0xaa, "PA11/PA12 没有切到 AF10")
        require((self.read(GPIOA+0x24) >> 4) & 15 == 7, "PA9 日志口被覆盖")
        require(self.read(RCC+0x34) & (1 << 7) and self.read(RCC+4) >> 24 & 15 == 7, "PLLQ/OTGFSEN")
        require(self.read(USB+0x38) & (1 << 21) and not self.read(USB+0x804) & 2, "USB 连接与 VBUS 配置")
        require(self.read(USB+0x18) & (1 << 12) and self.read(USB+8) & 1, "USB 复位或全局中断未打开")
        require(self.read(self.symbols["SystemCoreClock"]) == 168000000, "时钟树")
        require(self.read(UART3+8) == 420 and self.read(UART3+12) & 0x1600 == 0x1400, "DBUS 8E1")
        require(self.read(CAN[0]+0x1c) == self.read(CAN[1]+0x1c) == 0x290002, "bxCAN 位时序")
        require(self.read(CAN[0]+0x21c) == 0x4001, "两个接收滤波器")
        require(self.read(0x40013c00) & 0x30 == 0x30, "两组惯性数据就绪中断")
        require(not self.tx, "启动期间不应发送")
        self.car = self.symbols["vehicle"]
        self.joint = "Transmit" in self.symbols
        print(path.name, "boot, 168 MHz, two CAN timings, DBUS, SPI ID/readback, EXTI, USB FS: PASS")

    def read(self, address):
        return unpack("<I", self.arm.mem_read(address, 4))[0]

    def write(self, address, value):
        self.arm.mem_write(address, pack("<I", value & 0xffffffff))

    def on_read(self, cpu, _kind, address, _size, _value, _context):
        """模拟晶振锁定、初始化确认、定时器走时和 SPI 的回读值。"""
        word = self.read(address)
        if address == USB+0x10:
            self.write(address, 1 << 31)  # AHB 空闲；CSRST 和两个 FIFO 清空位已自动清零。
        elif address == RCC:
            self.write(address, word | ((word & 0x01010000) << 1))
        elif address == RCC+8:
            self.write(address, (word & ~12) | ((word & 3) << 2))
        elif address == TIM2+0x24:
            self.micros += 4
            self.write(address, self.micros)
        elif address == SPI+12:
            self.write(address, self.reply)
        elif address in (CAN[0]+8, CAN[1]+8):
            # TSR 写 1 清除指定完成标志，不会写坏其他邮箱的只读 TME 位。
            # 切换完成位模拟上一次发送成功或报错，不模拟物理 ACK 时序。
            self.write(address, (7 << 26) | (0x30303 if self.ack else 0x90909))
        else:
            self.write(address, self.read(address-4) & 1)

    def on_write(self, cpu, _kind, address, _size, value, _context):
        """保存片选到释放之间的读写；收到邮箱的 TXRQ 时按实发字节记一帧。"""
        if address in (GPIOA+24, GPIOB+24):
            pin = 16 if address == GPIOA+24 else 1
            if value & (pin << 16):
                self.chip = int(address == GPIOB+24)
                self.reg = None
            if value & pin:
                self.chip = None
        elif address == SPI+12:
            require(self.chip is not None, "片选未拉低")
            if self.reg is None:
                self.reg, self.reading = value & 127, value & 128
                self.dummy = self.chip == 0 and self.reading
            elif self.dummy:
                self.dummy = False
            elif self.reading:
                self.reply = self.chips[self.chip][self.reg]
                self.reg += 1
            else:
                self.chips[self.chip][self.reg] = value
        elif value & 1:
            bus = 2 if address >= CAN[1] else 1
            payload = bytes(cpu.mem_read(address+8, 8))
            require(self.read(address+4) == 8 and value & 7 == 1, "不是标准数据帧")
            self.tx.append((bus, value >> 21, unpack(">hhhh", payload)))

    def execute(self, pc, stop, limit=200000):
        try:
            self.arm.emu_start(pc | 1, stop, count=limit)
        except Exception as error:
            raise RuntimeError(f"PC={self.arm.reg_read(UC_ARM_REG_PC):#x}, 入口={pc:#x}: {error}") from error
        require(self.arm.reg_read(UC_ARM_REG_PC) == stop, f"执行超时 {self.arm.reg_read(UC_ARM_REG_PC):#x}")

    def call(self, name, *args):
        """按 ARM 调用约定调用固件入口；中断在两次前台执行之间人工注入。"""
        sp = 0x2001ff80
        self.arm.reg_write(UC_ARM_REG_SP, sp)
        self.arm.reg_write(UC_ARM_REG_LR, RETURN | 1)
        for i, value in enumerate(args):
            if i < 4:
                self.arm.reg_write(UC_ARM_REG_R0+i, int(value))
            else:
                self.write(sp+4*(i-4), value)
        self.execute(self.symbols[name], RETURN)
        return self.arm.reg_read(UC_ARM_REG_R0)

    def receive_can(self, bus, identifier, angle):
        """注入标准 CAN 帧。FIFO 标志由中断处理后释放。"""
        port = CAN[bus-1]
        self.write(port+12, 1)
        self.write(port+0x1b0, identifier << 21)
        self.write(port+0x1b4, 8)
        self.arm.mem_write(port+0x1b8, pack(">HhhBB", angle % 8192, 0, 0, 30, 0))
        self.call(f"CAN{bus}_RX0_IRQHandler")

    def dr16(self, switches, inputs):
        """模拟每个 RXNE 字节和最后一个 IDLE 事件，顺序为右横、右竖、左横、左竖。"""
        data = sum((1024+v) << (j*11) for j, v in enumerate(inputs))
        data |= (switches[0] << 46) | (switches[1] << 44) | (1024 << 128)
        for byte in data.to_bytes(18, "little"):
            self.write(UART3, 1 << 5)
            self.write(UART3+4, byte)
            self.call("USART3_IRQHandler")
        self.write(UART3, 1 << 4)
        self.call("USART3_IRQHandler")
        self.write(UART3, 0)

    def read_uart(self):
        """外壳 UART2 是芯片 USART1；逐字节执行 TXE 中断，不能直接读格式化缓冲区。"""
        line = bytearray()
        self.write(UART1, 1 << 7)
        while self.read(UART1+12) & (1 << 7):
            self.call("USART1_IRQHandler")
            line.append(self.read(UART1+4) & 255)
            require(len(line) < 512, "串口中断未在行尾停止")
        require(line.endswith(b"\r\n"), "没有收到完整的诊断行")
        return line.decode("ascii").strip()

    def check_loop(self):
        """从复位路径继续执行看门狗和真实主循环，每次 WFI 时注入一次毫秒中断。"""
        u = self.arm
        wfi = self.wfi
        require(self.read(IWDG) == 0xaaaa and self.read(IWDG+8) == 99, "看门狗未装载")
        require(self.read(UART1+8) == 729, "日志串口分频不符")
        self.chips[0][18:24] = pack("<hhh", 0, 0, 5461)
        self.write(GPIOA+16, 1)
        origin = self.micros
        for ms in range(1, 601):
            # 中断之间保留编译器存放在寄存器里的主循环状态。传感器只注入原始数据。
            saved = u.context_save()
            self.call("SysTick_Handler")
            if not ms % 2:
                self.call("EXTI4_IRQHandler")
                self.call("EXTI9_5_IRQHandler")
            if ms <= 400 and ms % 14 == 1:
                self.dr16((2,2), (0,0,0,0))
            if 200 < ms <= 400 and ms % 4 == 1:
                for i, motor in enumerate((2,1,3,4,5,6)):
                    self.receive_can(1 if i < 5 else 2, 0x200+motor, 100+i)
            u.context_restore(saved)
            self.micros = origin + 1000*ms
            self.write(IWDG, 0)
            self.execute(wfi+2, wfi)
            require(self.read(IWDG) == (0 if ms % 2 else 0xaaaa), "喂狗与 2 ms 周期不符")
            if ms % 200:
                continue
            saved = u.context_save()
            line = self.read_uart()
            u.context_restore(saved)
            print("simulated UART:", line)
            tag, stamp, *fields = line.split()
            values = dict(pair.split("=", 1) for pair in fields)
            require(tag == ("VISION" if self.joint else "OBS") and int(stamp) == ms, "固件或时间戳不符")
            expected = {"MODE":"LOCK", "READY":"0", "USB":"0", "SRC":"-", "BUS":"3", "IMU":"1", "SW":"22",
                        "RC":"1" if ms <= 400 else "0", "WHY":"OK" if ms <= 400 else "RC",
                        "RX":"03F" if ms == 400 else "000", "I":"0,0,0,0,0,0",
                        "DROP":"0", "TXERR":"0", "LATE":"0"}
            for k, v in expected.items():
                require(values.get(k) == v, f"{ms} ms: {k} 应为 {v}")
            if ms == 400:
                require(values["ECD"] == "100,101,102,103,104,105,-,-,-", "接线顺序或只读反馈有误")
        require(not self.tx, "上电未标定时不准有控制帧")
        print("main: SysTick, 2 ms watchdog, UART TXE, bare board -> six motors -> signal loss: PASS")

    def tick(self, ecd, switches=(2,2), inputs=(0,0,0,0), key=False, radio=True):
        self.t += 4
        self.write(self.symbols["ticks"], self.t)
        if self.t % 12 == 4 or key:
            for i, motor in enumerate((2,1,3,4,5,6,1,4,7)):
                self.receive_can(1 if i < 5 else 2, 0x200 + motor, ecd[i])
        if radio and self.t % 16 == 4:
            self.dr16(switches, inputs)
        self.write(GPIOA+16, int(not key))
        self.call("EXTI4_IRQHandler")
        self.call("EXTI9_5_IRQHandler")
        self.call("PollImu", self.car)
        buses = self.call("BoardReceive", self.car)
        require(buses == (3 ^ self.bus_off), "模拟总线状态与错误寄存器不符")
        self.call("InfantryStep", self.car, self.t, buses, key, self.joint)
        if self.joint:
            self.call("Transmit", self.car)

    def check_motion(self):
        """手动移动量只由模拟编码器注入，核对 0x200、0x1FE 和停机尾帧。"""
        ecd = [0]*9
        self.chips[0][18:24] = pack("<hhh", 0, 0, 5461)

        def wait(duration, **options):
            for _ in range(duration // 4):
                self.tick(ecd, **options)

        def tap():
            wait(96, key=True)
            wait(32)

        def pose(yaw, pitch):
            prev_y, prev_p = ecd[4] * 360 / 8192, -ecd[5] * 360 / 8192
            for i in range(1,251):
                p = prev_p+(pitch-prev_p)*i/250
                ecd[4] = round((prev_y+(yaw-prev_y)*i/250)*8192/360)
                ecd[5] = round(-p*8192/360)
                s, c = math.sin(math.radians(p)), math.cos(math.radians(p))
                self.chips[0][18:24] = pack("<hhh", 0, round(5461*s), round(5461*c))
                rate = [pitch-prev_p, (yaw-prev_y)*s, (yaw-prev_y)*c]
                self.chips[1][2:8] = pack("<hhh", *(round(v*32768/2000) for v in rate))
                self.tick(ecd)
            self.chips[1][2:8] = bytes(6)
            wait(900)
            tap()

        wait(800)
        wait(1100, key=True)
        wait(60)
        for i, sign in enumerate((1,-1,1,-1)):
            for _ in range(90):
                ecd[i] += sign * 200
                self.tick(ecd)
        wait(400)
        tap()
        wait(780)
        tap()
        pose(20,12)
        pose(-18,-9)
        pose(0,0)
        wait(1100)
        require(not self.tx, "手动标定期间不允许发送")
        wait(1120, switches=(3,3))
        wait(160, switches=(3,3), inputs=(0,530,-340,305))
        if not self.joint:
            require(not self.tx, "只读版不能驱动")
            print("observe: no TX through manual sequences: PASS")
            return
        require(len(self.tx) > 30, f"联调版未使能，已捕获 {len(self.tx)} 帧")
        for bus, identifier, values in self.tx:
            if identifier == 0x200:
                require(bus == 1 and max(map(abs, values)) <= 1800, "轮帧错误")
            else:
                require(identifier == 0x1fe and max(map(abs, values)) <= 2400, "非法控制帧")
                require(all(v == 0 for i,v in enumerate(values) if i != bus-1), "云台槽位错")
        wheels, yaw, p = (entry[2] for entry in self.tx[-3:])
        require(wheels[0]<0<wheels[1] and wheels[3]<0<wheels[2] and yaw[0]>0>p[1], "轮轴方向错")
        print("last current slots", self.tx[-3:])
        wait(72, radio=False)
        require(all(not any(x[2]) for x in self.tx[-9:]), "断联没有发零")
        wait(100, radio=False)
        old = len(self.tx)
        wait(1200, switches=(3,3), inputs=(0,530,-340,305))
        require(len(self.tx) == old, "断联恢复后旧档位自动重新使能")
        wait(1100)
        wait(1100, switches=(3,2))
        wait(120, switches=(3,2), inputs=(0,450,0,0))
        require(len(self.tx) > old and self.tx[-1][0:2] == (1,0x200) and any(self.tx[-1][2]),
                "重新人工使能底盘失败")
        require(all(e[0:2] == (1,0x200) for e in self.tx[old:]), "底盘档误发云台帧")
        self.ack = False
        old = len(self.tx)
        wait(120, switches=(3,2), inputs=(0,450,0,0))
        require(len(self.tx) > old and all(not any(e[2]) for e in self.tx[old:]), "发送报错未清零")
        self.ack = True
        count = len(self.tx)
        wait(1200, switches=(3,2), inputs=(0,450,0,0))
        require(len(self.tx) == count, "总线恢复后未经使能即发送")
        # 让 CAN2 单独离线。CAN1 的四轮与 Yaw 应当收到关断帧，不能让坏总线拖住好总线。
        wait(1100)
        wait(1120, switches=(3,3))
        wait(120, switches=(3,3), inputs=(0,440,-320,300))
        require(len(self.tx) > count and all(any(e[2]) for e in self.tx[-3:]), "未重新进入双轴联调")
        count = len(self.tx)
        self.bus_off = 2
        self.write(CAN[1]+0x18, 1 << 2)
        wait(120, switches=(3,3), inputs=(0,440,-320,300))
        tail = self.tx[count:]
        require(len(tail) == 24 and {e[:2] for e in tail} == {(1,0x200),(1,0x1fe)} and
                all(not any(e[2]) for e in tail), "CAN2 故障时，CAN1 未单独发零")
        self.bus_off = 0
        self.write(CAN[1]+0x18, 0)
        count = len(self.tx)
        wait(1200, switches=(3,3))
        require(len(self.tx) == count, "CAN2 恢复后旧档位自动重启")
        print("manual calibration, all six mailboxes, radio loss, base mode, TX errors, CAN2 bus-off, no-auto-rearm: PASS", count)

        # 在真实 ARM 解帧入口注入字节，不在此处模拟 USB 电气层或主机。
        scratch = SRAM+0x12000

        def inject(mode):
            data = pack("<2sB6f", b"SP", mode, 0.06, 0, 0, -0.04, 0, 0)
            self.arm.mem_write(scratch, data+pack("<H", crc16(data)))
            self.call("InfantryVisionInput", self.car, scratch, 29, self.t, self.t)

        def status(mode):
            require(self.call("InfantryVisionStatus", self.car, self.t, scratch), "没有 SP 状态")
            data = bytes(self.arm.mem_read(scratch, 43))
            require(data[:3] == b"SP"+bytes([mode]) and crc16(data[:41]) == unpack("<H", data[41:])[0],
                    "SP 模式或 CRC 错误")

        wait(1150)
        self.call("InfantryVisionLink", self.car, 1)
        inject(0)
        status(0)
        wait(360, switches=(2,3))
        status(1)
        inject(1)
        wait(32, switches=(2,3))
        active = self.tx[count:]
        require(len(active) > 10 and {e[:2] for e in active} == {(1,0x1fe),(2,0x1fe)},
                "仅云台时出现非轴组输出")
        require(active[-2][2][0] > 0 > active[-1][2][1], "视觉偏航或俯仰电流方向错误")
        wait(32, switches=(2,3))
        require(all(not any(e[2]) for e in self.tx[-4:]), "过期视觉目标未撤销")
        inject(1)
        wait(24, switches=(2,3))
        inject(0)
        wait(8, switches=(2,3))
        require(all(not any(e[2]) for e in self.tx[-4:]), "中立帧未立即终止跟踪")
        wait(96)
        status(0)
        count = len(self.tx)
        wait(380, switches=(1,1))
        status(1)
        require(len(self.tx)>count and self.tx[-3][:2] == (1,0x200) and any(self.tx[-3][2]),
                "双上没有进入受限自旋")
        wait(120)
        require(all(not any(e[2]) for e in self.tx[-36:]), "双下未清除原有三组")
        print("ARM SP: IDLE, gimbal only, 29/43B, axis slots, timeout, neutral, spin, stop: PASS")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        raise SystemExit("请给出至少一份带同名 BIN 的 ELF")
    for arg in sys.argv[1:]:
        Board(Path(arg)).check_loop()
        Board(Path(arg)).check_motion()
