#!/usr/bin/env python3
"""从当前工作树生成 CAT_BSP 的离线架构索引。运行目录不限。"""

from __future__ import annotations

import argparse
import json
import math
import re
import subprocess
from collections import Counter, defaultdict
from html import escape as svg_escape
from pathlib import Path
from unicodedata import east_asian_width


ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / "Assets/Architecture"
ALGORITHM_LAYER = "Middleware/Algorithm"
SOURCES = {".c", ".cpp", ".h", ".hpp"}
HEADERS = {".h", ".hpp"}
DOC_PATHS = {
    "Application": "modules/system_and_apps.md",
    "Task": "modules/system_and_apps.md",
    "Device": "modules/devices.md",
    ALGORITHM_LAYER: "modules/algorithms.md",
    "System": "modules/system_and_apps.md",
    "BSP": "modules/bsp.md",
}
# 分类依据设计规范。模块发现只使用实际目录；新路径需要明确分类。
CATEGORY_RULES = {
    "控制与安全滤波": r"PID|ADRC|ESO|DOB|SMC|LQR|MPC|CBF|Fuzzy",
    "状态估计与信号滤波": r"Filter/[^/]+|RLS",
    "轨迹、策略与辨识": r"Trajectory|Slope|Policy|SysID",
    "数学内核与通用容器": r"Matrix|Quaternion|Complex|Basic|FSM|Queue|Pulse|QP",
}


def read(path: str | Path) -> str:
    return (ROOT / path).read_text(encoding="utf-8")


def required(pattern: str, source: str, label: str) -> str:
    match = re.search(pattern, source, re.MULTILINE)
    if not match:
        raise ValueError(f"无法解析{label}，请核对来源格式：{pattern}")
    return match[1]


def without_comments(source: str) -> str:
    # 保留字面量和原始行号，使 include 证据能直接定位到工作树。
    pattern = r"""("(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*')|//[^\n]*|/\*[\s\S]*?\*/"""
    return re.sub(pattern, lambda m: m[0] if m[1] else " " + "\n" * m[0].count("\n"), source)


def without_directives(source: str) -> str:
    return re.sub(r"(?m)^[ \t]*#[^\n]*", "", source.replace("\\\n", " "))


def module_key(path: Path) -> str:
    parts = path.relative_to("User_File").parts
    if parts[0] == "Task":
        return "Task/" + path.stem  # 公共声明单独归档，不伪造对八个实现的引用。
    if parts[:2] == ("Device", "Onboard"):
        return "/".join(parts[:3])  # 加速度计及陀螺仪子驱动归属同一板载器件。
    return "/".join(parts[:-1])


def header_api(source: str) -> tuple[list[str], list[str]]:
    """读取工程头文件的类型与公开声明。忽略定义体、类私有区及类外重复实现。"""
    source = without_directives(source)
    scopes = [("scope", True)]
    types: set[str] = set()
    declarations: set[str] = set()
    offset = 0
    anonymous_typedef = False
    for token in re.finditer(r'[{};]|\b(?:public|protected|private)\s*:', source):
        fragment = " ".join(source[offset:token.start()].split())
        offset = token.end()
        delimiter = token[0]
        kind, visible = scopes[-1]
        if delimiter.endswith(":"):
            if kind == "class":
                scopes[-1] = (kind, delimiter.startswith("public"))
            continue
        if delimiter == "}":
            if len(scopes) > 1:
                closed, _ = scopes.pop()
                anonymous_typedef = closed == "typedef"
            continue
        if delimiter == ";" and anonymous_typedef:
            if visible and re.fullmatch(r"\w+", fragment):
                types.add(fragment)
            anonymous_typedef = False
        if kind == "body" or not visible:
            if delimiter == "{":
                scopes.append(("body", False))
            continue
        if delimiter == "{":
            type_decl = re.search(
                r"(?:^|>\s*|\btypedef\s+)(class|struct|enum|namespace)\s*(\w+)?"
                r"(?:\s*:\s*[\w :,<>]+)?$", fragment
            )
            if type_decl:
                declaration_kind, name = type_decl.groups()
                if name:
                    types.add(name)
                if not name and fragment.startswith("typedef"):
                    scopes.append(("typedef", True))
                else:
                    scopes.append(("class" if declaration_kind == "class" else "scope",
                                   declaration_kind != "class"))
                continue
            if fragment == 'extern "C"':
                scopes.append(("scope", True))
                continue
            scopes.append(("body", False))
        if not re.search(r"\w|\]", fragment) or "(" not in fragment:
            continue
        before_args = fragment.split("(", 1)[0]
        callback = re.match(r"typedef\s+.+?\(\s*\*\s*(\w+)\s*\)", fragment)
        if callback:
            types.add(callback[1])
            continue
        if (before_args.endswith(("static_assert", "__attribute__"))
                or re.search(r"(?:\w|>)::(?:\w+|operator\S*)$", before_args)
                or "=" in before_args.rsplit(">", 1)[-1]):
            continue
        if re.search(r"\)\s*(?:const\s*)?(?:noexcept\s*)?(?:=\s*0)?$", fragment):
            declarations.add(fragment + (";" if delimiter == ";" else ""))
    return sorted(types), sorted(declarations)


def algorithm_category(key: str) -> str:
    relative = key.removeprefix(ALGORITHM_LAYER + "/")
    for label, rule in CATEGORY_RULES.items():
        if re.fullmatch(rule, relative):
            return label
    raise ValueError(f"源码出现尚未分类的算法目录：{relative}")


def module_graph() -> tuple[list[dict], list[dict]]:
    files = sorted(p.relative_to(ROOT) for p in (ROOT / "User_File").rglob("*")
                   if p.is_file() and p.suffix in SOURCES)
    grouped: dict[str, list[Path]] = defaultdict(list)
    by_filename: dict[str, list[Path]] = defaultdict(list)
    content = {p: without_comments(read(p)) for p in files}
    for path in files:
        grouped[module_key(path)].append(path)
        if path.suffix in HEADERS:
            by_filename[path.name].append(path)

    modules = []
    dependencies: dict[tuple[str, str], list[dict]] = defaultdict(list)
    for key, members in sorted(grouped.items()):
        layer = ALGORITHM_LAYER if key.startswith(ALGORITHM_LAYER + "/") else key.split("/")[0]
        headers = [p for p in members if p.suffix in HEADERS]
        exports = {}
        for path in headers:
            types, functions = header_api(content[path])
            exports[path.as_posix()] = {"symbols": types, "signatures": functions}
        has_code = any(without_directives(content[p]).strip()
                       for p in members if p.suffix not in HEADERS)
        has_template = any(re.search(r"\btemplate\s*<", content[p]) for p in headers)
        form = "Compiled" if has_code else ("Template" if has_template else "Header")
        modules.append({
            "id": key, "layer": layer, "name": key.rsplit("/", 1)[-1],
            "files": [p.as_posix() for p in members], "headers": [p.as_posix() for p in headers],
            "form": form, "category": algorithm_category(key) if layer == ALGORITHM_LAYER else "",
            "doc": "docs/" + DOC_PATHS[layer], "header_api": exports,
            "symbols": sorted({s for api in exports.values() for s in api["symbols"]}),
            "signatures": sorted({s for api in exports.values() for s in api["signatures"]}),
        })
        for path in members:
            for line, text in enumerate(content[path].splitlines(), 1):
                match = re.match(r'\s*#\s*include\s*"([^"]+)"', text)
                if not match:
                    continue
                include = match[1]
                local = (ROOT / path.parent / include).resolve()
                target = local.relative_to(ROOT) if local.is_relative_to(ROOT) else None
                if target not in content:
                    matches = [p for p in by_filename[Path(include).name]
                               if p.as_posix().endswith("/" + include)]
                    if not matches:  # HAL、CubeMX 与 RTOS 位于本图边界之外。
                        continue
                    if len(matches) > 1:
                        raise ValueError(f"{path}:{line} 的 {include} 对应多个用户头文件")
                    target = matches[0]
                other = module_key(target)
                if key != other:
                    dependencies[key, other].append({"file": path.as_posix(), "line": line, "include": include})
    edges = [{"source": src, "target": dst, "evidence": evidence}
             for (src, dst), evidence in sorted(dependencies.items())]
    return modules, edges


def rtos_tasks() -> tuple[list[dict], dict]:
    source = without_comments(read("Core/Src/freertos.c"))
    attributes = dict(re.findall(r"osThreadAttr_t\s+(\w+)\s*=\s*\{([^{}]*)\}", source))
    task_sources = {p: without_comments(read(p)) for p in sorted((ROOT / "User_File/Task").glob("*.cpp"))}
    frequency = int(required(r"#define\s+configTICK_RATE_HZ\s+\(\(\w+\)(\d+)",
                             read("Core/Inc/FreeRTOSConfig.h"), "内核节拍"))
    period = int(required(r"#define\s+SYS_HEALTH_PERIOD_MS\s+(\d+)",
                          read("User_File/System/Health/sys_health.h"), "健康采样周期"))
    ioc = read("H7_BSP.ioc")
    timer = without_comments(read("Core/Src/tim.c"))
    timer_clock = int(required(r"^RCC\.Tim1OutputFreq_Value=(\d+)", ioc, "APB1 定时器时钟"))
    divisors = [int(required(r"htim4\.Init\." + field + r"\s*=\s*(\d+)\s*-\s*1\s*;",
                             timer, f"TIM4 的 {field}")) for field in ("Prescaler", "Period")]
    control_hz = timer_clock / math.prod(divisors)
    # 每条说明绑定实际调用。若关键路径变化，要求重新确认描述，避免沿用旧职责。
    descriptions = {
        "BMI088_Service_Transfer": ("SPI 线程标志", "续传 FIFO，解算并发布姿态。", False),
        "BSP_CAN_SendAsync": ("提交事件，{ms:g} ms 超时",
                             "恢复总线并发送异步与周期帧。", False),
        "SYS_Control.Begin(": (f"TIM4 标志，{control_hz:g} Hz", "门控运动、步进激励并采样。", False),
        "SYS_Status.Update(": (f"{period} ms 绝对周期", "更新健康快照与声光提示。", False),
        "Pulse_Dispatch(": ("{period_ms} ms 绝对周期", "分发板载与用户周期回调。", False),
        "SYS_Transport.Service(": ("每轮延时 {ms:g} ms", "处理命令并发送姿态遥测。", False),
        "Sys_Storage_Run_Background(": ("空闲延时 5 拍，导出延时 1 拍", "刷写日志并管理导出。", False),
    }
    tasks = []
    for entry, attr in re.findall(r"osThreadNew\(\s*(\w+)\s*,\s*[^,]+,\s*&(\w+)\s*\)", source):
        [(path, impl)] = [(p, body) for p, body in task_sources.items()
                          if re.search(r'\bvoid\s+' + re.escape(entry) + r"\s*\([^)]*\)\s*\{", body)]
        item = attributes[attr]
        expression = required(r"\.stack_size\s*=\s*([^,}]+)", item, "栈大小").strip()
        if not re.fullmatch(r"\d+(?:\s*\*\s*\d+)*", expression):
            raise ValueError(f"未知栈字节表达式：{expression}")
        labels = [value for anchor, value in descriptions.items() if anchor in impl]
        if entry == "Control_Task":
            service = without_comments(read("User_File/System/Control/sys_control.cpp"))
            if "SYS_Control.End(" not in impl or not all(token in service for token in
                    ("osThreadFlagsWait(", "Sys_Safety_Update_Motion(", "SYS_SysID.Step_1kHz(",
                     "SYS_Blackbox.Sample_1kHz(", "Sys_Profile_End(")):
                raise ValueError("请核对控制周期的唤醒、运动许可、辨识、记录与计时")
        if not labels and re.search(r"for\s*\(;;\)\s*\{\s*osThreadFlagsWait\([^;]+;\s*\}", impl):
            labels = [("无限等待应用线程标志", "预留惯导入口。", True)]
        if len(labels) != 1:
            raise ValueError(f"请核对任务 {entry} 的实际职责与触发条件")
        trigger, duty, reserved = labels[0]
        if "{period_ms}" in trigger:
            ms = required(r"period\.Init\(\s*(\d+)[Uu]?\s*\)", impl, "板级服务周期")
            trigger = trigger.format(period_ms=ms)
        if "{ms:g}" in trigger:
            ticks = required(r"(?:osDelay\(\s*|osFlagsWaitAny,\s*|(?:xLastWakeTime\s*\+=|period_ticks\s*=)\s*)(\d+)[Uu]?\s*[);]",
                             impl, f"{entry} 的等待节拍")
            trigger = trigger.format(ms=1000 * int(ticks) / frequency)
        tasks.append({
            "name": required(r'\.name\s*=\s*"([^"]+)"', item, "任务名"),
            "entry": entry, "priority": required(r"\.priority\s*=\s*(?:\(\w+\)\s*)?(\w+)", item, "任务优先级"),
            "stack_expression": expression, "stack_bytes": math.prod(map(int, expression.split("*"))),
            "file": path.relative_to(ROOT).as_posix(), "trigger": trigger, "duty": duty, "reserved": reserved,
            "wait_calls": [re.sub(r"\s+", " ", s) for s in
                           re.findall(r"\b(?:osThreadFlagsWait|osDelayUntil|osDelay|osThreadExit)\([^;]*\)", impl)],
        })
    imu = without_comments(read("User_File/System/IMU/sys_imu.cpp"))
    gyro_period = float(required(r"config\.Gyro_D_T\s*=\s*([\d.eE+-]+)f\s*;", imu, "VQF 陀螺仪名义周期"))
    if not math.isfinite(gyro_period) or gyro_period <= 0:
        raise ValueError("VQF 的陀螺仪名义周期必须是有限正数")
    timing = {"kernel_tick_hz": frequency, "control_hz": control_hz, "gyro_period_s": gyro_period}
    return sorted(tasks, key=lambda t: t["name"]), timing


def interrupts() -> list[dict]:
    irqs = {}
    ioc = "H7_BSP.ioc"
    for line, text in enumerate(read(ioc).splitlines(), 1):
        match = re.match(r"NVIC\.(\w+_IRQn)=true\\:(\d+)\\:(\d+)", text)
        if match:
            name, priority, sub = match.groups()
            irqs[name] = {"name": name, "priority": int(priority), "subpriority": int(sub),
                          "sources": [f"{ioc}:{line}"]}
    conf = read("Core/Inc/stm32h7xx_hal_conf.h")
    tick = int(required(r"#define\s+TICK_INT_PRIORITY\s+\((\d+)", conf, "HAL tick 优先级"))
    paths = sorted((ROOT / "Core/Src").glob("*.c")) + sorted((ROOT / "USB_DEVICE/Target").glob("*.c"))
    for path in paths:
        for line, text in enumerate(without_comments(read(path)).splitlines(), 1):
            match = re.search(r"HAL_NVIC_SetPriority\(\s*(\w+_IRQn)\s*,\s*(\w+)\s*,\s*(\d+)", text)
            if match:
                name, level, sub = match.groups()
                origin = f"{path.relative_to(ROOT).as_posix()}:{line}"
                priority = tick if level == "TickPriority" else int(level)
                record = irqs.setdefault(name, {"name": name, "priority": priority,
                                                 "subpriority": int(sub), "sources": []})
                if (priority, int(sub)) != (record["priority"], record["subpriority"]):
                    raise ValueError(f"中断 {name} 的 .ioc 与 {origin} 优先级不一致")
                record["sources"].append(origin)
    return sorted(irqs.values(), key=lambda irq: (irq["priority"], irq["name"]))


def memory_layout() -> tuple[list[dict], dict, dict, dict]:
    linker = without_comments(read("User_Config/Linker/h7_memory.ld"))
    memory = required(r"\bMEMORY\s*\{([^}]+)\}", linker, "MEMORY 区块")
    regions = {}
    for name, rights, base, length, unit in re.findall(
        r"(\w+)\s*\((\w+)\)\s*:\s*ORIGIN\s*=\s*(0x\w+)\s*,\s*LENGTH\s*=\s*(\d+)([KkMm]?)", memory
    ):
        size = int(length) * {"": 1, "K": 1024, "M": 1024**2}[unit.upper()]
        regions[name] = {"name": name, "permissions": rights, "origin": f"0x{int(base, 0):08X}",
                         "length": size, "sections": []}
    placements = {}
    for section, options, body, region, load in re.findall(
        r"(?m)^\s*(\.[\w.]+)\s*(?:ORIGIN\(\w+\)\s*)?(\([^)]*\))?\s*:[^{]*\{([^{}]*)\}\s*>\s*(\w+)"
        r"(?:\s+AT\s*>\s*(\w+))?", linker
    ):
        regions[region]["sections"].append(section)
        placements[section] = {"region": region, "load_region": load or None,
                               "noload": "NOLOAD" in options,
                               "alignments": sorted(set(map(int, re.findall(r"\.\s*=\s*ALIGN\((\d+)\)", body))))}
    patch = read("User_Config/FreeRTOS_Patch/heap_regions_patched.c")
    total = int(required(r"#define\s+configTOTAL_HEAP_SIZE\s+\(\(\w+\)(\d+)",
                         read("Core/Inc/FreeRTOSConfig.h"), "总堆容量"))
    dtcm = int(required(r'set\(H7_FREERTOS_DTCM_HEAP_SIZE\s+"(\d+)"', read("CMakeLists.txt"), "CMake 堆预算"))
    fallback = int(required(r"#define\s+H7_FREERTOS_DTCM_HEAP_SIZE\s+(\d+)", patch, "补丁后备堆容量"))
    heap = {"total": total, "dtcm": dtcm, "ram_d1": total - dtcm, "patch_fallback": fallback}
    if not 0 < dtcm < total or "configTOTAL_HEAP_SIZE - H7_FREERTOS_DTCM_HEAP_SIZE" not in patch:
        raise ValueError("无法确认 heap_5 的默认堆切分")
    config = dict(re.findall(r"MPU_InitStruct\.(\w+)\s*=\s*(\w+);", without_comments(read("Core/Src/main.c"))))
    mpu = {"number": config["Number"], "base": config["BaseAddress"], "size": config["Size"],
           "cache": config["IsCacheable"], "alignment": placements[".dma_buffer"]["alignments"][0],
           "attributes": config}
    window = regions["RAM_DMA"]
    size_kib = int(required(r"MPU_REGION_SIZE_(\d+)KB", mpu["size"], "DMA 窗口大小"))
    if (int(mpu["base"], 0) != int(window["origin"], 0) or size_kib * 1024 != window["length"]
            or mpu["cache"] != "MPU_ACCESS_NOT_CACHEABLE" or config["Enable"] != "MPU_REGION_ENABLE"
            or int(config["SubRegionDisable"], 0) != 0):
        raise ValueError("链接器 RAM_DMA 与启动代码中的 MPU 非缓存窗口不一致，请复核内存布局")
    return list(regions.values()), placements, heap, mpu


def map_usage(preset: str, layout: list[dict], placements: dict) -> dict:
    """以区域内最高分配端点计算 GNU ld 内存占用（包含对齐空隙）。"""
    path = Path("build") / preset / "H7_BSP.map"
    result = {"path": path.as_posix(), "map_available": (ROOT / path).is_file(), "regions": {}}
    if not result["map_available"]:
        return result
    source = read(path)
    config, memory_map = source.split("Memory Configuration", 1)[1].split("Linker script and memory map", 1)
    bounds = {name: (int(base, 16), int(length, 16)) for name, base, length in re.findall(
        r"(?m)^(\w+)\s+(0x\w+)\s+(0x\w+)\s+\w+", config)}
    for region in layout:
        name = region["name"]
        if bounds.get(name) != (int(region["origin"], 0), region["length"]):
            raise ValueError(f"{path} 的 {name} 配置与当前链接脚本不同，请核实构建产物")
    high = {name: base for name, (base, _) in bounds.items()}
    contributions = {name: [] for name in bounds}

    def allocate(name: str, start: int, size: int, label: str) -> None:
        base, capacity = bounds[name]
        if not base <= start <= start + size <= base + capacity:
            raise ValueError(f"{path} 中 {label} 分配到 {name} 的区间越界")
        high[name] = max(high[name], start + size)
        contributions[name].append({"section": label, "address": f"0x{start:08X}", "bytes": size})

    # GNU ld 可能把长段名换到前一行；输入段行有缩进，不能重复累计。
    # 输出文件后的 .debug_* 与 .ARM.attributes 等元信息不占用目标板 ITCM。
    allocated, marker, _ = memory_map.partition("OUTPUT(")
    if not marker:
        raise ValueError(f"{path} 缺少输出文件标记")
    for section, vma, size_text, lma in re.findall(
        r"(?m)^(\.[\w.$-]+)[ \t]*(?:\n[ \t]+)?(0x[\da-fA-F]+)[ \t]+(0x[\da-fA-F]+)"
        r"(?:[ \t]+load address[ \t]+(0x[\da-fA-F]+))?", allocated
    ):
        size, start = int(size_text, 16), int(vma, 16)
        if not size:
            continue
        placement = placements.get(section)
        if placement is None:
            # 孤儿输出段按其运行地址归区；地址零的元信息没有可证实的内存归属。
            names = [name for name, (base, capacity) in bounds.items()
                     if start != 0 and base <= start < base + capacity]
            if not names:
                continue
            allocate(names[0], start, size, section)
        else:
            allocate(placement["region"], start, size, section)
            # NOLOAD 的 .bss 和 ._user_heap_stack 也可能被 map 打印 load address。
            # 只有脚本明确 AT> 指定的初始化镜像才在 FLASH 再占空间。
            if placement["load_region"] and not placement["noload"]:
                if not lma:
                    raise ValueError(f"{path} 中 {section} 缺少加载地址")
                allocate(placement["load_region"], int(lma, 16), size, f"{section} (LMA)")
    if not contributions["FLASH"]:
        raise ValueError(f"{path} 中没有解析到 Flash 输出段")
    for name, (base, length) in bounds.items():
        used = high[name] - base
        result["regions"][name] = {"used": used, "percent": round(100 * used / length, 4),
                                   "sections": contributions[name]}
    return result


def build_manifest() -> dict:
    modules, edges = module_graph()
    regions, sections, heap, mpu = memory_layout()
    tasks, timing = rtos_tasks()
    inputs = [f":(glob)User_File/**/*{suffix}" for suffix in sorted(SOURCES)]
    inputs.extend((":(glob)Core/Src/*.c", "Core/Inc/FreeRTOSConfig.h", "Core/Inc/stm32h7xx_hal_conf.h",
                   ":(glob)USB_DEVICE/Target/*.c", "User_Config/Linker/h7_memory.ld",
                   "User_Config/FreeRTOS_Patch/heap_regions_patched.c", "H7_BSP.ioc", "CMakeLists.txt"))
    commit = subprocess.check_output(
        ["git", "log", "-1", "--format=%H", "--", *inputs], cwd=ROOT, text=True
    ).strip()[:12]
    return {
        "commit": commit, "modules": modules, "edges": edges, "tasks": tasks, "timing": timing,
        "irqs": interrupts(), "regions": regions, "section_placements": sections, "heap": heap, "mpu": mpu,
        "maps": {name: map_usage(name, regions, sections) for name in ("Release", "Debug")},
    }




# SVG rendering. Coordinates are in design pixels; text widths reserve CJK glyph cells.


NAVY = "#0F172A"
MUTED = "#475569"
RULE = "#CBD5E1"
PAPER = "#F8FAFC"
SURFACE = "#FFFFFF"
BLUE = "#1D4ED8"
TEAL = "#0F766E"
INDIGO = "#4338CA"
AMBER = "#B45309"
RED = "#B91C1C"
LAYER_INK = {
    "Task": BLUE, "Application": BLUE, "Device": TEAL,
    "Middleware/Algorithm": INDIGO, "System": AMBER, "BSP": "#334155",
}
GROUP_TITLES = tuple(CATEGORY_RULES)
MONO_FACE = "'JetBrainsMono Nerd Font Mono', 'DejaVu Sans Mono', monospace"
TEXT_FACE = "'Noto Sans CJK SC', 'DejaVu Sans', sans-serif"


def svg_width(label: str, size: int, mono: bool = False) -> float:
    # The padding also covers bold font advances and fallback punctuation.
    return sum(1.05 if east_asian_width(ch) in "WF" else
               0.67 if mono or ch.isupper() else 0.61 for ch in label) * size


def svg_lines(words: list[str], width: int, size: int, sep: str = "  ", mono: bool = False) -> list[str]:
    lines: list[str] = []
    for word in words:
        if lines and svg_width(lines[-1] + sep + word, size, mono) <= width:
            lines[-1] += sep + word
        else:
            lines.append(word)
    return lines


class SvgPlate:
    def __init__(self, manifest: dict, number: int, title: str, subtitle: str, height: int) -> None:
        self.manifest = manifest
        self.height = height
        self.items = [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="1600" height="{height}" '
            f'viewBox="0 0 1600 {height}" role="img" aria-label="{svg_escape(title)}" '
            f'font-family="{TEXT_FACE}"><title>{svg_escape(title)}</title>',
            f'<desc>{svg_escape(subtitle)}</desc>',
        ]
        self.rect(0, 0, 1600, height, PAPER, 0)
        self.rect(44, 37, 5, 32, BLUE, 0)
        self.text(64, 64, title, 31, NAVY, 700)
        self.text(46, 101, subtitle, 17, MUTED)
        self.text(1554, 61, f"CAT_BSP  /  {number:02d}", 19, MUTED, 600, True, "end")
        self.line(44, 121, 1556, 121, RULE)

    def rect(self, x: float, y: float, w: float, h: float, fill: str = SURFACE,
             radius: int = 7, stroke: str = "none") -> None:
        self.items.append(f'<rect x="{x:g}" y="{y:g}" width="{w:g}" height="{h:g}" '
                          f'rx="{radius}" fill="{fill}" stroke="{stroke}"/>')

    def line(self, x1: float, y1: float, x2: float, y2: float, color: str,
             width: float = 1) -> None:
        self.items.append(f'<line x1="{x1:g}" y1="{y1:g}" x2="{x2:g}" y2="{y2:g}" '
                          f'stroke="{color}" stroke-width="{width:g}"/>')

    def text(self, x: float, y: float, label: str, size: int = 15, color: str = NAVY,
             weight: int = 400, mono: bool = False, anchor: str = "start") -> None:
        face = f' font-family="{MONO_FACE}"' if mono else ""
        self.items.append(f'<text x="{x:g}" y="{y:g}" font-size="{size}" fill="{color}" '
                          f'font-weight="{weight}" text-anchor="{anchor}"{face}>'
                          f'{svg_escape(str(label))}</text>')

    def arrow(self, x1: float, x2: float, y: float, color: str, weight: float = 1.5) -> None:
        direction = 1 if x2 > x1 else -1
        self.line(x1, y, x2 - direction * 5, y, color, weight)
        base = x2 - direction * 8
        self.items.append(f'<path d="M{base:g} {y-4:g} L{x2:g} {y:g} '
                          f'L{base:g} {y+4:g} Z" fill="{color}"/>')

    def finish(self, legend: str) -> str:
        y = self.height - 35
        self.line(44, y - 20, 1556, y - 20, RULE)
        self.text(44, y + 6, legend, 14, MUTED)
        commit = self.manifest["commit"]
        count = len(self.manifest["modules"])
        self.text(1556, y + 6, f"CAT_BSP   ·   源码 {commit}   ·   {count} 个源码模块",
                  14, MUTED, anchor="end")
        return "\n".join([*self.items, "</svg>"]) + "\n"


MODULE_ROLES = {
    "PowerControl": "底盘功率分配", "SpinMode": "旋转坐标变换", "user_task": "任务声明",
    "BMI088_Task": "解算姿态", "Can_Tx_Task": "发送总线帧", "Control_Task": "控制接入口",
    "Ins_Task": "惯导预留", "Status_Task": "汇总健康", "Storage_Task": "存储与导出",
    "TIM_1ms_Task": "分发周期回调", "Transport_Task": "命令与遥测", "BMI088": "惯性测量",
    "Buzzer": "蜂鸣提示", "Key": "按键消抖", "Power": "供电与采样",
    "W25Q64JV": "外部闪存", "WS2812": "状态灯", "EricTool": "上位机链路",
    "DJImotor": "电机驱动", "DMmotor": "电机驱动", "QDrive": "QD4310 驱动",
    "Callback": "回调路由", "Critical": "中断保护", "Health": "健康快照", "IMU": "姿态参数",
    "Init": "上电初始化", "Timestamp": "微秒时基", "ADC": "采样",
    "CAN": "帧调度", "OSPI": "闪存事务", "SPI": "设备传输", "UART": "串口收发", "USB": "复合设备",
    "CLI": "调试命令", "Profile": "执行时间", "Fault": "异常回溯", "Storage": "参数与日志",
    "Control": "控制周期与辨识", "Transport": "通信与遥测",
}


def svg_layers(data: dict) -> str:
    modules = data["modules"]
    p = SvgPlate(data, 1, "源码分层与模块依赖",
                 "左侧按职责定位模块，右侧按包含头文件的方向汇总跨组依赖。", 1120)
    bands = (
        (140, 178, ["Application", "Task"], "任务与应用", BLUE),
        (330, 169, ["Device"], "板载与外接器件", TEAL),
        (511, 197, ["Middleware/Algorithm"], "控制与估计算法", INDIGO),
        (720, 150, ["System"], "系统服务", AMBER),
        (882, 95, ["BSP"], "板级总线", "#334155"),
    )
    for y, h, layers, title, ink in bands:
        group = [m for m in modules if m["layer"] in layers]
        p.rect(44, y, 1030, h, SURFACE, 7, RULE)
        p.rect(45, y + 9, 4, h - 18, ink, 2)
        p.text(64, y + 34, title, 21, ink, 700)
        p.text(1052, y + 32, f'{len(group)} 个模块  ·  {sum(len(m["files"]) for m in group)} 个文件',
               15, MUTED, anchor="end")
        if layers == ["Middleware/Algorithm"]:
            for i, name in enumerate(GROUP_TITLES):
                members = [m for m in group if m["category"] == name]
                x = 64 + 249 * i
                p.rect(x, y + 51, 239, 134, "#EEF2FF", 5)
                p.text(x + 12, y + 78, name, 16, INDIGO, 700)
                labels = [f'{m["name"]}·{len(m["files"])}' for m in members]
                for j, line in enumerate(svg_lines(labels, 216, 13, "  ", True)):
                    p.text(x + 12, y + 101 + 17 * j, line, 13, NAVY, mono=True)
        else:
            for i, m in enumerate(group):
                x = 64 + 250 * (i % 4)
                cy = y + 58 + 25 * (i // 4) if layers == ["BSP"] else y + 69 + 33 * (i // 4)
                label = f'{m["name"]} · {len(m["files"])}'
                p.text(x, cy, label, 14, NAVY, 600, True)
                dx = svg_width(label, 14, True) + 9
                p.text(x + dx, cy, MODULE_ROLES.get(m["name"], ""), 13, MUTED)
    p.rect(44, 989, 1030, 58, "#E2E8F0", 6)
    p.text(64, 1026, "运行底座", 19, MUTED, 700)
    p.text(190, 1025, "STM32H723VGT6     ·     STM32 HAL     ·     CMSIS-RTOS v2     ·     FreeRTOS",
           16, "#334155", 500)
    p.rect(1092, 140, 464, 907, SURFACE, 7, RULE)
    p.text(1114, 178, "跨组引用", 22, NAVY, 700)
    p.text(1114, 208, "同一对模块出现多行 include，只计一条边。", 15, MUTED)
    mod_layers = {m["id"]: m["layer"] for m in modules}
    counts = Counter((mod_layers[e["source"]], mod_layers[e["target"]]) for e in data["edges"])
    cross = [(a, b, n) for (a, b), n in counts.items() if a != b]
    cross.sort(key=lambda row: (-row[2], row[0], row[1]))
    p.line(1114, 232, 1533, 232, RULE)
    p.text(1114, 260, "引用方", 14, MUTED, 600)
    p.text(1364, 260, "所用头文件的归属", 14, MUTED, 600)
    p.text(1532, 260, "边数", 14, MUTED, 600, anchor="end")
    names = {"Middleware/Algorithm": "Algorithm"}
    step = min(46, 662 // max(1, len(cross)))
    for i, (source, target, count) in enumerate(cross):
        y = 294 + i * step
        p.text(1114, y, names.get(source, source), 16, LAYER_INK[source], 600, True)
        p.arrow(1247, 1345, y - 5, LAYER_INK[source], 1.5 + 5 * count / cross[0][2])
        p.text(1364, y, names.get(target, target), 16, LAYER_INK[target], 600, True)
        p.text(1532, y, str(count), 17, NAVY, 600, True, "end")
    p.line(1114, 954, 1533, 954, RULE)
    p.text(1114, 987, f'共有 {len(data["edges"])} 条模块边，其中 {sum(n for _, _, n in cross)} 条跨组。',
           17, NAVY, 600)
    p.text(1114, 1018, "箭线越粗，表示该方向的不同模块对越多。", 15, MUTED)
    return p.finish("图例　名称旁的数字表示该模块的源文件和头文件总数。底座不参与模块边计数。")


def svg_paragraph(value: str, width: int, size: int) -> list[str]:
    tokens = re.findall(r"[A-Za-z0-9_./+-]+|.", value)
    lines = [""]
    for token in tokens:
        if lines[-1] and svg_width(lines[-1] + token, size) > width:
            lines.append(token.lstrip())
        else:
            lines[-1] += token
    return [line.rstrip() for line in lines]


def svg_rtos(data: dict) -> str:
    timing = data["timing"]
    gyro_khz = 1 / (1000 * timing["gyro_period_s"])
    control_khz = timing["control_hz"] / 1000
    channels = {
        "BMI088Task": ("SPI2 与 EXTI", f"约 {gyro_khz:g} kHz 的陀螺仪样本进入环形队列。线程标志通知任务续传或清空积压样本。"),
        "ControlTask": ("TIM4 控制节拍", f"{control_khz:g} kHz 定时器回调设置线程标志。任务拿到节拍后检查运动许可。"),
        "CanTxTask": ("发送就绪标志", "提交者写入总线队列或周期槽后唤醒任务。等待超时也会重试。"),
        "TransportTask": ("CLI 与遥测", "CDC1 和 RTT 接收命令。EricTool 通过 CDC0 或 WinUSB 发送姿态。"),
        "TIM_1ms_Task": ("后台服务", "按任务文件中的周期表分发板载服务和用户回调。"),
        "StatusTask": ("Seqlock 快照", "健康任务写入快照。外部读者复查首尾序号，发现跨次更新就重读。"),
        "InsTask": ("惯导扩展事件", "任务等待应用设置线程标志。框架的姿态解算由 BMI088Task 完成。"),
        "StorageTask": ("存储与只读导出", "处理参数与日志请求。停机导出期间独占读取 W25Q64JV。"),
    }
    ranks = {name: i for i, name in enumerate(channels)}
    tasks = sorted(data["tasks"], key=lambda t: ranks.get(t["name"], len(ranks)))
    rows = []
    y = 203
    for task in tasks:
        title, message = channels.get(task["name"], ("任务同步", task["duty"]))
        message_lines = svg_paragraph(message, 343, 15)
        trigger_lines = svg_paragraph(task["trigger"], 518, 15)
        height = max(87, 48 + 20 * len(message_lines), 54 + 19 * len(trigger_lines))
        rows.append((task, title, message_lines, trigger_lines, y, height))
        y += height + 9
    plot_end = max(975, y)
    p = SvgPlate(data, 2, "硬件中断与实时任务",
                 "外设按 NVIC 抢占优先级分组。任务侧通过线程标志、缓冲区和定时等待接收工作。", plot_end + 85)
    for x, label in [(44, "外设抢占优先级"), (520, "异步通道与所有权"), (943, "任务入口与调度参数")]:
        p.text(x, 165, label, 21, NAVY, 700)
    p.text(44, 189, "显示外设优先级 5 至 11，名称省略 _IRQn。", 14, MUTED)
    p.text(520, 189, "按右侧关联任务阅读。", 14, MUTED)
    p.text(943, 189, "栈大小取自创建属性，时间表示配置的触发条件。", 14, MUTED)
    groups: dict[int, list[str]] = {}
    for irq in data["irqs"]:
        if 5 <= irq["priority"] <= 11:
            groups.setdefault(irq["priority"], []).append(irq["name"].removesuffix("_IRQn"))
    y = 203
    for priority, names in sorted(groups.items()):
        lines = svg_lines(sorted(names), 373, 14, "  ", True)
        h = 16 + 21 * len(lines) + 18
        p.rect(44, y, 454, h, SURFACE, 6, RULE)
        p.rect(55, y + 9, 39, 30, "#EFF6FF", 4)
        p.text(74, y + 31, str(priority), 17, BLUE, 700, True, "middle")
        for j, row in enumerate(lines):
            p.text(108, y + 31 + 21 * j, row, 14, NAVY, mono=True)
        y += h + 8
    p.rect(44, y + 4, 454, 115, "#F0FDFA", 6)
    p.text(63, y + 33, "UART 的 DMA 双缓冲", 17, TEAL, 700)
    for i, line in enumerate(svg_paragraph(
            "空闲接收回调交换工作区，先用另一块缓冲区重启接收，再把已完成的数据交给注册回调。", 410, 15)):
        p.text(63, y + 61 + 22 * i, line, 15, NAVY)
    for task, title, explanation, trigger, y, h in rows:
        p.rect(520, y, 373, h, "#F0FDFA", 6)
        p.text(535, y + 27, title, 17, TEAL, 700)
        for i, line in enumerate(explanation):
            p.text(535, y + 52 + 20 * i, line, 15, NAVY)
        if task["name"] in {"TransportTask", "TIM_1ms_Task", "StatusTask"}:
            p.arrow(935, 901, y + h / 2, TEAL)
        elif task["name"] != "InsTask":
            p.arrow(901, 935, y + h / 2, TEAL)
        p.rect(943, y, 613, h, SURFACE, 6, RULE)
        p.text(959, y + 27, task["name"], 18, NAVY, 700, True)
        stack = f'{task["stack_bytes"] / 1024:g} KiB'
        p.text(1539, y + 27, f'{task["priority"]}  ·  {stack}', 15, BLUE, 600, True, "end")
        for i, line in enumerate(trigger):
            p.text(959, y + 56 + i * 19, line, 15, MUTED)
        if task["reserved"]:
            p.text(1539, y + h - 10, "应用预留", 12, AMBER, 600, anchor="end")
    return p.finish("图例　NVIC 数字越小，抢占优先级越高。向右表示任务接收通知，向左表示任务发布数据或调用服务。无箭头的两行是预留入口。")


def svg_memory(data: dict) -> str:
    regions = sorted(data["regions"], key=lambda r: int(r["origin"], 16))
    heap = data["heap"]
    mpu = data["mpu"]
    plate = SvgPlate(data, 3, "片内存储布局与 DMA 边界",
                     "地址按升序排列。左表的色条共用容量标尺，右表区分硬件可达性与本工程的缓冲区约定。", 1020)
    plate.rect(44, 143, 785, 569, SURFACE, 7, RULE)
    plate.text(64, 178, "链接器地址空间", 21, NAVY, 700)
    plate.text(64, 207, "内存区域与基址", 14, MUTED)
    plate.text(252, 207, "属性", 14, MUTED)
    plate.text(340, 207, "容量", 14, MUTED)
    plate.text(478, 207, "链接脚本显式指定的输出段", 14, MUTED)
    maximum = max(r["length"] for r in regions)
    y = 223
    for region in regions:
        name = region["name"]
        color = RED if name == "DTCMRAM" else TEAL if name == "RAM_DMA" else INDIGO
        sections = svg_lines(region["sections"], 333, 12, "  ", True) or ["未显式分配输出段"]
        h = max(63, len(sections) * 17 + 22)
        plate.line(64, y, 809, y, RULE)
        plate.text(64, y + 24, name, 17, color, 700, True)
        plate.text(64, y + 47, region["origin"], 14, MUTED, mono=True)
        plate.text(252, y + 25, region["permissions"], 14, MUTED, mono=True)
        plate.text(340, y + 25, f'{region["length"] / 1024:g} KiB', 15, NAVY, 500, True)
        plate.rect(341, y + 38, 110, 6, "#E2E8F0", 2)
        plate.rect(341, y + 38, 110 * region["length"] / maximum, 6, color, 2)
        for j, text_line in enumerate(sections):
            plate.text(478, y + 25 + 17 * j, text_line, 12, NAVY, mono=bool(region["sections"]))
        y += h
    plate.rect(850, 143, 706, 366, SURFACE, 7, RULE)
    plate.text(871, 178, "DMA1、DMA2 与 D-Cache", 21, NAVY, 700)
    matrix = (
        ("ITCMRAM / DTCMRAM", "DMA1、DMA2 无法访问这些紧耦合内存。", RED),
        ("RAM_DMA", "AXI SRAM 可达；本工程将这个窗口设为不可缓存。", TEAL),
        ("RAM_D1", "其余 AXI SRAM 允许缓存，用于普通数据或堆。", INDIGO),
        ("RAM_D2 / RAM_D3", "工程未在此放置收发缓冲；移植时核对主控访问路径。", MUTED),
        ("FLASH", "存放代码、常量与加载镜像（只读）。", MUTED),
    )
    for i, (area, note, color) in enumerate(matrix):
        y = 209 + i * 44
        plate.line(871, y - 12, 1535, y - 12, RULE)
        plate.text(871, y + 12, area, 14, color, 600, True)
        plate.text(1050, y + 12, note, 14, NAVY)
    plate.rect(870, 430, 666, 61, "#FEF2F2", 5)
    number = required(r"MPU_REGION_NUMBER(\d+)", mpu["number"], "MPU 区域编号")
    plate.text(885, 454, f'MPU Region {number} 覆盖 RAM_DMA，段边界按 {mpu["alignment"]} 字节对齐。',
               16, RED, 600)
    plate.text(885, 478, "DMA 访问期间，收发缓冲必须一直有效。", 14, MUTED)
    plate.rect(850, 526, 706, 186, SURFACE, 7, RULE)
    plate.text(871, 563, "heap_5 的两段堆", 21, NAVY, 700)
    plate.text(1534, 561, f'共 {heap["total"] / 1024:g} KiB', 17, MUTED, 600, anchor="end")
    span = 662
    split = span * heap["dtcm"] / heap["total"]
    plate.rect(871, 585, split, 23, BLUE, 0)
    plate.rect(871 + split, 585, span - split, 23, TEAL, 0)
    plate.text(871, 638, f'DTCMRAM   {heap["dtcm"] / 1024:g} KiB', 17, BLUE, 600, True)
    plate.text(1534, 638, f'RAM_D1   {heap["ram_d1"] / 1024:g} KiB', 17, TEAL, 600, True, "end")
    plate.text(871, 679, "单次分配须落入单个连续空闲块；DMA 缓冲统一使用静态 .dma_buffer 段。", 15, MUTED)
    plate.rect(44, 730, 1512, 216, SURFACE, 7, RULE)
    plate.text(65, 769, "Release 静态链接占用", 21, NAVY, 700)
    plate.text(1534, 767, "build/Release/H7_BSP.map", 15, MUTED, mono=True, anchor="end")
    result = data["maps"]["Release"]
    if result["map_available"]:
        cell = 1469 / len(regions)
        for i, region in enumerate(regions):
            x = 65 + i * cell
            value = result["regions"][region["name"]]
            percent = value["percent"]
            plate.text(x, 813, region["name"], 16, NAVY, 600, True)
            plate.rect(x, 830, cell - 22, 9, "#E2E8F0", 4)
            if percent > 0:
                plate.rect(x, 830, (cell - 22) * min(1, percent / 100), 9, INDIGO, 4)
            plate.text(x, 870, f'{value["used"]:,} B', 16, NAVY, 500, True)
            plate.text(x, 897, f"{percent:.2f}%", 15, MUTED, mono=True)
    else:
        plate.text(65, 841, "未找到 Release 映射文件。生成对应构建并重新运行脚本即可显示占用。", 19, MUTED)
    return plate.finish("图例　红色指出 DMA 限制，青色标记专用区域；运行期任务栈水位由 SystemView / 调试器实板采集。")


def svg_algorithms(data: dict) -> str:
    algorithms = [m for m in data["modules"] if m["layer"] == "Middleware/Algorithm"]
    by_id = {m["id"]: m for m in algorithms}
    deps: dict[str, list[str]] = {m["id"]: [] for m in algorithms}
    for edge in data["edges"]:
        if edge["source"] in deps and edge["target"] in by_id:
            deps[edge["source"]].append(by_id[edge["target"]]["name"])
    p = SvgPlate(data, 4, "算法库的四类能力",
                 f'{len(algorithms)} 个模块按用途分组。每张卡列出头文件、实现形态，以及直接引用的其他算法模块。', 1100)
    for index, title in enumerate(GROUP_TITLES):
        group = [m for m in algorithms if m["category"] == title]
        x = 44 + 766 * (index % 2)
        y = 143 + 447 * (index // 2)
        p.rect(x, y, 746, 429, SURFACE, 7, RULE)
        p.rect(x + 1, y + 9, 4, 37, INDIGO, 2)
        p.text(x + 19, y + 36, title, 21, INDIGO, 700)
        p.text(x + 727, y + 34, f"{len(group)} 个模块", 15, MUTED, anchor="end")
        for i, module in enumerate(group):
            cx = x + 16 + 240 * (i % 3)
            cy = y + 58 + 119 * (i // 3)
            p.rect(cx, cy, 233, 112, "#F8FAFC", 5, "#E2E8F0")
            p.text(cx + 10, cy + 26, module["name"], 18, NAVY, 700, True)
            header = module["headers"][0].rsplit("/", 1)[-1]
            p.text(cx + 10, cy + 51, header, 13, MUTED, mono=True)
            p.text(cx + 10, cy + 77, module["form"], 13, INDIGO, 600, True)
            links = sorted(deps[module["id"]])
            badge_x = cx + 10
            for dep in links:
                width = svg_width(dep, 12, True) + 14
                p.rect(badge_x, cy + 85, width, 19, "#EEF2FF", 3)
                p.text(badge_x + 7, cy + 99, dep, 12, INDIGO, 500, True)
                badge_x += width + 5
        if title == "轨迹规划与斜坡整形" and len(group) <= 3:
            p.line(x + 17, y + 192, x + 727, y + 192, RULE)
            p.text(x + 20, y + 230, "被其他算法直接引用的模块", 18, NAVY, 700)
            p.text(x + 20, y + 259, "按引用它的算法模块数排序，显示前三项。", 15, MUTED)
            ranking = Counter(dep for items in deps.values() for dep in items).most_common()
            for j, (name, count) in enumerate(sorted(ranking, key=lambda item: (-item[1], item[0]))[:3]):
                ry = y + 302 + 36 * j
                p.text(x + 20, ry, name, 15, NAVY, 600, True)
                p.rect(x + 168, ry - 11, 417, 10, "#EEF2FF", 3)
                p.rect(x + 168, ry - 11, 417 * count / ranking[0][1], 10, INDIGO, 3)
                p.text(x + 706, ry, f"{count} 个模块", 15, MUTED, anchor="end")
    return p.finish("图例　Template 的实现位于头文件，配套 .cpp 可能仅含 include。Compiled 有独立编译的实现，也可含模板。浅紫标签表示直接依赖。")


def render_svgs(manifest: dict) -> dict[str, str]:
    return {
        "01_layered_module_dependency.svg": svg_layers(manifest),
        "02_rtos_isr_dataflow.svg": svg_rtos(manifest),
        "03_h7_memory_dma_map.svg": svg_memory(manifest),
        "04_algorithm_catalog_map.svg": svg_algorithms(manifest),
    }



def render_html(manifest: dict, svgs: dict[str, str]) -> str:
    """生成可直接用 file:// 浏览的单文件架构手册。"""
    diagrams = "".join(
        '<div class="diagram" hidden data-figure="%s">%s</div>' % (key, svgs[name])
        for key, name in (
            ("tasks", "02_rtos_isr_dataflow.svg"),
            ("memory", "03_h7_memory_dma_map.svg"),
            ("algorithms", "04_algorithm_catalog_map.svg"),
        )
    )
    data = json.dumps(manifest, ensure_ascii=False, separators=(",", ":")).replace("<", "\\u003c")
    return _BROWSER.replace("@@DIAGRAMS@@", diagrams).replace("@@DATA@@", data)


_BROWSER = r"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>CAT_BSP · 架构浏览器</title>
<style>
:root {
  color-scheme: light;
  --ink: #0F172A;
  --sub: #475569;
  --line: #CBD5E1;
  --blue: #1D4ED8;
  --base: #F8FAFC;
  --mono: 'JetBrainsMono Nerd Font Mono', 'DejaVu Sans Mono', monospace;
  font-family: 'Noto Sans CJK SC', 'DejaVu Sans', sans-serif;
  color: var(--ink);
  background: var(--base)
}

* {
  box-sizing: border-box
}

body {
  margin: 0
}

button,
input,
select {
  font: inherit
}

button,
select {
  cursor: pointer
}

button:focus-visible,
a:focus-visible,
input:focus-visible,
select:focus-visible {
  outline: 3px solid #2563eb;
  outline-offset: 2px
}

button {
  color: inherit
}

header {
  border-top: 5px solid var(--blue);
  border-bottom: 1px solid var(--line);
  background: white
}

.wrap,
main {
  max-width: 1720px;
  margin: auto;
  padding: 0 clamp(16px, 3vw, 52px)
}

.brand {
  display: flex;
  align-items: center;
  gap: 12px;
  padding-top: 24px;
  font: 700 15px var(--mono);
  letter-spacing: .02em
}

.chip {
  width: 19px;
  height: 19px;
  background: #1D4ED8;
  position: relative
}

.chip:before,
.chip:after {
  content: '';
  position: absolute;
  inset: 4px 8px;
  background: white
}

.chip:after {
  transform: rotate(90deg)
}

.mast {
  display: flex;
  align-items: flex-end;
  gap: 20px;
  justify-content: space-between
}

.mast h1 {
  font-size: clamp(30px, 3.1vw, 54px);
  line-height: 1.25;
  letter-spacing: -.05em;
  margin: 12px 0 16px
}

.meta {
  color: var(--sub);
  font: 13px var(--mono);
  padding: 0 0 23px
}

.tabs {
  display: flex;
  flex-wrap: wrap;
  gap: 6px 28px
}

.tab {
  border: 0;
  background: white;
  color: var(--sub);
  border-bottom: 3px solid transparent;
  padding: 13px 0;
  font-weight: 650
}

.tab[aria-current="page"] {
  color: var(--blue);
  border-color: var(--blue)
}

main {
  padding-top: 24px;
  padding-bottom: 48px
}

h2 {
  font-size: 23px;
  line-height: 1.4;
  margin: 0
}

h3 {
  font-size: 15px;
  margin: 18px 0 8px
}

p {
  line-height: 1.65;
  margin: 5px 0 10px;
  color: var(--sub)
}

.controls {
  display: flex;
  flex-wrap: wrap;
  gap: 12px;
  align-items: end;
  margin: 15px 0 18px
}

.controls label {
  display: grid;
  gap: 5px;
  font-size: 13px;
  font-weight: 550;
  color: var(--sub)
}

input,
select,
.small {
  border: 1px solid var(--line);
  border-radius: 5px;
  background: white;
  padding: 8px 11px;
  min-height: 39px;
  color: var(--ink)
}

input[type="search"] {
  width: min(360px, 80vw)
}

.count {
  margin: 0 0 7px auto;
  color: var(--sub);
  font-size: 13px
}

.layout {
  display: grid;
  grid-template-columns: minmax(0, 1fr) minmax(305px, 28%);
  gap: 23px;
  align-items: start
}

.band {
  margin-bottom: 15px
}

.bandhead {
  display: flex;
  align-items: center;
  gap: 10px;
  font-size: 15px;
  font-weight: 700;
  margin-bottom: 7px
}

.bandhead i {
  height: 11px;
  width: 4px;
  background: var(--tone)
}

.bandhead small {
  font: 12px var(--mono);
  color: var(--sub)
}

.cards {
  display: grid;
  grid-template-columns: repeat(auto-fill, minmax(147px, 1fr));
  gap: 6px
}

.module {
  display: grid;
  align-content: center;
  gap: 4px;
  min-height: 53px;
  line-height: 1.25;
  text-align: left;
  overflow-wrap: anywhere;
  background: #fff;
  border: 1px solid var(--line);
  border-radius: 5px;
  padding: 8px 10px
}

.module strong {
  font: 600 14px var(--mono)
}

.module small {
  font-size: 11px;
  color: var(--sub)
}

.module:hover {
  border-color: var(--tone);
  background: #f1f5f9
}

.module.selected {
  border: 2px solid var(--blue);
  padding: 7px 9px;
  background: #eff6ff
}

.module.up {
  border-left: 4px solid #B45309
}

.module.down {
  border-right: 4px solid #0F766E
}

.panel {
  background: white;
  border: 1px solid var(--line);
  border-top: 3px solid var(--blue);
  border-radius: 5px;
  padding: 18px 18px 15px;
  position: sticky;
  top: 12px;
  max-height: calc(100vh - 30px);
  overflow: auto;
  overflow-wrap: anywhere
}

.panel h2 {
  font: 650 23px var(--mono)
}

.panel .path {
  font: 12px/1.6 var(--mono);
  color: var(--sub)
}

.panel h3 {
  border-top: 1px solid #e2e8f0;
  padding-top: 12px
}

.rel {
  background: white;
  border: 1px solid var(--line);
  border-radius: 4px;
  margin: 0 4px 4px 0;
  padding: 4px 7px;
  font: 12px var(--mono)
}

.refs {
  display: grid;
  gap: 4px;
  font: 12px/1.55 var(--mono)
}

summary {
  cursor: pointer;
  font-weight: 600;
  margin: 10px 0 5px
}

a {
  color: var(--blue)
}

.viewport {
  overflow: auto;
  background: white;
  border: 1px solid var(--line);
  border-radius: 5px;
  margin: 10px 0 18px
}

.diagram {
  min-width: 680px
}

.diagram svg {
  display: block;
  width: 100%;
  height: auto
}

.zoom {
  display: flex;
  align-items: center;
  gap: 7px;
  margin-top: 12px
}

.zoom output {
  min-width: 52px;
  text-align: center;
  font: 13px var(--mono)
}

.tables {
  display: grid;
  gap: 20px
}

.tablewrap {
  overflow-x: auto;
  background: white;
  border: 1px solid var(--line);
  border-radius: 5px
}

table {
  border-collapse: collapse;
  width: 100%;
  font-size: 14px;
  text-align: left
}

th,
td {
  padding: 10px 12px;
  vertical-align: top;
  border-bottom: 1px solid #e2e8f0
}

th {
  background: #f1f5f9;
  font-size: 13px;
  white-space: nowrap
}

tr:last-child td {
  border-bottom: 0
}

.empty {
  color: var(--sub);
  padding: 13px
}

.key {
  font-size: 12px;
  color: var(--sub);
  line-height: 1.8;
  margin: 0 0 12px
}

.key b {
  padding: 2px 7px;
  font-weight: 500;
  background: white;
  border: 1px solid var(--line);
  border-radius: 3px;
  white-space: nowrap
}

.key .u {
  border-left: 4px solid #B45309
}

.key .d {
  border-right: 4px solid #0F766E
}

@media(max-width:850px) {
  .layout {
    grid-template-columns: 1fr
  }

  .panel {
    position: static;
    max-height: none
  }

  .mast {
    display: block
  }

  .meta {
    padding-bottom: 10px
  }

  .tabs {
    gap: 15px
  }

  .cards {
    grid-template-columns: repeat(auto-fill, minmax(120px, 1fr))
  }
}

[hidden] {
  display: none !important
}
</style></head>
<body><header><div class="wrap"><div class="brand"><span class="chip" aria-hidden="true"></span>CAT_BSP</div>
<div class="mast"><h1>架构浏览器</h1><div class="meta" id="meta"></div></div>
<nav class="tabs" aria-label="架构视图"><button class="tab" data-view="modules">模块依赖</button><button class="tab" data-view="tasks">任务与中断</button><button class="tab" data-view="memory">内存与 DMA</button><button class="tab" data-view="algorithms">算法目录</button></nav></div></header>
<main><section id="modules"><h2>模块依赖</h2><div class="controls">
<label>搜索模块、头文件或公开符号<input id="query" type="search" placeholder="例如 BMI088、alg_pid.h"></label>
<label>源码分组<select id="layer"></select></label><span class="count" id="count" aria-live="polite"></span></div>
<p class="key">选中模块后，<b class="u">引用它的模块</b> 和 <b class="d">它引用的模块</b> 会在网格中标出。依赖按源码中的直接包含关系计算。</p>
<div class="layout"><div id="bands"></div><aside class="panel" aria-label="模块详情" id="inspector"></aside></div></section>
<section id="figures" hidden><h2 id="title"></h2><div class="zoom"><button class="small" id="minus" aria-label="缩小图表">−</button><button class="small" id="plus" aria-label="放大图表">＋</button><button class="small" id="reset">重置缩放</button><output id="scale"></output></div>
<div class="viewport" id="viewport">@@DIAGRAMS@@</div>
<div id="filters" class="controls"></div><div id="tables" class="tables"></div></section>
</main><script type="application/json" id="manifest">@@DATA@@</script>
<script>
'use strict';
const M = JSON.parse(document.getElementById('manifest').textContent);
const $ = id => document.getElementById(id);
const el = (tag, text, cls) => {
  const node = document.createElement(tag);
  if (text !== undefined) node.textContent = text;
  if (cls) node.className = cls;
  return node
};
const moduleMap = new Map(M.modules.map(m => [m.id, m]));
const peripheralIrqs = M.irqs.filter(x => x.priority >= 5 && x.priority <= 11);
const layers = [...new Set(M.modules.map(m => m.layer))];
const order = ['Task', 'Application', 'Device', 'Middleware/Algorithm', 'System', 'BSP'];
layers.sort((a, b) => order.indexOf(a) - order.indexOf(b));
const tones = {
  Task: '#1D4ED8',
  Application: '#1D4ED8',
  Device: '#0F766E',
  'Middleware/Algorithm': '#4338CA',
  System: '#B45309',
  BSP: '#334155'
};
const groups = {
  Task: '任务',
  Application: '应用',
  Device: '器件',
  'Middleware/Algorithm': '算法',
  System: '系统服务',
  BSP: '总线驱动'
};
const opt = (value, label) => {
  const o = el('option', label);
  o.value = value;
  return o
};
$('layer').append(opt('', '全部分组'), ...layers.map(v => opt(v, groups[v] || v)));
$('meta').textContent = 'STM32H723VGT6  ·  DM-MC02  ·  ' + M.commit;
let selected = (M.modules.find(m => m.name === 'BMI088') || M.modules[0]).id,
  view = 'modules',
  zoom = 100;

function relatives(id) {
  return [M.edges.filter(e => e.target === id).map(e => e.source), M.edges.filter(e => e.source === id).map(
    e => e.target)]
}

function matches(m) {
  const q = $('query').value.trim().toLowerCase();
  return (!$('layer').value || m.layer === $('layer').value) && [m.id, ...m.headers, ...m.symbols, ...m
    .signatures
  ].some(v => v.toLowerCase().includes(q))
}

function renderModules() {
  const visible = M.modules.filter(matches),
    bands = $('bands');
  if (visible.length && !visible.some(m => m.id === selected)) selected = visible[0].id;
  $('inspector').hidden = !visible.length;
  const [up, down] = relatives(selected);
  bands.replaceChildren();
  $('count').textContent = '显示 ' + visible.length + ' / ' + M.modules.length + ' 个节点 · 全图 ' + M.edges.length +
    ' 条依赖';
  if (!visible.length) bands.append(el('p', '没有匹配的模块。可更换关键词或选择其他分组。', 'empty'));
  for (const layer of layers) {
    const list = visible.filter(m => m.layer === layer);
    if (!list.length) continue;
    const section = el('section', undefined, 'band'),
      head = el('div', undefined, 'bandhead'),
      cards = el('div', undefined, 'cards');
    section.style.setProperty('--tone', tones[layer] || '#475569');
    head.append(el('i'), el('span', groups[layer] || layer), el('small', layer + ' · ' + list.length));
    section.append(head, cards);
    for (const m of list) {
      const button = el('button', undefined, 'module');
      button.classList.toggle('selected', m.id === selected);
      button.classList.toggle('up', up.includes(m.id));
      button.classList.toggle('down', down.includes(m.id));
      button.setAttribute('aria-pressed', String(m.id === selected));
      button.append(el('strong', m.name), el('small', m.files.length + ' 个源码文件'));
      button.onclick = () => {
        selected = m.id;
        renderModules();
        if (matchMedia('(max-width:850px)').matches) $('inspector').scrollIntoView({
          block: 'start'
        })
      };
      cards.append(button)
    }
    bands.append(section);
  }
  const m = moduleMap.get(selected),
    side = $('inspector');
  side.replaceChildren(el('h2', m.name), el('div', m.id, 'path'));
  for (const [label, ids] of [
      ['引用它的模块', up],
      ['它引用的模块', down]
    ]) {
    side.append(el('h3', label + ' · ' + ids.length));
    if (!ids.length) side.append(el('div', '当前源码清单内没有该方向的直接引用。', 'path'));
    for (const id of ids) {
      const b = el('button', moduleMap.get(id).name, 'rel');
      b.title = id;
      b.onclick = () => {
        selected = id;
        if (!matches(moduleMap.get(id))) {
          $('query').value = '';
          $('layer').value = ''
        }
        renderModules()
      };
      side.append(b)
    }
  }

  function detail(title, items, links = false, open = false) {
    const d = el('details'),
      rows = el('div', undefined, 'refs');
    d.open = open;
    d.append(el('summary', title + ' · ' + items.length), rows);
    for (const v of items) {
      const a = el(links ? 'a' : 'div', v);
      if (links) a.href = '../../' + v;
      rows.append(a)
    }
    side.append(d)
  }
  detail('头文件', m.headers, true, true);
  detail('全部源文件', m.files, true);
  detail('类型与符号', m.symbols);
  detail('公开声明摘要', m.signatures);
  const doc = el('a', m.doc);
  doc.href = '../../' + m.doc;
  side.append(el('h3', '模块文档'), doc);
}

function table(title, labels, rows) {
  const outer = el('div'),
    container = el('div', undefined, 'tablewrap'),
    t = el('table'),
    h = el('thead'),
    body = el('tbody'),
    tr = el('tr');
  for (const l of labels) tr.append(el('th', l));
  h.append(tr);
  t.append(h, body);
  for (const row of rows) {
    const r = el('tr');
    for (const cell of row) r.append(el('td', String(cell)));
    body.append(r)
  }
  if (!rows.length) {
    const r = el('tr'),
      c = el('td', '没有匹配的记录。');
    c.colSpan = labels.length;
    r.append(c);
    body.append(r)
  }
  container.append(t);
  outer.append(el('h3', title), container);
  $('tables').append(outer)
}

function filter(label, id, items) {
  const l = el('label', label),
    s = el('select');
  s.id = id;
  s.append(opt('', '全部'), ...items.map(x => opt(x, x)));
  s.onchange = () => renderTables();
  l.append(s);
  $('filters').append(l)
}

function renderTables() {
  $('tables').replaceChildren();
  if (view === 'tasks') {
    const pr = $('taskPr').value,
      irq = $('irqPr').value;
    table('RTOS 任务', ['线程名', '入口', 'CMSIS 优先级', '栈（字节）', '唤醒方式', '当前职责'], M.tasks.filter(t => !pr || t
      .priority === pr).map(t => [t.name, t.entry, t.priority, t.stack_bytes, t.trigger, t.duty]));
    table('外设 IRQ 抢占优先级', ['IRQ', '抢占优先级', '子优先级', '配置依据'], peripheralIrqs.filter(x => !irq || String(x
      .priority) === irq).map(x => [x.name, x.priority, x.subpriority, x.sources.join('、')]));
  } else if (view === 'memory') {
    table('链接器 MEMORY 区域', ['区域', '起始地址', '容量（字节）', '属性', '输出段'], M.regions.map(r => [r.name, r.origin, r
      .length, r.permissions, r.sections.join('、') || '未分配输出段'
    ]));
    for (const [cfg, map] of Object.entries(M.maps)) {
      if (!map.map_available) {
        $('tables').append(el('p', cfg + ' 的链接映射文件不存在。'));
        continue
      }
      table(cfg + ' 静态占用', ['区域', '字节', '区域使用率'], Object.entries(map.regions).map(([n, r]) => [n, r.used, r
        .percent.toFixed(2) + '%'
      ]));
      const details = el('details');
      details.append(el('summary', cfg + ' 的运行段和加载镜像'));
      const entries = Object.entries(map.regions).flatMap(([name, region]) => region.sections.map(s => [name,
        s.section, s.address, s.bytes
      ]));
      table('输出段明细', ['区域', '段名', '地址', '字节'], entries);
      details.append($('tables').lastElementChild);
      $('tables').append(details)
    }
  } else if (view === 'algorithms') {
    const category = $('category').value,
      form = $('form').value,
      alg = M.modules.filter(m => m.category && (!category || m.category === category) && (!form || m.form ===
        form));
    table('算法速查', ['算法', '功能组', '实现形态', '头文件'], alg.map(m => [m.name, m.category, m.form, m.headers.join(
      '、')]));
  }
}

function scaleTo(n) {
  zoom = Math.max(50, Math.min(250, n));
  const figure = document.querySelector('[data-figure="' + view + '"]');
  figure.style.width = zoom + '%';
  $('scale').value = zoom + '%';
  $('minus').disabled = zoom === 50;
  $('plus').disabled = zoom === 250
}

function changeView(next) {
  view = next;
  for (const b of document.querySelectorAll('.tab')) {
    if (b.dataset.view === view) b.setAttribute('aria-current', 'page');
    else b.removeAttribute('aria-current')
  }
  $('modules').hidden = view !== 'modules';
  $('figures').hidden = view === 'modules';
  if (view === 'modules') {
    renderModules();
    return
  }
  $('title').textContent = {
    tasks: '实时任务与中断',
    memory: 'STM32H7 内存与 DMA 边界',
    algorithms: '算法模块全景'
  } [view];
  for (const f of document.querySelectorAll('[data-figure]')) f.hidden = f.dataset.figure !== view;
  scaleTo(100);
  $('viewport').scrollLeft = 0;
  $('filters').replaceChildren();
  if (view === 'tasks') {
    filter('任务优先级', 'taskPr', [...new Set(M.tasks.map(t => t.priority))]);
    filter('中断抢占优先级', 'irqPr', [...new Set(peripheralIrqs.map(x => x.priority))].sort((a, b) => a - b))
  }
  if (view === 'algorithms') {
    const alg = M.modules.filter(m => m.category);
    filter('功能组', 'category', [...new Set(alg.map(m => m.category))]);
    filter('实现形态', 'form', [...new Set(alg.map(m => m.form))])
  }
  renderTables();
}
for (const b of document.querySelectorAll('.tab')) b.onclick = () => changeView(b.dataset.view);
$('query').oninput = renderModules;
$('layer').onchange = renderModules;
$('plus').onclick = () => scaleTo(zoom + 25);
$('minus').onclick = () => scaleTo(zoom - 25);
$('reset').onclick = () => scaleTo(100);
changeView('modules');
</script></body></html>
"""



def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="重新计算图集并与现有文件对比，不写入文件")
    args = parser.parse_args()
    manifest = build_manifest()
    if args.check:
        missing = [name for name, data in manifest["maps"].items() if not data["map_available"]]
        if missing:
            saved = json.loads((ASSETS / "architecture_manifest.json").read_text(encoding="utf-8"))
            for name in missing:
                manifest["maps"][name] = saved["maps"][name]
            print(f"本地缺少 {', '.join(missing)} 的 map，静态占用使用随仓库发布的记录。")
    svgs = render_svgs(manifest)
    outputs = {
        "architecture_manifest.json": json.dumps(manifest, ensure_ascii=False, indent=2),
        **svgs,
        "CAT_BSP_Architecture.html": render_html(manifest, svgs),
    }
    for name, contents in outputs.items():
        path = ASSETS / name
        data = (contents.rstrip("\n") + "\n").encode("utf-8")
        if args.check:
            if path.read_bytes() != data:
                parser.exit(1, f"架构文件需重新生成：{name}\n")
        else:
            path.write_bytes(data)
    if not args.check:
        print(f"已由当前工作树生成 {len(outputs)} 份架构文件。")


if __name__ == "__main__":
    main()
