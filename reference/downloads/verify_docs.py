#!/usr/bin/env python3
"""在仓库中校验文档、离线图集、生成结果和工作树边界。只使用标准库。"""
from __future__ import annotations

import hashlib
import json
import math
import re
import shlex
import subprocess
import sys
import xml.etree.ElementTree as ET
from collections.abc import Callable, Iterator
from html.parser import HTMLParser
from pathlib import Path
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[2]
DOCS = ROOT / "docs"
ASSETS = ROOT / "Assets/Architecture"
GENERATOR = DOCS / "scripts/generate_architecture_diagrams.py"
PAGES = ("index.md", "architecture/overview.md", "architecture/memory_dma_rtos.md",
         "modules/bsp.md", "modules/devices.md", "modules/algorithms.md",
         "modules/system_and_apps.md", "guides/getting_started_and_porting.md")
DOC_FILES = (*PAGES, "README_LINKS_SNIPPET.md", "mkdocs_nav_snippet.yml",
             "scripts/generate_architecture_diagrams.py", "scripts/verify_docs.py")
SVG_FILES = ("01_layered_module_dependency.svg", "02_rtos_isr_dataflow.svg",
             "03_h7_memory_dma_map.svg", "04_algorithm_catalog_map.svg")
HTML = ASSETS / "CAT_BSP_Architecture.html"
MANIFEST = ASSETS / "architecture_manifest.json"
GENERATED = (MANIFEST, *(ASSETS / name for name in SVG_FILES), HTML)
BASELINE_EDITS = {"User_File/Device/Onboard/BMI088/bsp_bmi088.cpp",
                  "User_File/Device/Onboard/BMI088/bsp_bmi088.h", "User_File/System/IMU/sys_imu.cpp"}
BOUNDARY = {f"docs/{p}" for p in DOC_FILES} | {p.relative_to(ROOT).as_posix() for p in GENERATED}
FENCES = re.compile(r"^ {0,3}(`{3,}|~{3,})([^\n]*)\n(.*?)^ {0,3}\1[ \t]*$", re.M | re.S)
MD = sorted(DOCS.rglob("*.md"))


def require(condition: bool, message: str) -> None:
    if not condition:
        raise ValueError(message)


def read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def blocks(languages: set[str]) -> Iterator[tuple[Path, str]]:
    for path in MD:
        for match in FENCES.finditer(read(path)):
            if match[2].strip().lower() in languages:
                yield path, match[3]


def manifest() -> dict:
    return json.loads(read(MANIFEST))


def check_target(base: Path, raw: str, owner: Path) -> None:
    target = urlsplit(unquote(raw.replace("\\_", "_").strip("<>")))
    if target.scheme in {"https", "http", "mailto", "tel"} or target.netloc or not target.path:
        return
    path = (base / target.path).resolve()
    require(path.is_relative_to(ROOT) and path.exists(), f"{owner}: 找不到相对目标 {raw}")


def check_links() -> None:
    for file in DOC_FILES:
        require((DOCS / file).is_file(), f"缺少 docs/{file}")
    syntax = re.compile(r"\]\(\s*(?:<([^>\n]+)>|((?:\\.|[^\s()]|\([^()\n]*\))+))"
                        r"(?:\s+[\"'][^\n]*?[\"'])?\s*\)")
    for path in MD:
        content = read(path)
        # README 的两段可复制示例内的链接按粘贴后的根目录解析。
        pieces = [(path.parent, FENCES.sub("", content))]
        if path.name == "README_LINKS_SNIPPET.md":
            pieces.extend((ROOT, m[3]) for m in FENCES.finditer(content)
                          if m[2].strip().lower() in {"md", "markdown"})
        for base, fragment in pieces:
            for m in syntax.finditer(fragment):
                check_target(base, m[1] or m[2], path)
            for raw in re.findall(r"^\s{0,3}\[[^\]]+\]:\s*(<[^>]+>|\S+)", fragment, re.M):
                check_target(base, raw, path)
    nav = DOCS / "mkdocs_nav_snippet.yml"
    nav_targets = []
    for entry in re.findall(r"^\s*-[ \t]+([^\n]+)$", read(nav), re.M):
        # 此片段使用 MkDocs 的块列表语法，叶子可以是路径或「标题: 路径」。
        words = shlex.split(entry, comments=True)
        colon = next((i for i, word in enumerate(words) if word.endswith(":")), -1)
        target = " ".join(words[colon + 1:])
        if not target:
            continue
        nav_targets.append(target)
        check_target(DOCS, target, nav)
    require(set(nav_targets) == set(PAGES), "MkDocs 导航与八个内容页不一致")


def check_mermaid() -> None:
    diagrams = list(blocks({"mermaid"}))
    require(any(path.name == "overview.md" for path, _ in diagrams), "总览缺少启动流程图")
    for path, body in diagrams:
        lines = [line.strip() for line in body.splitlines() if line.strip()]
        require(bool(lines) and lines[0] == "graph TD", f"{path}: Mermaid 首行须为 graph TD")
        require(not re.search(r"^\s*(?:flowchart|sequenceDiagram|stateDiagram\w*|classDiagram|erDiagram)\b",
                              body, re.M), f"{path}: 出现不兼容的图种")
        decisions = set(re.findall(r"\b([A-Za-z_]\w*)\s*\{[^}\n]+\}", body))
        for node in decisions:
            outgoing = (r"\b" + re.escape(node) + r"(?:[ \t]*\{[^}\n]+\})?[ \t]*"
                        r"(?:(?:--+>|==+>|-\.+->)(?:[ \t]*\|([^|\n]*)\|)?"
                        r"|(?:--|==|-\.)[ \t]+([^|{};\n]*?)[ \t]*(?:--+>|==+>|\.->))")
            for edge in re.finditer(outgoing, body):
                label = (edge[1] or edge[2] or "").strip().strip("\"'").strip()
                require(bool(label), f"{path}: {node} 的条件边缺少标签")


def check_sources() -> None:
    m = manifest()
    for path in MD:
        for ref in re.findall(r"`((?:User_File|User_Config)/[^`\n]+)`", read(path)):
            require((ROOT / ref).exists(), f"{path}: 无此源码路径 {ref}")
    base = ROOT / "User_File/Middleware/Algorithm"
    actual = {f.parent.relative_to(base).as_posix() for f in base.rglob("*") if f.suffix in {".h", ".hpp", ".c", ".cpp"}}
    recorded = {n["id"].removeprefix("Middleware/Algorithm/") for n in m["modules"]
                if n["id"].startswith("Middleware/Algorithm/")}
    require(actual == recorded and len(actual) == 27, "算法目录、清单和规范数量不一致")
    catalog = read(DOCS / "modules/algorithms.md")
    for name in sorted(actual):
        require(any(f.relative_to(ROOT).as_posix() in catalog for f in (base / name).iterdir()
                    if f.suffix in {".h", ".hpp"}), f"算法文档缺少 {name} 的实际头文件路径")
    for header, doc, symbols in [
        ("Device/Onboard/BMI088/bsp_bmi088.h", "devices", ("Set_VQF_Config", "Set_Calibration", "Set_Mount_Rotation")),
        ("System/Health/sys_health.h", "system_and_apps", ("Sys_Health_Register_Motor", "Sys_Health_Is_Safe", "SYS_HEALTH_ABI_VERSION")),
    ]:
        source, description = read(ROOT / "User_File" / header), read(DOCS / "modules" / (doc + ".md"))
        for symbol in symbols:
            pattern = r"\b" + re.escape(symbol) + r"\b"
            require(re.search(pattern, source) and re.search(pattern, description), f"{doc}: 源码与文档缺少 {symbol}")
    require({t["file"] for t in m["tasks"]} ==
            {p.relative_to(ROOT).as_posix() for p in (ROOT / "User_File/Task").glob("*.cpp")},
            "任务清单未覆盖当前 Task 源文件")

    check_architecture_tables(m)


def check_architecture_tables(data: dict) -> None:
    """对照清单复核手写表内的任务参数、链接器容量和已有映射。"""
    page = read(DOCS / "architecture/memory_dma_rtos.md")
    rows = [tuple(cell.strip().strip("`") for cell in line.strip("|").split("|"))
            for line in page.splitlines() if line.startswith("|")]
    for task in data["tasks"]:
        expected = (task["name"], task["entry"], task["priority"], str(task["stack_bytes"]))
        require(any(r[:4] == expected for r in rows), f"任务表与清单不符：{task['name']}")
    for region in data["regions"]:
        name = region["name"]
        layout = (name, region["origin"], f"{region['length'] // 1024} KiB", region["permissions"])
        require(any(r[:4] == layout for r in rows), f"内存布局表与清单不符：{name}")
        for index, preset in enumerate(("Release", "Debug"), 1):
            mapping = data["maps"][preset]
            if not mapping["map_available"]:
                continue
            stats = mapping["regions"][name]
            value = next((r[index] for r in rows if len(r) == 3 and r[0] == name), "")
            numbers = re.fullmatch(r"(\d+) B（([\d.]+)%）", value)
            require(numbers and int(numbers[1]) == stats["used"]
                    and float(numbers[2]) == float(f"{stats['percent']:.2f}"),
                    f"{preset} 的 {name} 静态占用与清单不符")


def check_examples() -> None:
    forbidden = {
        "禁用的 C++ 或 RTOS 写法": r"\b(?:auto|new|delete|static_cast|reinterpret_cast|xTaskCreate\w*|vTaskDelay\w*)\b|\benum\s+class\b|\bstd\s*::\s*vector\b",
        "范围 for": r"\bfor\s*\([^;()]*?(?<!:):(?!:)",
        "lambda": r"\[[\w\s,=&*]*\]\s*(?:\([^;{}]*\)\s*)?(?:mutable\s*)?(?:->[^{};]*)?\{",
        "缺少 f 后缀的浮点字面量": r"(?<![\w.])(?:\d+\.\d*|\.\d+)(?:[eE][+-]?\d+)?(?![\w.])|(?<![\w.])\d+[eE][+-]?\d+(?![\w.])",
        "无符号整数字面量后缀": r"\b(?:0[xX][0-9A-Fa-f]+|\d+)(?:[uU][lL]*|[lL]+[uU])\b",
        "双精度数学函数": r"\b(?:fabs|sqrt|sin|cos|exp|fmod)\s*\(",
        "直接包含 FreeRTOS 头文件": r'#\s*include\s*[<"](?:FreeRTOS|task|queue|semphr|event_groups|timers)\.h[>"]',
    }
    for path, body in blocks({"c", "cpp", "c++", "cc", "cxx"}):
        code = re.sub(r"/\*.*?\*/|//[^\n]*", "", body, flags=re.S)
        for label, pattern in forbidden.items():
            hit = re.search(pattern, code)
            require(not hit, f"{path}: {label}（{hit[0] if hit else ''}）")


def check_svg() -> None:
    m = manifest()
    names = [
        ("PowerControl", "BMI088"), ("BMI088",),
        ("RAM_DMA", "heap_5"),
        tuple(n["name"] for n in m["modules"] if n["id"].startswith("Middleware/Algorithm/")),
    ]
    for filename, required in zip(SVG_FILES, names):
        root = ET.parse(ASSETS / filename).getroot()
        require(root.tag == "{http://www.w3.org/2000/svg}svg", f"{filename}: XML 根元素必须为 SVG")
        box = [float(s) for s in re.split(r"[\s,]+", root.attrib.get("viewBox", "").strip()) if s]
        require(len(box) == 4 and all(math.isfinite(x) for x in box) and min(box[2:]) > 0,
                f"{filename}: viewBox 无效")
        text = "\n".join("".join(el.itertext()) for el in root.iter("{http://www.w3.org/2000/svg}text"))
        for name in required:
            require(name in text, f"{filename}: 可见文字缺少 {name}")


def inline_resource(url: str) -> None:
    url = url.strip()
    require(not url or url.lower().startswith(("data:", "#")), f"HTML 含非内嵌资源 {url}")


def check_css(css: str) -> None:
    css = re.sub(r"/\*.*?\*/", "", css, flags=re.S)
    urls = (r"""\burl\s*\(\s*(?:"([^"]*)"|'([^']*)'|([^)]*))\s*\)"""
            r"""|@import\s+(?:"([^"]*)"|'([^']*)')""")
    for match in re.finditer(urls, css, re.I):
        inline_resource(next(value for value in match.groups() if value is not None))


def check_srcset(value: str) -> None:
    # 候选 URL 可以是含逗号的 data URI。先读 URL，再跳过到分隔逗号的密度或宽度描述符。
    remaining = value.lstrip(", \t\r\n\f")
    while remaining:
        url = remaining.split(maxsplit=1)[0]
        inline_resource(url.rstrip(","))
        remaining = remaining[len(url):]
        if not url.endswith(","):
            remaining = remaining.partition(",")[2]
        remaining = remaining.lstrip(", \t\r\n\f")


class OfflinePage(HTMLParser):
    def __init__(self) -> None:
        super().__init__()
        self.payloads: list[str] = []
        self.capture = False
        self.in_style = False

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        values = dict(attrs)
        if tag == "script":
            self.capture = values.get("type") == "application/json" and values.get("id") == "manifest"
            if self.capture:
                self.payloads.append("")
        if tag == "style":
            self.in_style = True
        if values.get("style"):
            check_css(values["style"])
        if tag in {"img", "source", "link"}:
            check_srcset(values.get("srcset") or values.get("imagesrcset") or "")
        resources = {"script": "src", "link": "href", "img": "src", "iframe": "src",
                     "object": "data", "embed": "src", "source": "src", "image": "href", "use": "href",
                     "audio": "src", "video": "src", "track": "src"}
        for key in (resources.get(tag), "xlink:href" if tag in {"image", "use"} else None,
                    "poster" if tag == "video" else None):
            url = values.get(key) if key else None
            if url:
                inline_resource(url)

    def handle_data(self, data: str) -> None:
        if self.capture:
            self.payloads[-1] += data
        if self.in_style:
            check_css(data)

    def handle_endtag(self, tag: str) -> None:
        if tag == "script":
            self.capture = False
        if tag == "style":
            self.in_style = False


def check_offline() -> None:
    source = read(HTML)
    parser = OfflinePage()
    parser.feed(source)
    parser.close()
    require(len(parser.payloads) == 1 and json.loads(parser.payloads[0]) == manifest(),
            "HTML 内嵌 JSON 与源清单不同")


def fingerprints() -> dict[str, str]:
    return {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in GENERATED}


def check_worktree() -> tuple[str, ...]:
    status = subprocess.check_output(["git", "--no-optional-locks", "status", "-s", "-z", "-uall"],
                                     cwd=ROOT).decode().split("\0")
    for entry in filter(None, status):
        state, path = entry[:2], entry[3:]
        if path in BOUNDARY or (path in BASELINE_EDITS and state == " M"):
            continue
        require(state == "??" and path.startswith("Audit_20261130/"), f"工作树出现边界外变动：{entry}")
    return tuple(filter(None, status))


def protected_fingerprints() -> dict[str, str]:
    audit = ROOT / "Audit_20261130"
    paths = [*(ROOT / path for path in BASELINE_EDITS), ASSETS / "H7_BSP.svg",
             ASSETS / "H7_BSP.html", audit, *audit.rglob("*")]
    result = {}
    for path in paths:
        if path.is_symlink():
            value = f"link:{path.readlink()}"
        elif path.is_dir():
            value = "directory"
        elif path.is_file():
            value = hashlib.sha256(path.read_bytes()).hexdigest()
        else:
            continue
        result[path.relative_to(ROOT).as_posix()] = value
    return result


def check_repeat() -> None:
    initial_status = check_worktree()
    protected = protected_fingerprints()
    before = fingerprints()
    runs = []
    for _ in range(2):
        subprocess.run([sys.executable, "-B", str(GENERATOR)], cwd=ROOT, check=True)
        require(check_worktree() == initial_status, "生成前后的 Git 工作树状态不同")
        current = protected_fingerprints()
        changed = sorted(p for p in protected.keys() | current.keys() if protected.get(p) != current.get(p))
        require(not changed, f"生成期间受保护路径发生变化：{', '.join(changed)}")
        runs.append(fingerprints())
    require(runs[0] == runs[1], "两次生成的 SHA256 不同")
    require(runs[0] == before, "磁盘上的图集已过期或被修改；现已重新生成，请复核后再运行校验")


def main() -> int:
    checks: tuple[tuple[str, Callable[[], None]], ...] = (
        ("Markdown 相对链接与 MkDocs 导航", check_links), ("Mermaid 图种与条件边", check_mermaid),
        ("源码路径、算法与关键接口", check_sources), ("C with Classes 示例", check_examples),
        ("SVG 结构与模块覆盖", check_svg), ("离线 HTML 及嵌入清单", check_offline),
        ("工作区边界与生成幂等性", check_repeat))
    failed = 0
    for index, (label, check) in enumerate(checks, 1):
        try:
            check()
        except (ValueError, KeyError, OSError, ET.ParseError, subprocess.CalledProcessError) as exc:
            print(f"[{index}/7] 失败 · {label}\n  {exc}", flush=True)
            failed += 1
        else:
            print(f"[{index}/7] 通过 · {label}", flush=True)
    return int(failed != 0)


if __name__ == "__main__":
    sys.exit(main())

