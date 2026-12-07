"""重命名 CMake 和 CubeMX 工程。用法：python RENAME_PROJECT.py [新工程名]"""

import argparse
from pathlib import Path
import re


ROOT = Path(__file__).resolve().parent
BSP = ROOT / "CubeMX_BSP"
CMAKE_NAME = r'(?m)^(\s*set\(CMAKE_PROJECT_NAME[ \t]+"?)([\w.-]+)(?="?\s*\))'


def read(path):
    # 保留 CubeMX 和本地编辑器使用的换行符。
    return path.read_bytes().decode("utf-8")


def replace_field(text, pattern, name, path):
    updated, count = re.subn(pattern, lambda m: m[1] + name, text)
    if count != 1:
        raise ValueError(f"{path} 中无法唯一确定工程名")
    return updated


def rename_project(name):
    if not re.fullmatch(r"[A-Za-z0-9_]+", name):
        raise ValueError("工程名只能包含字母、数字和下划线")

    iocs = list(BSP.glob("*.ioc"))
    if len(iocs) != 1:
        raise ValueError("CubeMX_BSP 中应有一个 .ioc 文件")
    ioc = iocs[0]
    target = ioc.with_name(name + ".ioc")
    if target.exists() and not target.samefile(ioc):
        raise ValueError(f"{target} 已存在")

    # 根工程决定 ELF 名称，CubeMX 子工程和 .ioc 可以使用另一个名称。
    root_cmake = ROOT / "CMakeLists.txt"
    bsp_cmake = BSP / "CMakeLists.txt"
    root_text = read(root_cmake)
    updates = {
        root_cmake: replace_field(root_text, CMAKE_NAME, name, root_cmake),
        bsp_cmake: replace_field(read(bsp_cmake), CMAKE_NAME, name, bsp_cmake),
    }
    old = re.search(CMAKE_NAME, root_text)[2]
    text = replace_field(read(ioc), r"(?m)^(ProjectManager\.ProjectName=)[^\r\n]*", name, ioc)
    updates[ioc] = replace_field(
        text, r"(?m)^(ProjectManager\.ProjectFileName=)[^\r\n]*", target.name, ioc
    )

    # 首次配置前这些文件可能不存在。只更新工程标识和 ELF 文件名，保留探针和构建目录。
    for relative in ("flash.cfg", ".vscode/launch.json", ".vscode/settings.json", ".lazy.lua"):
        path = ROOT / relative
        if not path.exists():
            continue
        text = read(path).replace(f"Project: {old}", f"Project: {name}")
        text = text.replace(f'"{old}: OpenOCD', f'"{name}: OpenOCD')
        updates[path] = re.sub(rf"(?<![\w.-]){re.escape(old)}\.elf\b", name + ".elf", text)

    for path, text in updates.items():
        path.write_bytes(text.encode("utf-8"))
    if ioc.name != target.name:
        ioc.rename(target)

    print(f"CMake 工程 {old} 和 CubeMX 工程 {ioc.stem} 已统一命名为 {name}")
    print("请重新配置并构建工程，例如 cmake --preset Debug 和 cmake --build --preset Debug")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name", nargs="?", help="新工程名")
    args = parser.parse_args()
    try:
        rename_project(args.name if args.name is not None else input("新工程名 > ").strip())
    except (OSError, ValueError, EOFError) as exc:
        parser.exit(1, f"重命名失败：{exc}\n")


if __name__ == "__main__":
    main()
