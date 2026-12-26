"""Local experiment scaffolding, log triage and documentation checks."""

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import re
import tempfile
from urllib.parse import unquote


PROJECT = Path(__file__).resolve().parents[1]
OUTPUT = PROJECT.parent / "outputs" / "edgevision-pocket"
PARTS = [f"P{stage}-{letter}" for stage in range(9) for letter in "ABC"]
PATTERNS = {
    "sanitizer": r"(?:address|thread|leak|undefinedbehavior)sanitizer|runtime error:",
    "crash": r"segmentation fault|core dumped|deadlock|assertion .*failed",
    "uart": r"crc.{0,15}(?:bad|error|mismatch|fail)|bad crc|short write|断连|校验失败",
    "timeout": r"\b(?:timeout|timed out|stale|deadline missed)\b|超时|过期",
    "control": r"\b(?:unauthorized|limit hit|protection|wrong target)\b|越限|误换人",
    "error": r"\b(?:fatal|error|fail|failed|failure)\b|失败|异常",
}


def create_run(part, mode, root=OUTPUT):
    if part not in PARTS:
        raise ValueError("Unknown Part")
    now = datetime.now(timezone.utc)
    stage, letter = part.split("-")
    parent = root / stage / letter
    parent.mkdir(parents=True, exist_ok=True)
    stamp = now.strftime("%Y%m%dT%H%M%S.%fZ")
    folder = Path(tempfile.mkdtemp(prefix=stamp + "-", dir=parent))
    manifest = dict(
        run_id=folder.name, part=part, mode=mode, created_utc=now.isoformat(),
        status="NOT_RUN", device=None, firmware=None, revision=None, build_flags=[],
        config=None, inputs=[], commands=[], clock_source=None, exit_codes={},
        raw_files=[], skipped=[], cleanup=None, previous_run=None,
    )
    (folder / "manifest.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    (folder / "NOTES.md").write_text(
        f"# {part} · {folder.name} · {mode}\n\n"
        "- 目标、条件与预期　\n- 实际结果、退出码、原始路径　\n"
        "- 首错文件、行号、时刻与复现步骤　\n- 假设、区分实验与证据　\n"
        "- 问题编号、修复版本及复测目录　\n- 未决事项与可公开范围　\n",
        encoding="utf-8",
    )
    return folder


def scan(path):
    """Count matching lines without copying raw content into a conversation."""
    rules = [(name, re.compile(pattern, re.I)) for name, pattern in PATTERNS.items()]
    result = {}
    with path.open(encoding="utf-8-sig", errors="replace") as stream:
        for number, line in enumerate(stream, 1):
            for name, pattern in rules:
                if pattern.search(line):
                    hit = result.setdefault(name, {"first": number, "lines": 0})
                    hit["lines"] += 1
                    hit["last"] = number
                    break
    return result


def check(root=PROJECT):
    errors, ids, count = [], [], 0
    for path in sorted(root.rglob("*.md")):
        body = path.read_text(encoding="utf-8-sig")
        if path.parent == root / "docs" / "tasks":
            part_ids = re.findall(r"\*\*(P\d-[ABC]) 验收\*\*", body)
            if part_ids != [path.stem[:2] + "-" + suffix for suffix in "ABC"]:
                errors.append(f"Unexpected acceptance IDs in {path.name}")
            ids.extend(part_ids)
        for link in re.findall(r"\]\((<[^>]+>|[^)]+)\)", body):
            target = link.strip("<>").split("#", 1)[0]
            if not target or target.startswith(("https://", "http://", "mailto:")):
                continue
            count += 1
            if not (path.parent / unquote(target)).exists():
                errors.append(f"{path.name} -> {target}")
    table = (root / "docs" / "BENCHMARK_TEMPLATE.md").read_text(encoding="utf-8")
    if sorted(ids) != PARTS or sorted(re.findall(r"\| (P\d-[ABC]) \|", table)) != PARTS:
        errors.append("Task and benchmark IDs must match P0-A through P8-C")
    return {"local_links": count, "acceptance_ids": len(ids), "errors": errors}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    init = commands.add_parser("init")
    init.add_argument("part", choices=PARTS)
    init.add_argument("--mode", required=True, choices=("host", "pty", "replay", "x5"))
    commands.add_parser("scan").add_argument("path", type=Path)
    commands.add_parser("check")
    args = parser.parse_args()
    if args.action == "init":
        print(create_run(args.part, args.mode))
    elif args.action == "scan":
        print(json.dumps({"candidate_lines": scan(args.path)}, indent=2))
    else:
        result = check()
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return int(bool(result["errors"]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
