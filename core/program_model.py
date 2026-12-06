# host/core/program_model.py
from __future__ import annotations
from dataclasses import dataclass, field, asdict
import json
import os


@dataclass
class Instr:
    type: str
    params: dict = field(default_factory=dict)

    def label(self) -> str:
        """指令列表中显示的文字"""
        p = self.params
        match self.type:
            case "MOVJ":
                j = p.get("joints", {})
                parts = "  ".join(
                    f"{k}:{v:+.1f}°" for k, v in j.items()
                )
                return f"MoveJ    {parts}    spd={p.get('speed', 50)}%"
            case "GRIP":
                v = float(p.get("value", 0))
                state = "全闭" if v > 0.5 else "全开"
                return f"Gripper  {state}  ({v:.0%})"
            case "WAIT_DI":
                expect = "1(ON)" if p.get("value", True) else "0(OFF)"
                to = p.get("timeout", 0)
                to_str = f"  timeout={to}s" if to else "  永久等待"
                return f"WaitDI   addr={p.get('address', 0)}  expect={expect}{to_str}"
            case "SET_DO":
                val = "1(ON)" if p.get("value", False) else "0(OFF)"
                return f"SetDO    addr={p.get('address', 0)}  val={val}"
            case "WAIT_TIME":
                return f"WaitTime {p.get('seconds', 1.0):.2f} s"
            case "LABEL":
                return f"Label    '{p.get('name', '')}'"
            case "JUMP":
                return f"Jump  ──► '{p.get('target', '')}'"
            case "COMMENT":
                return f"//  {p.get('comment', '')}"
            case _:
                return f"{self.type}  {p}"


class Program:
    def __init__(self, name: str = "NewProgram"):
        self.name = name
        self.instructions: list[Instr] = []

    # ── 序列化 ───────────────────────────────────────
    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "instructions": [asdict(i) for i in self.instructions],
        }

    @classmethod
    def from_dict(cls, d: dict) -> Program:
        prog = cls(d.get("name", "Program"))
        prog.instructions = [
            Instr(type=i["type"], params=i.get("params", {}))
            for i in d.get("instructions", [])
        ]
        return prog

    # ── 文件操作 ─────────────────────────────────────
    def save(self, directory: str = "programs") -> str:
        os.makedirs(directory, exist_ok=True)
        # 文件名过滤非法字符
        safe = "".join(
            c for c in self.name if c.isalnum() or c in (" ", "_", "-")
        ).strip() or "program"
        path = os.path.join(directory, f"{safe}.json")
        with open(path, "w", encoding="utf-8") as f:
            json.dump(self.to_dict(), f, indent=2, ensure_ascii=False)
        return path

    @classmethod
    def load(cls, path: str) -> Program:
        with open(path, encoding="utf-8") as f:
            return cls.from_dict(json.load(f))

    # ── 工具方法 ─────────────────────────────────────
    def label_map(self) -> dict[str, int]:
        """返回 {标签名: 行号} 供执行引擎跳转用"""
        return {
            i.params.get("name"): idx
            for idx, i in enumerate(self.instructions)
            if i.type == "LABEL" and i.params.get("name")
        }

    def __len__(self):
        return len(self.instructions)

    def __repr__(self):
        return f"<Program '{self.name}' {len(self)} instrs>"
