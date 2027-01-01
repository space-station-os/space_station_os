"""Inline local scripts and optionally embed synthetic replay data for offline use."""
import argparse
import base64
import gzip
import json
from pathlib import Path
import re

SRC = Path(__file__).resolve().parents[1] / "src"
FILES = ["comparison.json", "cases.json"] + [
    f"{side}/{name}" for side in ("left", "right")
    for name in ("manifest.json", "mass.json", "summary.json", "frames.jsonl")
]


def pack(directories):
    html = (SRC / "replay.html").read_text(encoding="utf-8")
    records = {}
    for folder in directories:
        comparison = json.loads((folder / "comparison.json").read_text(encoding="utf-8"))
        if not comparison["comparable"] or comparison["execution_status"] != "COMPLETED":
            raise ValueError("Incomplete comparison")
        label = comparison["profile_id"] + " · " + " / ".join(comparison["case_ids"])
        if label in records:
            raise ValueError("Duplicate comparison")
        records[label] = {
            path: base64.b64encode(gzip.compress((folder/path).read_bytes(),
                                                compresslevel=3, mtime=0)).decode()
            for path in FILES
        }
    if records:
        data = json.dumps(records, ensure_ascii=True).replace("<", r"\u003c")
        html = html.replace("</head>", "<script>window.SVC_DATA=" + data + ";</script></head>")

    def inline(match):
        script = (SRC / match[1]).read_text(encoding="utf-8")
        return "<script>\n" + script + "\n</script>"

    return re.sub(r'<script src="(view/[a-z]+\.js)"></script>', inline, html)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("folders", type=Path, nargs="*")
    args = parser.parse_args()
    args.output.write_text(pack(args.folders), encoding="utf-8")
