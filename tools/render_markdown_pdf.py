#!/usr/bin/env python3
"""Render a Markdown engineering report to PDF through LibreOffice."""

from __future__ import annotations

import argparse
import html
import re
import subprocess
from pathlib import Path


def inline(text):
    value = html.escape(text)
    value = re.sub(r"`([^`]+)`", r"<code>\1</code>", value)
    return re.sub(r"\*\*([^*]+)\*\*", r"<strong>\1</strong>", value)


def markdown_to_html(markdown):
    lines = markdown.splitlines()
    output = []
    paragraph = []
    in_code = False
    code = []

    def flush():
        if paragraph:
            output.append("<p>" + inline(" ".join(paragraph)) + "</p>")
            paragraph.clear()

    index = 0
    while index < len(lines):
        line = lines[index]
        if line.startswith("```"):
            flush()
            if in_code:
                output.append("<pre>" + html.escape("\n".join(code)) + "</pre>")
                code.clear()
                in_code = False
            else:
                in_code = True
            index += 1
            continue
        if in_code:
            code.append(line)
            index += 1
            continue
        if line.startswith("|"):
            flush()
            rows = []
            while index < len(lines) and lines[index].startswith("|"):
                cells = [
                    cell.strip()
                    for cell in lines[index].strip().strip("|").split("|")
                ]
                if not all(
                    re.fullmatch(r":?-{3,}:?", cell) for cell in cells
                ):
                    rows.append(cells)
                index += 1
            if rows:
                output.append("<table>")
                output.append("<thead><tr>")
                output.extend(f"<th>{inline(cell)}</th>" for cell in rows[0])
                output.append("</tr></thead><tbody>")
                for row in rows[1:]:
                    output.append("<tr>")
                    output.extend(f"<td>{inline(cell)}</td>" for cell in row)
                    output.append("</tr>")
                output.append("</tbody></table>")
            continue
        stripped = line.strip()
        if not stripped:
            flush()
        elif stripped.startswith("# "):
            flush()
            output.append(f"<h1>{inline(stripped[2:])}</h1>")
        elif stripped.startswith("## "):
            flush()
            output.append(f"<h2>{inline(stripped[3:])}</h2>")
        elif stripped.startswith("- "):
            flush()
            output.append(f"<li>{inline(stripped[2:])}</li>")
        else:
            paragraph.append(stripped)
        index += 1
    flush()
    if code:
        output.append("<pre>" + html.escape("\n".join(code)) + "</pre>")
    return "\n".join(output)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    body = markdown_to_html(args.source.read_text(encoding="utf-8"))
    document = f"""<!doctype html><html><head><meta charset="utf-8">
<style>
@page {{ size: A4; margin: 18mm 17mm 20mm 17mm; }}
body {{ font-family: "Noto Sans CJK SC", sans-serif; font-size: 10.5pt;
        line-height: 1.55; color: #202020; }}
h1 {{ font-size: 20pt; border-bottom: 1.4px solid #555; padding-bottom: 5px; }}
h2 {{ font-size: 14pt; border-bottom: .6px solid #aaa; margin-top: 18px; }}
p {{ text-align: justify; }}
code {{ font-family: "DejaVu Sans Mono", monospace; background: #eee; }}
pre {{ font-family: "DejaVu Sans Mono", monospace; background: #f2f2f2;
       border: .5px solid #bbb; padding: 8px; white-space: pre-wrap; }}
table {{ border-collapse: collapse; width: 100%; font-size: 8.5pt; }}
th, td {{ border: .5px solid #999; padding: 4px; vertical-align: top;
          overflow-wrap: anywhere; }}
th {{ background: #e8e8e8; }}
</style></head><body>{body}</body></html>"""
    html_path = args.output.with_suffix(".html")
    html_path.write_text(document, encoding="utf-8")
    subprocess.run(
        [
            "libreoffice",
            "--headless",
            "--convert-to",
            "pdf",
            "--outdir",
            str(args.output.parent),
            str(html_path),
        ],
        check=True,
    )
    generated = args.output.parent / (html_path.stem + ".pdf")
    if generated != args.output:
        generated.replace(args.output)
    print(args.output)


if __name__ == "__main__":
    main()
