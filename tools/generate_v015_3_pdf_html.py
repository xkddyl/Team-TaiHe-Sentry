#!/usr/bin/env python3
"""Convert the V015.3 Markdown report to PDF through LibreOffice HTML."""

from __future__ import annotations

import html
import re
import subprocess
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "reports/V015_3_FULL_ENGINEERING_REPORT.md"
TEMP_HTML = ROOT / "reports/V015_3_FULL_ENGINEERING_REPORT.html"
FINAL_PDF = ROOT / "reports/V015_3_FULL_ENGINEERING_REPORT.pdf"


def inline(text):
    escaped = html.escape(text)
    escaped = re.sub(r"`([^`]+)`", r"<code>\1</code>", escaped)
    escaped = re.sub(r"\*\*([^*]+)\*\*", r"<strong>\1</strong>", escaped)
    return escaped


def table_html(lines):
    rows = []
    for line in lines:
        cells = [
            cell.strip()
            for cell in line.strip().strip("|").split("|")
        ]
        if all(re.fullmatch(r":?-{3,}:?", cell) for cell in cells):
            continue
        rows.append(cells)
    if not rows:
        return ""
    output = ["<table>"]
    output.append("<thead><tr>")
    output.extend(f"<th>{inline(cell)}</th>" for cell in rows[0])
    output.append("</tr></thead><tbody>")
    for row in rows[1:]:
        output.append("<tr>")
        output.extend(f"<td>{inline(cell)}</td>" for cell in row)
        output.append("</tr>")
    output.append("</tbody></table>")
    return "".join(output)


def markdown_to_html(markdown):
    lines = markdown.splitlines()
    output = []
    index = 0
    in_code = False
    code_lines = []
    paragraph = []

    def flush_paragraph():
        if paragraph:
            output.append(
                "<p>" + inline(" ".join(paragraph)) + "</p>"
            )
            paragraph.clear()

    while index < len(lines):
        line = lines[index]
        if line.startswith("```"):
            flush_paragraph()
            if in_code:
                output.append(
                    "<pre>" + html.escape("\n".join(code_lines)) + "</pre>"
                )
                code_lines.clear()
                in_code = False
            else:
                in_code = True
            index += 1
            continue
        if in_code:
            code_lines.append(line)
            index += 1
            continue
        if line.startswith("|"):
            flush_paragraph()
            table_lines = []
            while index < len(lines) and lines[index].startswith("|"):
                table_lines.append(lines[index])
                index += 1
            output.append(table_html(table_lines))
            continue
        stripped = line.strip()
        if not stripped:
            flush_paragraph()
        elif stripped.startswith("# "):
            flush_paragraph()
            output.append(f"<h1>{inline(stripped[2:])}</h1>")
        elif stripped.startswith("## "):
            flush_paragraph()
            output.append(f"<h2>{inline(stripped[3:])}</h2>")
        elif stripped.startswith("- "):
            flush_paragraph()
            output.append(f"<li>{inline(stripped[2:])}</li>")
        elif re.match(r"^\d+\.\s", stripped):
            flush_paragraph()
            output.append(f"<li>{inline(stripped)}</li>")
        else:
            paragraph.append(stripped)
        index += 1
    flush_paragraph()
    if code_lines:
        output.append("<pre>" + html.escape("\n".join(code_lines)) + "</pre>")
    return "\n".join(output)


def main():
    body = markdown_to_html(SOURCE.read_text(encoding="utf-8"))
    document = f"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>Sentry V015.3 Full Engineering Report</title>
<style>
@page {{ size: A4; margin: 18mm 17mm 20mm 17mm; }}
body {{
  font-family: "Noto Sans CJK SC", "Droid Sans Fallback", sans-serif;
  color: #202020; font-size: 10.5pt; line-height: 1.55;
}}
h1 {{ font-size: 20pt; color: #111; border-bottom: 1.5px solid #555;
      padding-bottom: 5px; page-break-after: avoid; }}
h2 {{ font-size: 14pt; color: #222; margin-top: 18px;
      border-bottom: 0.6px solid #aaa; page-break-after: avoid; }}
p {{ margin: 5px 0 7px; text-align: justify; }}
li {{ margin: 2px 0 3px 16px; }}
code {{ font-family: "DejaVu Sans Mono", monospace; background: #eee;
        font-size: 8.5pt; padding: 1px 3px; }}
pre {{ font-family: "DejaVu Sans Mono", monospace; background: #f2f2f2;
       border: 0.5px solid #bbb; padding: 8px; white-space: pre-wrap;
       font-size: 8.5pt; page-break-inside: avoid; }}
table {{ border-collapse: collapse; width: 100%; margin: 7px 0 10px;
         font-size: 8.5pt; page-break-inside: auto; }}
th, td {{ border: 0.5px solid #999; padding: 4px; vertical-align: top;
          overflow-wrap: anywhere; }}
th {{ background: #e8e8e8; font-weight: 700; }}
tr {{ page-break-inside: avoid; }}
</style>
</head>
<body>
{body}
</body>
</html>
"""
    TEMP_HTML.write_text(document, encoding="utf-8")
    subprocess.run(
        [
            "libreoffice",
            "--headless",
            "--convert-to",
            "pdf",
            "--outdir",
            str(SOURCE.parent),
            str(TEMP_HTML),
        ],
        check=True,
    )
    generated = SOURCE.parent / (TEMP_HTML.stem + ".pdf")
    if generated != FINAL_PDF:
        generated.replace(FINAL_PDF)
    info = subprocess.run(
        ["pdfinfo", str(FINAL_PDF)],
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    text = subprocess.run(
        ["pdftotext", str(FINAL_PDF), "-"],
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    if "RoboMaster 2027 Sentinel V015.3" not in text:
        raise RuntimeError("PDF title text is missing after conversion")
    if "V015_3_PARTIAL_ACCEPTANCE_REQUIRES_ATTENTION" not in text:
        raise RuntimeError("PDF acceptance status is missing")
    print(info)
    print(f"verified_text_chars={len(text)}")


if __name__ == "__main__":
    main()
