#!/usr/bin/env python3
"""Render the V015.3 engineering Markdown report as a verified PDF."""

from __future__ import annotations

import html
import re
from pathlib import Path

from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.cidfonts import UnicodeCIDFont
from reportlab.platypus import (
    Code,
    PageBreak,
    Paragraph,
    Preformatted,
    SimpleDocTemplate,
    Spacer,
    Table,
    TableStyle,
)


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "reports/V015_3_FULL_ENGINEERING_REPORT.md"
OUTPUT = ROOT / "reports/V015_3_FULL_ENGINEERING_REPORT.pdf"


def clean_inline(text):
    text = text.replace("`", "")
    text = re.sub(r"\*\*(.*?)\*\*", r"\1", text)
    return html.escape(text)


def footer(canvas, document):
    canvas.saveState()
    canvas.setStrokeColor(colors.HexColor("#A0A0A0"))
    canvas.setLineWidth(0.4)
    canvas.line(18 * mm, 15 * mm, 192 * mm, 15 * mm)
    canvas.setFont("STSong-Light", 8)
    canvas.setFillColor(colors.HexColor("#555555"))
    canvas.drawString(18 * mm, 10 * mm, "Sentry V015.3 Engineering Report")
    canvas.drawRightString(
        192 * mm, 10 * mm, f"Page {document.page}"
    )
    canvas.restoreState()


def parse_table(lines):
    rows = []
    for line in lines:
        cells = [
            cell.strip()
            for cell in line.strip().strip("|").split("|")
        ]
        if all(re.fullmatch(r":?-{3,}:?", cell) for cell in cells):
            continue
        rows.append(cells)
    return rows


def main():
    pdfmetrics.registerFont(UnicodeCIDFont("STSong-Light"))
    styles = getSampleStyleSheet()
    styles.add(
        ParagraphStyle(
            name="CNBody",
            parent=styles["BodyText"],
            fontName="STSong-Light",
            fontSize=9.5,
            leading=15,
            spaceAfter=5,
            wordWrap="CJK",
        )
    )
    styles.add(
        ParagraphStyle(
            name="CNH1",
            parent=styles["Heading1"],
            fontName="STSong-Light",
            fontSize=18,
            leading=24,
            spaceBefore=8,
            spaceAfter=10,
            textColor=colors.HexColor("#202020"),
        )
    )
    styles.add(
        ParagraphStyle(
            name="CNH2",
            parent=styles["Heading2"],
            fontName="STSong-Light",
            fontSize=13,
            leading=19,
            spaceBefore=10,
            spaceAfter=6,
            textColor=colors.HexColor("#303030"),
        )
    )
    styles.add(
        ParagraphStyle(
            name="CNSmall",
            parent=styles["BodyText"],
            fontName="STSong-Light",
            fontSize=8,
            leading=11,
            wordWrap="CJK",
        )
    )
    document = SimpleDocTemplate(
        str(OUTPUT),
        pagesize=A4,
        rightMargin=17 * mm,
        leftMargin=17 * mm,
        topMargin=18 * mm,
        bottomMargin=21 * mm,
        title="Sentry V015.3 Full Engineering Report",
        author="Codex",
    )
    lines = SOURCE.read_text(encoding="utf-8").splitlines()
    story = []
    index = 0
    in_code = False
    code_lines = []
    while index < len(lines):
        line = lines[index]
        if line.startswith("```"):
            if in_code:
                story.append(
                    Preformatted(
                        "\n".join(code_lines),
                        styles["CNSmall"],
                        maxLineLength=100,
                    )
                )
                story.append(Spacer(1, 4))
                code_lines = []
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
            table_lines = []
            while index < len(lines) and lines[index].startswith("|"):
                table_lines.append(lines[index])
                index += 1
            rows = parse_table(table_lines)
            if rows:
                column_count = max(len(row) for row in rows)
                padded = [
                    row + [""] * (column_count - len(row)) for row in rows
                ]
                data = [
                    [
                        Paragraph(clean_inline(cell), styles["CNSmall"])
                        for cell in row
                    ]
                    for row in padded
                ]
                table = Table(
                    data,
                    colWidths=[176 * mm / column_count] * column_count,
                    repeatRows=1,
                )
                table.setStyle(
                    TableStyle(
                        [
                            (
                                "BACKGROUND",
                                (0, 0),
                                (-1, 0),
                                colors.HexColor("#E8E8E8"),
                            ),
                            (
                                "GRID",
                                (0, 0),
                                (-1, -1),
                                0.35,
                                colors.HexColor("#A0A0A0"),
                            ),
                            ("VALIGN", (0, 0), (-1, -1), "TOP"),
                            ("LEFTPADDING", (0, 0), (-1, -1), 3),
                            ("RIGHTPADDING", (0, 0), (-1, -1), 3),
                            ("TOPPADDING", (0, 0), (-1, -1), 3),
                            ("BOTTOMPADDING", (0, 0), (-1, -1), 3),
                        ]
                    )
                )
                story.extend([table, Spacer(1, 6)])
            continue
        stripped = line.strip()
        if not stripped:
            story.append(Spacer(1, 3))
        elif stripped.startswith("# "):
            story.append(
                Paragraph(clean_inline(stripped[2:]), styles["CNH1"])
            )
        elif stripped.startswith("## "):
            story.append(
                Paragraph(clean_inline(stripped[3:]), styles["CNH2"])
            )
        elif stripped.startswith("- "):
            story.append(
                Paragraph(
                    "&#8226; " + clean_inline(stripped[2:]),
                    styles["CNBody"],
                )
            )
        elif re.match(r"^\d+\.\s", stripped):
            story.append(
                Paragraph(clean_inline(stripped), styles["CNBody"])
            )
        else:
            story.append(
                Paragraph(clean_inline(stripped), styles["CNBody"])
            )
        index += 1
    if code_lines:
        story.append(Preformatted("\n".join(code_lines), styles["CNSmall"]))
    story.insert(
        1,
        Paragraph(
            "Generated from machine-readable V015.3 receipts",
            ParagraphStyle(
                name="Subtitle",
                parent=styles["CNSmall"],
                alignment=TA_CENTER,
                textColor=colors.HexColor("#555555"),
                spaceAfter=12,
            ),
        ),
    )
    document.build(story, onFirstPage=footer, onLaterPages=footer)
    print(OUTPUT)


if __name__ == "__main__":
    main()
