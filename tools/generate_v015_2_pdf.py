#!/usr/bin/env python3
"""Build the Chinese engineering report DOCX and convert it to PDF."""

from __future__ import annotations

import json
import os
import re
import subprocess
import tempfile
from pathlib import Path

from docx import Document
from docx.enum.section import WD_SECTION
from docx.enum.style import WD_STYLE_TYPE
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Pt, RGBColor


ROOT = Path(__file__).resolve().parents[1]
REPORT = ROOT / "reports/V015_2_FULL_ENGINEERING_REPORT.md"
OUTPUT = ROOT / "reports/V015_2_FULL_ENGINEERING_REPORT.pdf"


def set_font(run, name="Noto Serif CJK SC", size=None, bold=None):
    run.font.name = name
    run._element.rPr.rFonts.set(qn("w:eastAsia"), name)
    if size is not None:
        run.font.size = Pt(size)
    if bold is not None:
        run.bold = bold


def add_page_field(paragraph):
    paragraph.alignment = WD_ALIGN_PARAGRAPH.CENTER
    run = paragraph.add_run("第 ")
    set_font(run, size=9)
    begin = OxmlElement("w:fldChar")
    begin.set(qn("w:fldCharType"), "begin")
    instruction = OxmlElement("w:instrText")
    instruction.set(qn("xml:space"), "preserve")
    instruction.text = " PAGE "
    separate = OxmlElement("w:fldChar")
    separate.set(qn("w:fldCharType"), "separate")
    value = OxmlElement("w:t")
    value.text = "1"
    end = OxmlElement("w:fldChar")
    end.set(qn("w:fldCharType"), "end")
    run._r.extend([begin, instruction, separate, value, end])
    run2 = paragraph.add_run(" 页")
    set_font(run2, size=9)


def clean_inline(text):
    text = re.sub(r"`([^`]+)`", r"\1", text)
    text = re.sub(r"\*\*([^*]+)\*\*", r"\1", text)
    text = re.sub(r"\[([^\]]+)\]\([^)]+\)", r"\1", text)
    return text


def add_markdown(document, text):
    in_code = False
    code_lines = []
    for raw in text.splitlines():
        line = raw.rstrip()
        if line.startswith("```"):
            if in_code:
                paragraph = document.add_paragraph()
                paragraph.style = document.styles["Intense Quote"]
                run = paragraph.add_run("\n".join(code_lines))
                set_font(run, name="Noto Sans Mono", size=8.5)
                code_lines = []
                in_code = False
            else:
                in_code = True
            continue
        if in_code:
            code_lines.append(line)
            continue
        if not line:
            continue
        if line.startswith("### "):
            paragraph = document.add_heading(clean_inline(line[4:]), level=3)
        elif line.startswith("## "):
            paragraph = document.add_heading(clean_inline(line[3:]), level=2)
        elif line.startswith("# "):
            paragraph = document.add_heading(clean_inline(line[2:]), level=1)
        elif line.startswith("- "):
            paragraph = document.add_paragraph(
                clean_inline(line[2:]), style="List Bullet"
            )
        elif re.match(r"^\d+\.\s", line):
            paragraph = document.add_paragraph(
                clean_inline(re.sub(r"^\d+\.\s", "", line)),
                style="List Number",
            )
        else:
            paragraph = document.add_paragraph(clean_inline(line))
        for run in paragraph.runs:
            set_font(run)


def add_picture(document, path, caption, width_cm=16.0):
    if not path.is_file():
        return
    paragraph = document.add_paragraph()
    paragraph.alignment = WD_ALIGN_PARAGRAPH.CENTER
    paragraph.add_run().add_picture(str(path), width=Cm(width_cm))
    caption_paragraph = document.add_paragraph()
    caption_paragraph.alignment = WD_ALIGN_PARAGRAPH.CENTER
    run = caption_paragraph.add_run(caption)
    set_font(run, size=9)
    run.italic = True


def build(temp_docx):
    document = Document()
    section = document.sections[0]
    section.page_height = Cm(29.7)
    section.page_width = Cm(21.0)
    section.top_margin = Cm(2.2)
    section.bottom_margin = Cm(2.0)
    section.left_margin = Cm(2.2)
    section.right_margin = Cm(2.0)
    styles = document.styles
    normal = styles["Normal"]
    normal.font.name = "Noto Serif CJK SC"
    normal._element.rPr.rFonts.set(qn("w:eastAsia"), "Noto Serif CJK SC")
    normal.font.size = Pt(10)
    for name, size, color in (
        ("Title", 24, RGBColor(20, 20, 20)),
        ("Heading 1", 18, RGBColor(15, 15, 15)),
        ("Heading 2", 14, RGBColor(35, 35, 35)),
        ("Heading 3", 11, RGBColor(50, 50, 50)),
    ):
        style = styles[name]
        style.font.name = "Noto Sans CJK SC"
        style._element.rPr.rFonts.set(qn("w:eastAsia"), "Noto Sans CJK SC")
        style.font.size = Pt(size)
        style.font.color.rgb = color
        style.font.bold = name != "Title"

    header = section.header.paragraphs[0]
    header.alignment = WD_ALIGN_PARAGRAPH.RIGHT
    set_font(
        header.add_run("S-ROS-FUSION-01 V015.2 - 工程验收报告"),
        size=8,
    )
    add_page_field(section.footer.paragraphs[0])

    title = document.add_paragraph(style="Title")
    title.alignment = WD_ALIGN_PARAGRAPH.CENTER
    set_font(
        title.add_run("RoboMaster 2027 自主哨兵\nV015.2 完整工程报告"),
        name="Noto Sans CJK SC",
        size=24,
        bold=True,
    )
    subtitle = document.add_paragraph()
    subtitle.alignment = WD_ALIGN_PARAGRAPH.CENTER
    set_font(
        subtitle.add_run(
            "Isaac Sim 6.0.1 / ROS 2 Jazzy\n"
            "Headless LiDAR-IMU-Wheel SLAM 与雷视融合\n"
            "2026-11-28"
        ),
        size=12,
    )
    document.add_page_break()
    add_markdown(document, REPORT.read_text(encoding="utf-8"))
    document.add_heading("关键图像", level=1)
    add_picture(
        document,
        ROOT / "runs/robot_model/render/V015_2_ROBOT_MODEL_ISO.png",
        "图 1 - 从真实视觉 Mesh 和实时 TF 渲染的轻量机械模型",
    )
    add_picture(
        document,
        ROOT / "runs/lidar_geometry/POINTCLOUD_FRAME_COMPARISON.png",
        "图 2 - 原始 LiDAR 与 base_link/odom 变换一致性",
        17.0,
    )
    add_picture(
        document,
        ROOT / "runs/pose_graph/POSE_GRAPH_BEFORE_AFTER.png",
        "图 3 - 最终历史位姿图优化前后关键帧",
        15.0,
    )
    document.save(temp_docx)


def main():
    with tempfile.TemporaryDirectory(prefix="v0152_pdf_") as directory:
        directory = Path(directory)
        docx = directory / "V015_2_FULL_ENGINEERING_REPORT.docx"
        build(docx)
        env = dict(**os.environ)
        env["HOME"] = str(directory / "lo-home")
        subprocess.run(
            [
                "libreoffice",
                "--headless",
                "-env:UserInstallation=file://" + str(directory / "lo-profile"),
                "--convert-to",
                "pdf",
                "--outdir",
                str(OUTPUT.parent),
                str(docx),
            ],
            check=True,
            env=env,
            capture_output=True,
            text=True,
        )
    if not OUTPUT.is_file() or OUTPUT.stat().st_size < 10_000:
        raise RuntimeError("PDF conversion failed")
    info = subprocess.run(
        ["pdfinfo", str(OUTPUT)],
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    (ROOT / "runs/final/PDF_INFO.txt").write_text(info, encoding="utf-8")
    print(
        json.dumps(
            {
                "status": "V015_2_FULL_ENGINEERING_REPORT_PDF_GENERATED",
                "pdf": str(OUTPUT),
                "size_bytes": OUTPUT.stat().st_size,
                "info": info,
            }
        )
    )


if __name__ == "__main__":
    main()
