#!/usr/bin/env python3
"""Validate V015.3 PDF readability, text and rendered pages."""

from __future__ import annotations

import hashlib
import json
import re
import subprocess
import tempfile
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
PDF = ROOT / "reports/V015_3_FULL_ENGINEERING_REPORT.pdf"
OUTPUT = ROOT / "runs/final/PDF_VALIDATION.json"


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while chunk := stream.read(1024 * 1024):
            digest.update(chunk)
    return digest.hexdigest()


def main():
    info = subprocess.run(
        ["pdfinfo", str(PDF)],
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    text = subprocess.run(
        ["pdftotext", str(PDF), "-"],
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    pages_match = re.search(r"Pages:\s+(\d+)", info)
    pages = int(pages_match.group(1)) if pages_match else 0
    rendered = []
    with tempfile.TemporaryDirectory(prefix="v0153_pdf_verify_") as directory:
        for page in sorted({1, max(1, pages // 2), max(1, pages)}):
            prefix = Path(directory) / f"page_{page}"
            subprocess.run(
                [
                    "pdftoppm",
                    "-png",
                    "-f",
                    str(page),
                    "-singlefile",
                    "-r",
                    "110",
                    str(PDF),
                    str(prefix),
                ],
                check=True,
            )
            image_path = prefix.with_suffix(".png")
            image = cv2.imread(str(image_path))
            rendered.append(
                {
                    "page": page,
                    "decoded": image is not None,
                    "shape": list(image.shape) if image is not None else None,
                    "pixel_std": (
                        float(image.std()) if image is not None else 0.0
                    ),
                }
            )
    checks = {
        "pdf_exists": PDF.is_file(),
        "page_count_at_least_4": pages >= 4,
        "a4_page_size": "595.304 x 841.89 pts" in info,
        "title_text_present": "RoboMaster 2027 Sentinel V015.3" in text,
        "status_text_present": (
            "V015_3_PARTIAL_ACCEPTANCE_REQUIRES_ATTENTION" in text
        ),
        "failure_language_present": "BLOCKED" in text and "FAIL" in text,
        "sampled_pages_render_and_nonblank": all(
            row["decoded"] and row["pixel_std"] > 5.0
            for row in rendered
        ),
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-PDF-VALIDATION-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_3_PDF_VALIDATION_PASS"
            if all(checks.values())
            else "V015_3_PDF_VALIDATION_FAIL"
        ),
        "pdf": {
            "path": str(PDF),
            "size_bytes": PDF.stat().st_size,
            "sha256": sha256(PDF),
            "pages": pages,
            "text_character_count": len(text),
        },
        "rendered_pages": rendered,
        "checks": checks,
    }
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))
    raise SystemExit(0 if all(checks.values()) else 1)


if __name__ == "__main__":
    main()
