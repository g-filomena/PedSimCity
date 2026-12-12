"""Builds the ODDs in this folder into PDFs, for CoMSES and for readers without a Markdown viewer.

    python build.py            # every <module>.md -> pdf/<module>.pdf
    python build.py night      # one

Markdown -> HTML with pandoc, HTML -> PDF with headless Microsoft Edge or Chrome (no LaTeX needed).
pandoc is found on PATH or named by $PANDOC; the browser by $BROWSER or its usual install path.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT = HERE / "pdf"
ORDER = ["core", "activity", "night", "cityimage", "empirical"]
BROWSERS = [
    r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
    r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
    r"C:\Program Files\Google\Chrome\Application\chrome.exe",
    "/usr/bin/chromium", "/usr/bin/google-chrome",
    "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
]
CSS = """
body { font-family: "Helvetica Neue", Arial, sans-serif; font-size: 10.5pt; line-height: 1.45;
       max-width: 46em; margin: 2em auto; color: #111; }
h1 { font-size: 15pt; margin-top: 1.6em; text-transform: uppercase; letter-spacing: .02em; }
h2 { font-size: 12pt; margin-top: 1.3em; }
header h1.title { font-size: 20pt; text-transform: none; margin-bottom: .2em; }
p.author { margin-top: 0; font-weight: bold; }
table { border-collapse: collapse; margin: 1em 0; font-size: 9.5pt; width: 100%; }
th { text-align: left; border-bottom: 1.5px solid #111; padding: .25em .5em; }
td { border-bottom: .5px solid #bbb; padding: .25em .5em; vertical-align: top; }
code { font-size: 9pt; }
@page { size: A4; margin: 18mm; }
"""


def browser() -> str:
    found = os.environ.get("BROWSER") or next((b for b in BROWSERS if Path(b).exists()), None)
    if not found:
        raise SystemExit("no Edge or Chrome found: name one in $BROWSER")
    return found


def build(name: str, pandoc: str, chrome: str) -> None:
    source = HERE / f"{name}.md"
    OUT.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        css = Path(tmp) / "odd.css"
        css.write_text(CSS, encoding="utf-8")
        html = Path(tmp) / f"{name}.html"
        subprocess.run([pandoc, str(source), "--standalone", "--embed-resources", "--css", str(css),
                        "--metadata", "lang=en-GB", "-o", str(html)], check=True)
        pdf = OUT / f"{name}.pdf"
        subprocess.run([chrome, "--headless=new", "--disable-gpu", "--no-pdf-header-footer",
                        f"--print-to-pdf={pdf}", html.as_uri()], check=True,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=120)
    print(f"{source.name} -> {pdf.relative_to(HERE)} ({pdf.stat().st_size / 1e3:.0f} kB)")


def main() -> None:
    pandoc = os.environ.get("PANDOC") or shutil.which("pandoc")
    if not pandoc:
        raise SystemExit("pandoc not found: put it on PATH or name it in $PANDOC")
    chrome = browser()
    for name in sys.argv[1:] or ORDER:
        build(name, pandoc, chrome)


if __name__ == "__main__":
    main()
