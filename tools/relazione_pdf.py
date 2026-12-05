"""Genera RELAZIONE.pdf (A4) da RELAZIONE.md: Markdown -> HTML con un foglio di stile -> PDF con Chrome o Edge headless.
Stampa il numero di pagine: la relazione deve starci in due.
Serve il pacchetto `markdown` (solo per questo strumento, non per la soluzione): pip install markdown
Uso: python tools/relazione_pdf.py"""
import pathlib
import re
import shutil
import subprocess
import sys

import markdown

RADICE = pathlib.Path(__file__).resolve().parent.parent
BROWSER = ["C:/Program Files/Google/Chrome/Application/chrome.exe",
           "C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe",
           "google-chrome", "chromium", "chromium-browser"]

STILE = """
@page { size: A4; margin: 15mm 16mm 14mm 16mm; }
body { font-family: "Segoe UI", "Helvetica Neue", Arial, sans-serif; font-size: 10pt; line-height: 1.30;
       color: #1d2330; }
h1 { font-size: 15pt; margin: 0 0 4pt 0; color: #14305c; }
h2 { font-size: 11pt; margin: 9pt 0 3pt 0; color: #14305c; border-bottom: 1px solid #c9d3e3; padding-bottom: 1pt; }
p { margin: 0 0 4pt 0; }
ul, ol { margin: 0 0 4pt 0; padding-left: 15pt; }
li { margin: 0 0 2pt 0; }
code { font-family: Consolas, "DejaVu Sans Mono", monospace; font-size: 8.8pt; background: #f1f3f7; padding: 0 2px;
       border-radius: 2px; }
table { border-collapse: collapse; width: 100%; margin: 3pt 0 5pt 0; font-size: 8.9pt; }
th, td { border: 1px solid #c9d3e3; padding: 2pt 5pt; text-align: left; vertical-align: top; }
th { background: #eaf0f8; }
"""


def trova_browser():
    for b in BROWSER:
        percorso = b if pathlib.Path(b).exists() else shutil.which(b)
        if percorso:
            return percorso
    sys.exit("serve Chrome, Chromium o Edge per stampare il PDF")


def main():
    testo = (RADICE / "RELAZIONE.md").read_text(encoding="utf-8")
    corpo = markdown.markdown(testo, extensions=["tables"])
    html = RADICE / "out" / "relazione.html"
    html.parent.mkdir(exist_ok=True)
    html.write_text(f'<!DOCTYPE html><html lang="it"><head><meta charset="utf-8"><style>{STILE}</style></head>'
                    f"<body>{corpo}</body></html>", encoding="utf-8")
    pdf = RADICE / "RELAZIONE.pdf"
    subprocess.run([trova_browser(), "--headless", "--disable-gpu", "--no-pdf-header-footer",
                    f"--print-to-pdf={pdf}", html.as_uri()], check=True, capture_output=True)
    pagine = len(re.findall(rb"/Type\s*/Page[^s]", pdf.read_bytes()))
    print(f"{pdf.name}: {pagine} pagine")


if __name__ == "__main__":
    main()
