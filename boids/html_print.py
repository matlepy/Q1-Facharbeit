import html
import os
from pathlib import Path

# Dateien & Ordner, die ignoriert werden sollen
IGNORE_DIRS = {"target", ".git", ".idea", ".vscode"}
INCLUDE_EXTS = {".rs", ".toml", ".md"}  # ggf. erweitern

ROOT = Path(".")
OUTPUT = Path("crate_print.html")

sections = []
for path in sorted(ROOT.rglob("*")):
    if any(part in IGNORE_DIRS for part in path.parts):
        continue
    if path.is_file() and (path.suffix in INCLUDE_EXTS or path.name == "Cargo.lock"):
        if path.name == "Cargo.lock":
            continue  # Meist zu lang zum Ausdrucken – bei Bedarf entfernen
        try:
            content = path.read_text(encoding="utf-8")
        except Exception:
            continue
        lang = "rust" if path.suffix == ".rs" else ("toml" if path.suffix == ".toml" else "markdown")
        rel_path = path.as_posix()
        sections.append(f"""
        <div class="file-box">
            <div class="file-header">
                <span class="file-icon">📄</span>
                <span class="file-path">{html.escape(rel_path)}</span>
            </div>
            <pre><code class="language-{lang}">{html.escape(content)}</code></pre>
        </div>
        """)

html_doc = f"""<!DOCTYPE html>
<html lang="de">
<head>
    <meta charset="UTF-8">
    <title>Crate Export</title>
    <link rel="stylesheet" href="https://cdnjs.cloudflare.com/ajax/libs/highlight.js/11.9.0/styles/github.min.css">
    <script src="https://cdnjs.cloudflare.com/ajax/libs/highlight.js/11.9.0/highlight.min.js"></script>
    <script src="https://cdnjs.cloudflare.com/ajax/libs/highlight.js/11.9.0/languages/rust.min.js"></script>
    <script src="https://cdnjs.cloudflare.com/ajax/libs/highlight.js/11.9.0/languages/toml.min.js"></script>
    <style>
        body {{
            font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Helvetica, Arial, sans-serif;
            background: #ffffff;
            color: #24292f;
            margin: 20px;
        }}
        .file-box {{
            border: 1px solid #d0d7de;
            border-radius: 6px;
            margin-bottom: 24px;
            page-break-inside: auto;
        }}
        .file-header {{
            background-color: #f6f8fa;
            border-bottom: 1px solid #d0d7de;
            padding: 8px 16px;
            font-family: ui-monospace, SFMono-Regular, "SF Mono", Menlo, Consolas, monospace;
            font-size: 13px;
            font-weight: 600;
            color: #24292f;
            border-top-left-radius: 6px;
            border-top-right-radius: 6px;
            break-after: avoid;
        }}
        pre {{
            margin: 0;
            padding: 12px 16px;
            font-size: 11px;
            line-height: 1.45;
            white-space: pre-wrap;       /* Lange Zeilen umbrechen statt abschneiden */
            word-break: break-word;
            background: #fff !important;
        }}
        code {{
            font-family: ui-monospace, SFMono-Regular, "SF Mono", Menlo, Consolas, monospace;
            background: transparent !important;
            padding: 0 !important;
        }}
        @media print {{
            body {{ margin: 0; }}
            .file-box {{ border-color: #bbb; }}
            .file-header {{
                background-color: #f6f8fa !important;
                -webkit-print-color-adjust: exact;
                print-color-adjust: exact;
            }}
        }}
    </style>
</head>
<body>
    {''.join(sections)}
    <script>hljs.highlightAll();</script>
</body>
</html>
"""

OUTPUT.write_text(html_doc, encoding="utf-8")
print(f"Fertig! {len(sections)} Dateien nach {OUTPUT} exportiert.")