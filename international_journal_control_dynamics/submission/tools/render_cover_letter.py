#!/usr/bin/env python3
"""Renders cover_letter.md to cover_letter.pdf in the sn-jnl layout of the submission.

Covers only the Markdown the letter uses: ATX headings, bold, italic, thematic
break, HTML comments, and a hard line break marked by two trailing spaces.
LaTeX runs in a temporary directory so it cannot overwrite the built PDFs here.
"""

import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

SUBMISSION = Path(__file__).resolve().parent.parent

# sn-jnl's \begin{document} hook uses \allowdisplaybreaks, \skip\footinsA and
# \definecolor, so amsmath, manyfoot and xcolor have to be loaded even though the
# letter has no maths, footnotes or colour.
PREAMBLE = r"""\documentclass[12pt]{sn-jnl}
\usepackage{amsmath}
\usepackage{manyfoot}
\usepackage{xcolor}
\usepackage{textcomp}
\pagestyle{empty}
\setlength{\parskip}{\medskipamount}
\setlength{\parindent}{0pt}
\begin{document}
"""

ESCAPES = {"%": r"\%", "&": r"\&", "#": r"\#", "_": r"\_", "$": r"\$"}


def to_latex(text):
    text = re.sub(r"<!--.*?-->", "", text, flags=re.DOTALL)
    out = []
    for block in re.split(r"\n\s*\n", text.strip()):
        lines = [line.rstrip("\n") for line in block.splitlines()]
        breaks = [line.endswith("  ") for line in lines]
        body = "\n".join(
            escape(line.strip()) + (r" \\" if hard else "")
            for line, hard in zip(lines, breaks)
        )
        body = re.sub(r"\*\*(.+?)\*\*", r"\\textbf{\1}", body, flags=re.DOTALL)
        body = re.sub(r"\*(.+?)\*", r"\\emph{\1}", body, flags=re.DOTALL)
        if body.startswith(r"\#\# "):
            body = r"\subsection*{%s}" % body[5:]
        elif body.startswith(r"\# "):
            body = r"\section*{%s}" % body[3:]
        elif body == "---":
            body = r"\bigskip\hrule\bigskip"
        if body:
            out.append(body)
    return PREAMBLE + "\n\n".join(out) + "\n\\end{document}\n"


def escape(line):
    return "".join(ESCAPES.get(char, char) for char in line)


def check():
    body = to_latex(
        "# Head\n\n**a** *b* 5%\nsecond  \nthird\n\n<!-- gone -->\n\n---\n"
    )
    assert r"\section*{Head}" in body, body
    assert r"\textbf{a} \emph{b} 5\%" in body, body
    assert "second \\\\\nthird" in body, body
    assert "gone" not in body, body
    assert r"\bigskip\hrule\bigskip" in body, body
    print("ok")


def main():
    source = SUBMISSION / "cover_letter.md"
    with tempfile.TemporaryDirectory() as tmp:
        tex = Path(tmp) / "cover_letter.tex"
        tex.write_text(to_latex(source.read_text()))
        run = subprocess.run(
            ["pdflatex", "-interaction=nonstopmode", tex.name],
            cwd=tmp,
            env={"TEXINPUTS": f"{SUBMISSION}:", "PATH": "/usr/bin:/bin"},
            capture_output=True,
            text=True,
        )
        pdf = tex.with_suffix(".pdf")
        if run.returncode or not pdf.exists():
            sys.exit(run.stdout[-2000:] or "pdflatex produced no output")
        shutil.copy(pdf, SUBMISSION / "cover_letter.pdf")
    print("cover_letter.pdf")


if __name__ == "__main__":
    check() if sys.argv[1:] == ["--check"] else main()
