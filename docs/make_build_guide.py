"""Generate the printable Ropener Build Guide (US Letter, portrait).

Source: wiki-Build-Guide.md (the same page that is published to the GitHub wiki)
plus the step images it references in ../media/. Edit only the markdown; this
script renders it.

Run:     py -3.13 make_build_guide.py            (add --no-pdf to skip Word)
Output:  dist/Ropener Build Guide.docx           (gitignored)
         dist/Ropener Build Guide.pdf            (needs Windows + Microsoft Word)
         Ropener-Build-Guide.pdf                 (copy of the PDF, tracked in git so
                                                  the guide can be printed from the repo)
"""

import os
import re
import shutil
import subprocess
import sys

from PIL import Image
from docx import Document
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_TAB_ALIGNMENT
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Inches, Pt, RGBColor

# Valar Systems branding, matching make_user_guide.py.
BLACK = RGBColor(0x00, 0x00, 0x00)
ORANGE = RGBColor(0xF8, 0x90, 0x48)
ORANGE_HEX = "F89048"
DARK_ORANGE = RGBColor(0x9C, 0x4A, 0x00)
GREY = RGBColor(0x59, 0x59, 0x59)
MONO = "Consolas"

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
SOURCE = os.path.join(HERE, "wiki-Build-Guide.md")
LOGO = os.path.join(HERE, "valar-logo-black.png")
DIST = os.path.join(HERE, "dist")
TRACKED_PDF = os.path.join(HERE, "Ropener-Build-Guide.pdf")

RAW_PREFIX = "https://raw.githubusercontent.com/Valar-Systems/Ropener/main/"
WIKI = "https://github.com/Valar-Systems/Ropener/wiki/"
MARGIN = 0.75                      # inches
TEXT_W = 8.5 - 2 * MARGIN          # usable width on Letter
MAX_IMG_H = 3.8                    # inches; keeps a step and its picture on one page
MAX_PAIR_H = 3.4
MAX_COVER_H = 3.3                  # the kit photo on page 1

# Major sections start on a fresh page.
PAGE_BREAK_BEFORE = {"motor body assembly", "curtain rail assembly",
                     "attaching to your curtains", "rope routing and tensioning"}

# Print widths (% of the text width) for images whose labels need more room
# than the web page gives them.
PRINT_WIDTH = {"15-setup-overview": 100, "24-grommet": 80, "25-backtab": 95, "26-ring": 75,
               "27-rope-routing": 90, "29-rope-to-pulley": 90, "28-motor-below-elbow": 70}

# Column widths (inches) keyed by a table's header row.
WIDTHS = {
    ("Guide", "Best for"): [3.4, 3.6],
    ("Tool", "Size"): [4.5, 2.5],
    ("Setting", "Value"): [3.5, 3.5],
    ("Item", "Quantity"): [5.6, 1.4],
    ("Type", "Performance", "Notes"): [1.5, 2.0, 3.5],
    ("Length", "Size", "Quantity"): [2.3, 2.3, 2.4],
}

EMOJI_RE = re.compile("[\U0001F000-\U0001FAFF☀-➿⭐⬆↔-⇿️‍]")
LINK_RE = re.compile(r"\[([^\]]+)\]\(([^)]+)\)")
TOKEN_RE = re.compile(r"(\*\*.+?\*\*|`[^`]+`|\*[^*]+?\*|\[[^\]]+\]\([^)]+\))")
IMG_RE = re.compile(r'<img\s+[^>]*src="([^"]+)"[^>]*?(?:width="(\d+)%")?[^>]*>')

doc = Document()


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------
def shade_cell(cell, hex_fill):
    tcPr = cell._tc.get_or_add_tcPr()
    shd = OxmlElement("w:shd")
    shd.set(qn("w:val"), "clear")
    shd.set(qn("w:color"), "auto")
    shd.set(qn("w:fill"), hex_fill)
    tcPr.append(shd)


def hrule(color_hex=ORANGE_HEX, size=18):
    p = doc.add_paragraph()
    pPr = p._p.get_or_add_pPr()
    pbdr = OxmlElement("w:pBdr")
    bottom = OxmlElement("w:bottom")
    for k, v in (("w:val", "single"), ("w:sz", str(size)), ("w:space", "1"), ("w:color", color_hex)):
        bottom.set(qn(k), v)
    pbdr.append(bottom)
    pPr.append(pbdr)
    return p


def add_field(paragraph, instr, placeholder=""):
    """Insert a Word field (PAGE, TOC, ...) into a paragraph."""
    def fld(kind):
        el = OxmlElement("w:fldChar")
        el.set(qn("w:fldCharType"), kind)
        return el
    r = paragraph.add_run()
    r._r.append(fld("begin"))
    r = paragraph.add_run()
    it = OxmlElement("w:instrText")
    it.set(qn("xml:space"), "preserve")
    it.text = instr
    r._r.append(it)
    r = paragraph.add_run()
    r._r.append(fld("separate"))
    paragraph.add_run(placeholder)
    r = paragraph.add_run()
    r._r.append(fld("end"))


def clean(text):
    """Drop emoji and tidy spaces (they don't print well)."""
    return re.sub(r"\s{2,}", " ", EMOJI_RE.sub("", text)).strip()


def link_target(url):
    """Printable form of a link target, or None when it only makes sense on screen."""
    if url.startswith("#"):
        return None
    if not url.startswith("http"):
        url = WIKI + url                       # relative wiki page links
    return re.sub(r"^https?://(www\.)?", "", url).rstrip("/")


def strip_inline(text):
    text = LINK_RE.sub(r"\1", text)
    text = re.sub(r"\*\*(.+?)\*\*", r"\1", text)
    text = re.sub(r"`([^`]+)`", r"\1", text)
    text = re.sub(r"\*([^*]+)\*", r"\1", text)
    return clean(text)


def render_inline(p, text, size=None):
    """Add runs to p, honoring **bold**, *italic*, `code` and [links](url)."""
    text = clean(text)
    pos = 0

    def run(t, **fmt):
        r = p.add_run(t)
        if size: r.font.size = Pt(size)
        for k, v in fmt.items():
            setattr(r, k, v) if k in ("bold", "italic") else None
        return r

    for m in TOKEN_RE.finditer(text):
        if m.start() > pos:
            run(text[pos:m.start()])
        tok = m.group(0)
        if tok.startswith("**"):
            inner = tok[2:-2]
            lm = LINK_RE.fullmatch(inner)
            if lm:                                 # **[text](url)**
                run(strip_inline(lm.group(1)), bold=True)
                tgt = link_target(lm.group(2))
                if tgt:
                    r = run(" (%s)" % tgt); r.font.color.rgb = GREY
            else:
                run(strip_inline(inner), bold=True)
        elif tok.startswith("`"):
            r = run(tok[1:-1]); r.font.name = MONO
        elif tok.startswith("*"):
            run(tok[1:-1], italic=True)
        else:
            lm = LINK_RE.match(tok)
            run(strip_inline(lm.group(1)))
            tgt = link_target(lm.group(2))
            if tgt:
                r = run(" (%s)" % tgt); r.font.color.rgb = GREY
        pos = m.end()
    if pos < len(text):
        run(text[pos:])


def image_size(path, width_in, max_h):
    with Image.open(path) as im:
        w, h = im.size
    height = width_in * h / w
    if height > max_h:
        width_in *= max_h / height
    return width_in


def no_row_split(table):
    """Keep every row of a table (and so each one-cell callout) on one page."""
    for row in table.rows:
        trPr = row._tr.get_or_add_trPr()
        el = OxmlElement("w:cantSplit")
        el.set(qn("w:val"), "true")
        trPr.append(el)


def render_images(block, indent=False, cover=False):
    imgs = []
    for src, pct in IMG_RE.findall(block):
        local = os.path.join(REPO, src[len(RAW_PREFIX):]) if src.startswith(RAW_PREFIX) else os.path.join(REPO, src)
        if os.path.exists(local):
            stem = os.path.splitext(os.path.basename(local))[0]
            imgs.append((local, PRINT_WIDTH.get(stem, int(pct or 60))))
        else:
            print("  missing image:", src)
    if not imgs:
        return
    if doc.paragraphs:                          # the text that introduces a picture stays with it
        doc.paragraphs[-1].paragraph_format.keep_with_next = True
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.keep_together = True
    p.paragraph_format.space_after = Pt(10)
    avail = TEXT_W - (0.3 if indent else 0)
    pair = len(imgs) > 1
    for i, (path, pct) in enumerate(imgs):
        w = avail * pct / 100
        if pair:
            w = min(w, (avail - 0.3) / len(imgs))
        w = image_size(path, w, MAX_COVER_H if cover else MAX_PAIR_H if pair else MAX_IMG_H)
        if i:
            p.add_run("   ")
        p.add_run().add_picture(path, width=Inches(w))


def render_table(block):
    def cells(row):
        return [c.strip() for c in row.strip().strip("|").split("|")]
    header = [strip_inline(c) for c in cells(block[0])]
    rows = [cells(r) for r in block[2:]]
    t = doc.add_table(rows=1, cols=len(header))
    t.style = "Table Grid"
    t.alignment = WD_TABLE_ALIGNMENT.CENTER
    for i, h in enumerate(header):
        c = t.rows[0].cells[i]
        c.text = ""
        shade_cell(c, ORANGE_HEX)
        r = c.paragraphs[0].add_run(h)
        r.bold = True
    for row in rows:
        cs = t.add_row().cells
        for i, val in enumerate(row):
            cs[i].text = ""
            render_inline(cs[i].paragraphs[0], val, size=10.5)
    widths = WIDTHS.get(tuple(header))
    if widths:
        for row in t.rows:
            for i, w in enumerate(widths):
                row.cells[i].width = Inches(w)
    # keep each table on one page
    no_row_split(t)
    for row in t.rows[:-1]:
        for c in row.cells:
            for par in c.paragraphs:
                par.paragraph_format.keep_with_next = True
    doc.add_paragraph().paragraph_format.space_after = Pt(2)


def render_callout(quoted):
    t = doc.add_table(rows=1, cols=1)
    t.style = "Table Grid"
    cell = t.rows[0].cells[0]
    shade_cell(cell, "FCE3CF")
    cell.text = ""
    first = True
    for line in quoted:
        if not line:
            continue
        par = cell.paragraphs[0] if first else cell.add_paragraph()
        first = False
        par.paragraph_format.space_after = Pt(3)
        if line.startswith("- "):
            par.paragraph_format.left_indent = Inches(0.2)
            par.paragraph_format.first_line_indent = Inches(-0.15)
            par.add_run("•  ")
            render_inline(par, line[2:])
        else:
            render_inline(par, line)
    for r in cell.paragraphs[0].runs:          # lead line reads as the callout title
        if r.bold:
            r.font.color.rgb = DARK_ORANGE
    no_row_split(t)
    for par in cell.paragraphs[:-1]:
        par.paragraph_format.keep_with_next = True
    doc.add_paragraph().paragraph_format.space_after = Pt(2)


def render_step(number, text):
    p = doc.add_paragraph()
    pf = p.paragraph_format
    pf.left_indent = Inches(0.32)
    pf.first_line_indent = Inches(-0.32)
    pf.space_after = Pt(4)
    pf.keep_with_next = True
    pf.keep_together = True
    pf.tab_stops.add_tab_stop(Inches(0.32))
    r = p.add_run("%s.\t" % number)
    r.bold = True
    r.font.color.rgb = ORANGE
    render_inline(p, text)


def render_bullet(text, indent=False):
    p = doc.add_paragraph(style="List Bullet")
    if indent:
        p.paragraph_format.left_indent = Inches(0.6)
    render_inline(p, text)


# ---------------------------------------------------------------------------
# page setup, styles, title block, footer
# ---------------------------------------------------------------------------
sec = doc.sections[0]
sec.page_width, sec.page_height = Inches(8.5), Inches(11)
for side in ("left_margin", "right_margin", "top_margin", "bottom_margin"):
    setattr(sec, side, Inches(MARGIN))

normal = doc.styles["Normal"]
normal.font.name = "Calibri"
normal.font.size = Pt(11)
for name, size in (("Heading 1", 17), ("Heading 2", 13)):
    st = doc.styles[name]
    st.font.color.rgb = BLACK
    st.font.size = Pt(size)
    st.paragraph_format.keep_with_next = True

with open(SOURCE, encoding="utf-8") as f:
    SRC = f.read().replace("\r\n", "\n")
hw = re.search(r"Current hardware\s*[—-]\s*(v[\d.]+)", SRC)
HW = hw.group(1) if hw else ""

if os.path.exists(LOGO):
    lp = doc.add_paragraph()
    lp.alignment = WD_ALIGN_PARAGRAPH.CENTER
    lp.add_run().add_picture(LOGO, width=Inches(2.6))
for text, size, color, italic in (("Ropener Curtain Controller", 26, BLACK, False),
                                  ("Build Guide", 15, ORANGE, False),
                                  ("Hardware %s" % HW if HW else "", 11, GREY, True)):
    if not text:
        continue
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.space_after = Pt(2)
    r = p.add_run(text)
    r.bold = not italic
    r.italic = italic
    r.font.size = Pt(size)
    r.font.color.rgb = color
hrule()

fp = sec.footer.paragraphs[0]
fp.text = ""
for pos in (3.25, 6.5):                         # drop the Footer style's default tab stops
    fp.paragraph_format.tab_stops.add_tab_stop(Inches(pos), WD_TAB_ALIGNMENT.CLEAR)
fp.paragraph_format.tab_stops.add_tab_stop(Inches(TEXT_W), WD_TAB_ALIGNMENT.RIGHT)
for text, bold, color in (("Valar Systems", True, BLACK), ("   •   ", True, ORANGE), ("valarsystems.com", False, GREY),
                          ("\tRopener Build Guide  ·  Page ", False, GREY)):
    r = fp.add_run(text)
    r.bold = bold
    r.font.size = Pt(9)
    r.font.color.rgb = color
add_field(fp, "PAGE", "1")
for r in fp.runs[-4:]:
    r.font.size = Pt(9)
    r.font.color.rgb = GREY


# ---------------------------------------------------------------------------
# content, parsed from wiki-Build-Guide.md
# ---------------------------------------------------------------------------
def drop_trailing_spacer():
    """Remove an empty spacer paragraph left at the end of the body."""
    body = doc.element.body
    last = body[-2] if body[-1].tag == qn("w:sectPr") else body[-1]
    if last.tag == qn("w:p") and not "".join(last.itertext()).strip() and not last.findall(".//" + qn("w:drawing")):
        body.remove(last)


def render_markdown(text):
    lines = text.split("\n")
    i, n = 0, len(lines)
    seen_heading = False
    while i < n:
        raw = lines[i]
        line = raw.strip()
        if not line or line == "---" or line.startswith("# "):
            i += 1; continue
        if line.startswith("<!--"):                       # HTML comment (maintainer notes)
            while i < n and "-->" not in lines[i]:
                i += 1
            i += 1; continue
        if line.startswith("<p"):                         # image block, may span lines
            buf = [line]
            while "</p>" not in buf[-1] and i + 1 < n:
                i += 1; buf.append(lines[i].strip())
            render_images(" ".join(buf), indent=raw.startswith(" "), cover=not seen_heading)
            i += 1; continue
        if line.startswith("## ") or line.startswith("### "):
            level = 2 if line.startswith("### ") else 1
            title = strip_inline(line[level + 2:])
            seen_heading = True
            if title.lower() == "contents":               # real TOC with page numbers
                h = doc.add_paragraph()                   # not a Heading, so it isn't listed in itself
                h.paragraph_format.space_before = Pt(18)
                h.paragraph_format.keep_with_next = True
                r = h.add_run(title)
                r.bold = True
                r.font.size = Pt(17)
                p = doc.add_paragraph()
                add_field(p, 'TOC \\o "1-1" \\h \\z \\u', "Open in Word and press F9 to build the table of contents.")
                i += 1
                while i < n and not lines[i].strip().startswith("## "):
                    i += 1
                continue
            if level == 1 and title.lower() in PAGE_BREAK_BEFORE:
                drop_trailing_spacer()          # else a full page can spill a blank one
            h = doc.add_heading(title, level=level)
            if level == 1 and title.lower() in PAGE_BREAK_BEFORE:
                h.paragraph_format.page_break_before = True
            i += 1; continue
        if line.startswith("|"):
            buf = []
            while i < n and lines[i].strip().startswith("|"):
                buf.append(lines[i]); i += 1
            render_table(buf); continue
        if line.startswith(">"):
            buf = []
            while i < n and lines[i].strip().startswith(">"):
                buf.append(lines[i].strip()[1:].strip()); i += 1
            render_callout(buf); continue
        m = re.match(r"(\d+)\.\s+(.*)", line)
        if m:
            render_step(m.group(1), m.group(2)); i += 1; continue
        if line.startswith("- "):
            render_bullet(line[2:], indent=raw.startswith(" ")); i += 1; continue
        render_inline(doc.add_paragraph(), line); i += 1


render_markdown(SRC)

os.makedirs(DIST, exist_ok=True)
DOCX = os.path.join(DIST, "Ropener Build Guide.docx")
PDF = os.path.join(DIST, "Ropener Build Guide.pdf")
doc.save(DOCX)
print("Saved:", DOCX)

# ---------------------------------------------------------------------------
# PDF via Microsoft Word (updates the table of contents and page numbers)
# ---------------------------------------------------------------------------
if "--no-pdf" not in sys.argv and os.name == "nt":
    ps = (
        "$ErrorActionPreference='Stop';"
        "$w=New-Object -ComObject Word.Application; $w.Visible=$false; $w.DisplayAlerts=0;"
        "try { $d=$w.Documents.Open('%s');"
        " if ($d.TablesOfContents.Count -gt 0) { $d.TablesOfContents.Item(1).Update() };"
        " $d.Fields.Update() | Out-Null;"
        " $d.SaveAs([ref]'%s',[ref]17); $d.Close([ref]0) } finally { $w.Quit() }"
    ) % (DOCX.replace("'", "''"), PDF.replace("'", "''"))
    res = subprocess.run(["powershell", "-NoProfile", "-Command", ps], capture_output=True, text=True)
    if res.returncode == 0 and os.path.exists(PDF):
        shutil.copyfile(PDF, TRACKED_PDF)
        print("Saved:", PDF)
        print("Copied to:", TRACKED_PDF)
    else:
        print("Word PDF export failed:", res.stderr.strip() or res.stdout.strip())
        sys.exit(1)
