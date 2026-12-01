#!/usr/bin/env python3
"""把 p*.txt 填进交底书模板，输出 docx（再由 soffice 转 doc）。

用法：PYTHONPATH=.pylib python3 build.py p1.txt p2.txt p3.txt
"""
import copy
import sys
from pathlib import Path

import docx
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Pt
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.text.paragraph import Paragraph

HERE = Path(__file__).resolve().parent
TPL = HERE / "tpl.docx"
FIGS = HERE / "figs"
OUT = HERE / "out"


def parse(path: Path) -> dict:
    meta, sec, cur = {}, {}, None
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.startswith("@"):
            k, v = line[1:].split(" ", 1)
            meta[k] = v.strip()
        elif line.startswith("[") and line.endswith("]"):
            cur = line[1:-1]
            sec[cur] = []
        elif cur and line.strip():
            sec[cur].append(line.strip())
    return meta | sec


def set_run_text(run, text):
    run.text = text


def fill_header(doc, name, kind):
    p_name, p_type = doc.paragraphs[1], doc.paragraphs[2]
    r = p_name.runs
    r[1].text = "  " + name + "  "
    for x in r[2:]:
        x._r.getparent().remove(x._r)
    r = p_type.runs
    r[1].text = "  " + kind + "  "
    r[2].text = ""
    r[3].text = ""


def _set_border(tc, side, val):
    tcPr = tc.find(qn("w:tcPr"))
    b = tcPr.find(qn("w:tcBorders"))
    if b is None:
        b = OxmlElement("w:tcBorders")
        tcPr.append(b)
    e = b.find(qn(f"w:{side}"))
    if e is None:
        e = OxmlElement(f"w:{side}")
        b.append(e)
    for k in list(e.attrib):
        del e.attrib[k]
    if val == "nil":
        e.set(qn("w:val"), "nil")
    else:
        e.set(qn("w:val"), "single")
        e.set(qn("w:sz"), "4")
        e.set(qn("w:space"), "0")
        e.set(qn("w:color"), "000000")


class CellWriter:
    """往单格表格里写段落。new_row() 之后的内容写进新的一行；行间框线去掉，
    外观仍是一个框。LibreOffice 渲染跨十几页、带图的单个单元格时会截断，拆行可避免。"""

    def __init__(self, table):
        self.table = table
        tr = table.rows[0]._tr
        tc = tr.find(qn("w:tc"))
        ps = tc.findall(qn("w:p"))
        self.proto = copy.deepcopy(ps[0])
        for r in self.proto.findall(qn("w:r")):
            self.proto.remove(r)
        r0 = ps[0].find(qn("w:r"))
        self.rpr = copy.deepcopy(r0.find(qn("w:rPr"))) if r0 is not None and r0.find(qn("w:rPr")) is not None else None
        for p in ps:
            tc.remove(p)
        self.tr_proto = copy.deepcopy(tr)
        trPr = self.tr_proto.find(qn("w:trPr"))
        if trPr is not None:
            self.tr_proto.remove(trPr)
        self.rows = [tr]
        self.tc = tc
        self.cell = table.rows[0].cells[0]

    def new_row(self):
        tr = copy.deepcopy(self.tr_proto)
        self.rows[-1].addnext(tr)
        self.rows.append(tr)
        self.tc = tr.find(qn("w:tc"))
        self.cell = docx.table._Cell(self.tc, self.table)

    def finish(self):
        n = len(self.rows)
        for i, tr in enumerate(self.rows):
            tc = tr.find(qn("w:tc"))
            _set_border(tc, "top", "single" if i == 0 else "nil")
            _set_border(tc, "bottom", "single" if i == n - 1 else "nil")
            if not tc.findall(qn("w:p")):
                tc.append(copy.deepcopy(self.proto))

    def _new(self):
        p = copy.deepcopy(self.proto)
        self.tc.append(p)
        return Paragraph(p, self.cell)

    def _run(self, para, text, bold=False):
        run = para.add_run(text)
        if self.rpr is not None:
            old = run._r.find(qn("w:rPr"))
            if old is not None:
                run._r.remove(old)
            run._r.insert(0, copy.deepcopy(self.rpr))
        run.bold = bold
        return run

    def label(self, text):
        self._run(self._new(), text, bold=True)

    def body(self, text, indent=True):
        para = self._new()
        if indent:
            para.paragraph_format.first_line_indent = Pt(24)
        self._run(para, text)

    def sub(self, text):
        para = self._new()
        para.paragraph_format.space_before = Pt(6)
        self._run(para, text, bold=True)

    def blank(self):
        self._new()

    def image(self, path, caption):
        para = self._new()
        para.alignment = WD_ALIGN_PARAGRAPH.CENTER
        para.paragraph_format.first_line_indent = Pt(0)
        para.add_run().add_picture(str(path), width=Cm(14.0))
        cap = self._new()
        cap.alignment = WD_ALIGN_PARAGRAPH.CENTER
        self._run(cap, caption)


def build(src: Path):
    d = parse(src)
    doc = docx.Document(str(TPL))
    fill_header(doc, d["name"], d["type"])
    t0, t1, t2 = doc.tables

    w = CellWriter(t0)
    w.label("要解决的技术问题或目的：")
    for line in d["problem"]:
        w.body(line)
    w.finish()

    w = CellWriter(t1)
    w.label("现有技术的缺点：")
    for line in d["prior"]:
        w.body(line)
    w.new_row()
    w.label("本技术方案的优点：")
    for line in d["advantage"]:
        w.body(line)
    w.finish()

    w = CellWriter(t2)
    w.label("1.具体实施方案：")
    for line in d["embodiment"]:
        if line.startswith("## "):
            w.new_row()
            w.sub(line[3:])
        else:
            w.body(line)
    w.new_row()
    w.label("2.本发明的关键技术点和保护点：")
    w.label("（1）关键技术点：")
    for line in d["key"]:
        w.body(line)
    w.new_row()
    w.label("（2）保护点：")
    for line in d["protect"]:
        w.body(line)
    w.new_row()
    w.label("3.是否还有其他替代方案：")
    for line in d["alt"]:
        w.body(line)
    w.new_row()
    w.label("4.附图：")
    figs = [f.split("|", 2) for f in d["figs"]]
    for no, _, cap in figs:
        w.body(f"{no}：{cap}；", indent=False)
    for no, fn, cap in figs:
        w.new_row()
        w.image(FIGS / fn, f"{no}  {cap}")
    w.finish()

    OUT.mkdir(exist_ok=True)
    out = OUT / f"技术交底书-{d['name']}.docx"
    doc.save(str(out))
    print(out)


if __name__ == "__main__":
    for a in sys.argv[1:]:
        build(HERE / a)
