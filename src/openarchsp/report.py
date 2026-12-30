"""Swept path analysis report: one page per path, printable and editable.

The report dialog collects the study details (standards, movement mechanics,
codes, vehicle templates, parking class, notes, date and revision) and, for
each path, a conforming or non-conforming heading and the findings. The
measured table is filled in from the path analysis. Pages are drawn with
QPainter for printing and PDF, and written with python-docx as an editable
Word document.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

from PySide6.QtCore import QDate, QMarginsF, QPointF, QRectF, QSizeF, Qt
from PySide6.QtGui import QColor, QFont, QImage, QPageLayout, QPageSize, QPainter, QPen, QTextOption
from PySide6.QtPrintSupport import QPrintDialog, QPrinter
from PySide6.QtWidgets import (
    QAbstractItemView,
    QCheckBox,
    QComboBox,
    QDateEdit,
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QGroupBox,
    QHeaderView,
    QLabel,
    QLineEdit,
    QListWidget,
    QListWidgetItem,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QSplitter,
    QTabWidget,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

STANDARDS = (
    "AS/NZS 2890.1:2004 Off-street car parking",
    "AS 2890.2:2018 Off-street commercial vehicle facilities",
    "AS/NZS 2890.6:2009 Off-street parking for people with disabilities",
    "AS 2890.5:2020 On-street parking",
    "Austroads Design Vehicles and Turning Path Templates (AP-G34)",
)
MECHANICS = (
    "Kinematic bicycle model, rear-axle reference",
    "Pure-pursuit steering along the drawn path",
    "Steering rate limited lock to lock",
    "Full stops with steering at standstill",
    "Forward and reverse gears",
    "Articulated units follow their hitch points",
)
PARKING_CLASSES = (
    "User Class 1 · residential, domestic and employee parking",
    "User Class 1A · residential, domestic and employee (three-point turn allowed)",
    "User Class 2 · long-term city and town centre, sports and entertainment",
    "User Class 3 · short-term city and town centre, shopping centres",
    "User Class 3A · short-term, high turnover",
    "User Class 4 · parking for people with disabilities",
    "Not applicable",
)

CONFORMING = "Conforming"
NON_CONFORMING = "Non-conforming"
NOT_ASSESSED = "Not assessed"
GREEN, RED, GREY = "#2f7d4f", "#b3262e", "#5d6a72"
STATUS_COLORS = {CONFORMING: GREEN, NON_CONFORMING: RED, NOT_ASSESSED: GREY}
VEHICLE_COLOR = "#1f4e79"
FORWARD_COLOR, REVERSE_COLOR = "#d35400", "#b38f00"
ENVELOPE_COLOR, LIMIT_COLOR = "#e07a2e", "#f5b27a"


@dataclass
class PathFindings:
    """What the analysis measured for one path, and what the user wrote about it."""

    path_id: str
    name: str
    vehicle: str
    vehicle_details: str
    turning_radius: str
    moves: int
    sequence: str
    length_m: float | None
    boundary_gap_m: float | None
    boundary_marked: bool
    lines_crossed: int                  # boundary lines the swept body crosses
    image: QImage | None = None
    key: list[str] = field(default_factory=list)
    include: bool = True
    status: str = CONFORMING
    heading: str = ""
    findings: str = ""
    complete: bool = True
    suggested: tuple = ()

    @property
    def boundary_crossed(self) -> bool:
        return self.lines_crossed > 0

    def suggest(self, options: "ReportOptions") -> None:
        """Fill in the status, heading and findings from the measurements."""
        self.status, self.heading = self.suggested_status(options)
        self.findings = self.suggested_findings(options)
        self.suggested = (self.status, self.heading, self.findings)

    def edited(self) -> bool:
        """The user changed the suggested status, heading or findings."""
        return (self.status, self.heading, self.findings) != self.suggested

    def rows(self, options: "ReportOptions") -> list[tuple[str, str]]:
        def metres(value):
            return "—" if value is None else f"{value:.2f} m"

        measured = self.boundary_gap_m is not None
        boundary = ("No boundary marked" if not self.boundary_marked else "Not measured" if not measured
                    else "Crosses the boundary" if self.boundary_crossed else metres(self.boundary_gap_m))
        lines = ("—" if not measured else "No lines crossed" if not self.lines_crossed
                 else f"{self.lines_crossed} line{'s' if self.lines_crossed != 1 else ''} crossed")
        rows = [
            ("Design vehicle", self.vehicle),
            ("Quantity of moves", f"{self.moves} ({self.sequence})" if self.sequence else str(self.moves)),
            ("Moves allowed", f"{options.max_moves} per manoeuvre"),
            ("Distance to nearest boundary", boundary),
            ("Boundary lines crossed", lines),
            ("Test clearance", f"{options.test_gap_m:.2f} m"),
        ]
        if self.length_m is not None:
            rows.append(("Path length", f"{self.length_m:.2f} m"))
        if options.parking_class:
            rows.append(("Parking class", options.parking_class.split(" · ")[0]))
        return rows

    def suggested_status(self, options: "ReportOptions") -> tuple[str, str]:
        """(status, heading) the measurements point to.

        Only crossing a marked boundary makes a path non-conforming. Without a
        boundary, or when the path could not be driven to its end, there is
        nothing to conform to yet, so the path is not assessed.
        """
        if self.boundary_crossed:
            return NON_CONFORMING, "NON-CONFORMING - BOUNDARY CROSSED"
        if not self.boundary_marked:
            return NOT_ASSESSED, "NOT ASSESSED - NO BOUNDARY MARKED"
        if not self.complete or self.boundary_gap_m is None:
            return NOT_ASSESSED, "NOT ASSESSED - PATH NOT COMPLETED"
        return CONFORMING, "CONFORMING MANOEUVRE"

    def suggested_findings(self, options: "ReportOptions") -> str:
        parts = [f"The tested {self.name} path for the {self.vehicle} needs {self.moves} "
                 f"movement{'s' if self.moves != 1 else ''}"
                 + (f" ({self.sequence})" if self.sequence and self.moves > 1 else "") + "."]
        if self.boundary_crossed:
            parts.append(f"The swept body crosses {self.lines_crossed} marked boundary "
                         f"line{'s' if self.lines_crossed != 1 else ''}.")
        elif self.boundary_gap_m is not None:
            parts.append("No lines crossed: the swept body " + (
                "touches the nearest marked boundary." if self.boundary_gap_m < 0.005 else
                f"stays {self.boundary_gap_m:.2f} m clear of the nearest marked boundary."))
            if self.boundary_gap_m < options.test_gap_m:
                parts.append(f"Note: this is less than the {options.test_gap_m:.2f} m test clearance.")
        if self.moves > options.max_moves:
            parts.append(f"Note: this is more than the {options.max_moves} movements allowed per manoeuvre.")
        if not self.complete:
            parts.append("The vehicle could not follow the path to its end.")
        if not self.boundary_marked:
            parts.append("No site boundary is marked, so conformance has not been assessed.")
        parts.append({CONFORMING: "The manoeuvre conforms.", NON_CONFORMING: "The manoeuvre does not conform.",
                      NOT_ASSESSED: ""}[self.suggested_status(options)[0]])
        return " ".join(p for p in parts if p)


@dataclass
class ReportOptions:
    title: str = ""
    subtitle: str = ""
    standards: list[str] = field(default_factory=lambda: [STANDARDS[0]])
    mechanics: list[str] = field(default_factory=lambda: list(MECHANICS[:5]))
    codes: str = ""
    templates: list[str] = field(default_factory=list)
    parking_class: str = PARKING_CLASSES[1]
    max_moves: int = 3
    test_gap_m: float = 0.30
    notes: str = ""
    sources: str = ""
    study_date: str = ""
    revision: str = "A"


# ---- Page drawing ----------------------------------------------------------------------


class _Page:
    """Layout helper in millimetres on a QPainter page."""

    def __init__(self, painter: QPainter, rect: QRectF) -> None:
        self.p = painter
        self.rect = rect
        self.k = rect.width() / 297.0          # device units per mm (A4 landscape)

    def r(self, x, y, w, h) -> QRectF:
        return QRectF(self.rect.left() + x * self.k, self.rect.top() + y * self.k, w * self.k, h * self.k)

    def font(self, size_pt: float, bold: bool = False) -> QFont:
        font = QFont("Segoe UI")
        font.setPixelSize(max(1, round(size_pt * 0.3528 * self.k)))
        font.setBold(bold)
        return font

    def text(self, x, y, w, h, value, size=8.0, bold=False, color="#26323a", align=None, wrap=True) -> float:
        self.p.setFont(self.font(size, bold))
        self.p.setPen(QColor(color))
        option = QTextOption()
        option.setWrapMode(QTextOption.WrapMode.WordWrap if wrap else QTextOption.WrapMode.NoWrap)
        option.setAlignment(align or (Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignTop))
        rect = self.r(x, y, w, h)
        self.p.drawText(rect, value, option)
        bound = self.p.boundingRect(rect, int(option.alignment()) | (Qt.TextFlag.TextWordWrap if wrap else 0), value)
        return bound.height() / self.k

    def line(self, x0, y0, x1, y1, color="#c9d0d5", width=0.25, style=Qt.PenStyle.SolidLine) -> None:
        pen = QPen(QColor(color), width * self.k, style)
        self.p.setPen(pen)
        self.p.drawLine(QPointF(self.rect.left() + x0 * self.k, self.rect.top() + y0 * self.k),
                        QPointF(self.rect.left() + x1 * self.k, self.rect.top() + y1 * self.k))


KEY_STYLES = {
    "Forward movement": (FORWARD_COLOR, Qt.PenStyle.SolidLine, 1.0),
    "Reverse movement": (REVERSE_COLOR, Qt.PenStyle.SolidLine, 1.0),
    "Vehicle body swept envelope": (ENVELOPE_COLOR, Qt.PenStyle.SolidLine, 0.5),
    "Body plus test clearance": (LIMIT_COLOR, Qt.PenStyle.SolidLine, 0.5),
    "Vehicle at full stops": (VEHICLE_COLOR, Qt.PenStyle.SolidLine, 0.8),
    "Site boundary": ("#e24a4a", Qt.PenStyle.SolidLine, 0.8),
    "Drawn lines": ("#3a8fcf", Qt.PenStyle.SolidLine, 0.4),
    "Parking bays": ("#7a848c", Qt.PenStyle.SolidLine, 0.4),
    "Design envelope (AS/NZS 2890.1 Fig 5.2)": ("#e8a33d", Qt.PenStyle.DashLine, 0.4),
}


def draw_page(painter: QPainter, rect: QRectF, options: ReportOptions, path: PathFindings,
              page: int, pages: int) -> None:
    """One A4 landscape report page for ``path``."""
    pg = _Page(painter, rect)
    painter.save()
    painter.fillRect(rect, QColor("white"))
    painter.setRenderHint(QPainter.RenderHint.Antialiasing)
    # Header.
    pg.text(12, 9, 230, 10, (options.title or "SWEPT PATH ANALYSIS").upper(), 15, True, "#22313a", wrap=False)
    subtitle = "   ".join(v for v in (options.subtitle, options.study_date, path.name) if v)
    pg.text(12, 18.5, 230, 6, subtitle, 7.5, False, "#5d6a72", wrap=False)
    pg.text(250, 18.5, 35, 6, f"{page} / {pages}", 7.5, False, "#5d6a72",
            Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignTop)
    pg.line(12, 25, 285, 25, "#c9d0d5", 0.35)
    # Drawing.
    pg.text(12, 28.5, 160, 6, f"{path.name.upper()}  |  {path.moves} movement{'s' if path.moves != 1 else ''}"
            + (f" ({path.sequence})" if path.sequence else ""), 8, True, "#26323a", wrap=False)
    box = pg.r(12, 35, 160, 112)
    if path.image is not None and not path.image.isNull():
        image = path.image
        scale = min(box.width() / image.width(), box.height() / image.height())
        size = QSizeF(image.width() * scale, image.height() * scale)
        target = QRectF(box.center().x() - size.width() / 2, box.center().y() - size.height() / 2,
                        size.width(), size.height())
        painter.drawImage(target, image)
    painter.setPen(QPen(QColor("#c9d0d5"), 0.25 * pg.k))
    painter.setBrush(Qt.BrushStyle.NoBrush)
    painter.drawRect(box)
    # Banner, findings and measured table.
    banner = pg.r(180, 28.5, 105, 11)
    painter.setPen(Qt.PenStyle.NoPen)
    painter.setBrush(QColor(STATUS_COLORS.get(path.status, GREY)))
    painter.drawRoundedRect(banner, 1.2 * pg.k, 1.2 * pg.k)
    pg.text(184, 28.5, 99, 11, path.heading or path.status.upper(), 8, True, "white",
            Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter, wrap=False)
    y = 43.5
    pg.text(180, y, 105, 5, "FINDING", 6.8, True, "#5d6a72")
    y += 5
    y += pg.text(180, y, 105, 40, path.findings, 8, False, "#26323a") + 4
    pg.text(180, y, 105, 5, "MEASURED FROM THE TESTED PATH", 6.8, True, "#5d6a72")
    y += 5.5
    for label, value in path.rows(options):
        pg.text(180, y, 60, 5, label, 7.5, False, "#5d6a72", wrap=False)
        pg.text(225, y, 60, 5, value, 7.5, True, "#26323a",
                Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignTop, wrap=False)
        y += 5.2
        pg.line(180, y - 0.8, 285, y - 0.8, "#e1e5e8", 0.2)
    if options.notes:
        y += 2.5
        pg.text(180, y, 105, 5, "NOTES", 6.8, True, "#5d6a72")
        y += 5
        pg.text(180, y, 105, 148 - y, options.notes, 7.5, False, "#26323a")
    # Key and method box.
    key_box = pg.r(12, 151, 273, 43)
    painter.setPen(QPen(QColor("#d5dade"), 0.25 * pg.k))
    painter.setBrush(QColor("#f6f7f8"))
    painter.drawRoundedRect(key_box, 1.5 * pg.k, 1.5 * pg.k)
    pg.text(16, 152.4, 15, 5, "KEY", 8, True, "#22313a")
    x, y = 30, 152.6
    for entry in path.key:
        color, style, width = KEY_STYLES.get(entry, ("#7a848c", Qt.PenStyle.SolidLine, 0.4))
        painter.setFont(pg.font(6.8))
        needed = 11 + painter.fontMetrics().horizontalAdvance(entry) / pg.k
        if x + needed > 281:
            x, y = 30, y + 4.2      # a second row
        pg.line(x, y + 2.1, x + 9, y + 2.1, color, width, style)
        pg.text(x + 11, y, 80, 5, entry, 6.8, False, "#26323a", wrap=False)
        x += needed + 7
    pg.text(16, 161, 265, 5, f"DESIGN VEHICLE  {path.vehicle_details}", 6.8, False, "#26323a", wrap=False)
    pg.text(16, 165.5, 265, 5, f"DESIGN TURNING RADIUS  {path.turning_radius}", 6.8, False, "#26323a", wrap=False)
    pg.text(16, 171, 60, 5, "METHOD AND LIMITS", 6.8, True, "#5d6a72")
    method = "; ".join(options.mechanics) or "Kinematic vehicle simulation"
    standards = "; ".join(options.standards + ([options.codes] if options.codes else []))
    pg.text(16, 175.5, 265, 5, f"{method}. Test clearance {options.test_gap_m:.2f} m.", 6.6, False, "#5d6a72")
    pg.text(16, 180, 265, 5, f"Standards and codes: {standards or 'not stated'}.", 6.6, False, "#5d6a72")
    if options.templates:
        pg.text(16, 184.5, 265, 5, "Vehicle templates: " + "; ".join(options.templates) + ".", 6.6, False, "#5d6a72")
    if options.sources:
        pg.text(16, 189, 265, 5, f"Sources: {options.sources}", 6.6, False, "#5d6a72", wrap=False)
    # Footer: date of study and revision.
    pg.line(12, 197, 285, 197, "#c9d0d5", 0.25)
    pg.text(12, 199, 150, 5, f"Date of study: {options.study_date or '—'}     Revision: {options.revision or '—'}",
            7, True, "#26323a", wrap=False)
    pg.text(185, 199, 100, 5, "Prepared with OpenArch Swept Paths", 6.5, False, "#8a949b",
            Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignTop, wrap=False)
    painter.restore()


def paint_pages(printer, options: ReportOptions, paths: list[PathFindings]) -> None:
    pages = [p for p in paths if p.include]
    painter = QPainter(printer)
    try:
        for index, path in enumerate(pages):
            if index:
                printer.newPage()
            rect = QRectF(printer.pageLayout().paintRectPixels(printer.resolution()))
            rect.moveTo(0, 0)
            # Keep A4 proportions inside the printable area.
            height = rect.width() * 210 / 297
            if height > rect.height():
                rect.setWidth(rect.height() * 297 / 210)
            else:
                rect.setHeight(height)
            draw_page(painter, rect, options, path, index + 1, len(pages))
    finally:
        painter.end()


def page_image(options: ReportOptions, path: PathFindings, page: int, pages: int, width: int = 1600) -> QImage:
    image = QImage(width, round(width * 210 / 297), QImage.Format.Format_ARGB32)
    image.fill(QColor("white"))
    painter = QPainter(image)
    draw_page(painter, QRectF(0, 0, image.width(), image.height()), options, path, page, pages)
    painter.end()
    return image


def _a4_printer(mode=QPrinter.PrinterMode.HighResolution) -> QPrinter:
    printer = QPrinter(mode)
    printer.setPageLayout(QPageLayout(QPageSize(QPageSize.PageSizeId.A4), QPageLayout.Orientation.Landscape,
                                      QMarginsF(6, 6, 6, 6), QPageLayout.Unit.Millimeter))
    return printer


def save_pdf(target: Path, options: ReportOptions, paths: list[PathFindings]) -> None:
    printer = _a4_printer()
    printer.setOutputFormat(QPrinter.OutputFormat.PdfFormat)
    printer.setOutputFileName(str(target))
    paint_pages(printer, options, paths)


def save_docx(target: Path, options: ReportOptions, paths: list[PathFindings]) -> None:
    """An editable Word document with the same content as the printed pages."""
    import tempfile

    from docx import Document
    from docx.enum.section import WD_ORIENT
    from docx.enum.table import WD_TABLE_ALIGNMENT
    from docx.enum.text import WD_BREAK
    from docx.oxml import OxmlElement
    from docx.oxml.ns import qn
    from docx.shared import Mm, Pt, RGBColor

    def shade(cell, hex_color):
        props = cell._tc.get_or_add_tcPr()
        fill = OxmlElement("w:shd")
        fill.set(qn("w:val"), "clear")
        fill.set(qn("w:color"), "auto")
        fill.set(qn("w:fill"), hex_color.lstrip("#"))
        props.append(fill)

    def run(paragraph, text, size=9, bold=False, color="26323a"):
        r = paragraph.add_run(text)
        r.font.size = Pt(size)
        r.font.bold = bold
        r.font.name = "Segoe UI"
        r.font.color.rgb = RGBColor.from_string(color.lstrip("#").upper())
        return r

    document = Document()
    section = document.sections[0]
    section.orientation = WD_ORIENT.LANDSCAPE
    section.page_width, section.page_height = Mm(297), Mm(210)
    for side in ("left_margin", "right_margin"):
        setattr(section, side, Mm(12))
    section.top_margin, section.bottom_margin = Mm(10), Mm(10)
    style = document.styles["Normal"]
    style.font.name = "Segoe UI"
    style.font.size = Pt(9)
    pages = [p for p in paths if p.include]
    with tempfile.TemporaryDirectory() as folder:
        for index, path in enumerate(pages):
            heading = document.add_paragraph()
            run(heading, (options.title or "SWEPT PATH ANALYSIS").upper(), 16, True, "22313a")
            sub = document.add_paragraph()
            run(sub, "   ".join(v for v in (options.subtitle, options.study_date, path.name) if v)
                + f"   {index + 1} / {len(pages)}", 8, False, "5d6a72")
            layout = document.add_table(rows=1, cols=2)
            layout.alignment = WD_TABLE_ALIGNMENT.CENTER
            left, right = layout.rows[0].cells
            left.width, right.width = Mm(160), Mm(110)
            caption = left.paragraphs[0]
            run(caption, f"{path.name.upper()}  |  {path.moves} movement{'s' if path.moves != 1 else ''}"
                + (f" ({path.sequence})" if path.sequence else ""), 9, True)
            if path.image is not None and not path.image.isNull():
                picture = Path(folder) / f"path-{index}.png"
                path.image.save(str(picture))
                left.add_paragraph().add_run().add_picture(str(picture), width=Mm(155))
            banner = right.add_table(rows=1, cols=1)
            cell = banner.rows[0].cells[0]
            shade(cell, STATUS_COLORS.get(path.status, GREY))
            run(cell.paragraphs[0], path.heading or path.status.upper(), 9, True, "ffffff")
            run(right.add_paragraph(), "FINDING", 7.5, True, "5d6a72")
            run(right.add_paragraph(), path.findings, 9)
            run(right.add_paragraph(), "MEASURED FROM THE TESTED PATH", 7.5, True, "5d6a72")
            measured = right.add_table(rows=0, cols=2)
            measured.style = "Table Grid"
            for label, value in path.rows(options):
                row = measured.add_row().cells
                run(row[0].paragraphs[0], label, 8, False, "5d6a72")
                run(row[1].paragraphs[0], value, 8, True)
            if options.notes:
                run(right.add_paragraph(), "NOTES", 7.5, True, "5d6a72")
                run(right.add_paragraph(), options.notes, 8.5)
            key = document.add_paragraph()
            run(key, "KEY  ", 9, True, "22313a")
            for entry in path.key:
                color = KEY_STYLES.get(entry, ("#7a848c",))[0]
                run(key, "━━  ", 9, True, color)
                run(key, entry + "      ", 8)
            run(document.add_paragraph(), f"DESIGN VEHICLE  {path.vehicle_details}", 8)
            run(document.add_paragraph(), f"DESIGN TURNING RADIUS  {path.turning_radius}", 8)
            method = document.add_paragraph()
            run(method, "METHOD AND LIMITS  ", 8, True, "5d6a72")
            run(method, ("; ".join(options.mechanics) or "Kinematic vehicle simulation")
                + f". Test clearance {options.test_gap_m:.2f} m. Standards and codes: "
                + ("; ".join(options.standards + ([options.codes] if options.codes else [])) or "not stated") + ".",
                8, False, "5d6a72")
            if options.templates:
                run(document.add_paragraph(), "Vehicle templates: " + "; ".join(options.templates) + ".",
                    8, False, "5d6a72")
            if options.sources:
                run(document.add_paragraph(), f"Sources: {options.sources}", 8, False, "5d6a72")
            footer = document.add_paragraph()
            run(footer, f"Date of study: {options.study_date or '—'}     Revision: {options.revision or '—'}", 8.5, True)
            if index < len(pages) - 1:
                footer.add_run().add_break(WD_BREAK.PAGE)
        document.save(str(target))


# ---- Dialog -----------------------------------------------------------------------------


def _check_list(items, checked) -> QListWidget:
    widget = QListWidget()
    widget.setSelectionMode(QAbstractItemView.SelectionMode.NoSelection)
    for text in items:
        item = QListWidgetItem(text)
        item.setFlags(item.flags() | Qt.ItemFlag.ItemIsUserCheckable)
        item.setCheckState(Qt.CheckState.Checked if text in checked else Qt.CheckState.Unchecked)
        widget.addItem(item)
    widget.setMaximumHeight(min(22 * max(1, len(items)) + 6, 150))
    return widget


def _checked(widget: QListWidget) -> list[str]:
    return [widget.item(i).text() for i in range(widget.count())
            if widget.item(i).checkState() == Qt.CheckState.Checked]


class _PathTab(QWidget):
    def __init__(self, findings: PathFindings, options: ReportOptions, changed) -> None:
        super().__init__()
        self.findings = findings
        layout = QVBoxLayout(self)
        self.include = QCheckBox("Include this path in the report")
        self.include.setChecked(findings.include)
        layout.addWidget(self.include)
        form = QFormLayout()
        self.status = QComboBox()
        self.status.addItems([CONFORMING, NON_CONFORMING, NOT_ASSESSED])
        self.status.setCurrentText(findings.status)
        self.heading = QLineEdit(findings.heading)
        self.heading.setPlaceholderText("Banner heading, e.g. NON-CONFORMING - ENTRY MOVEMENT COUNT")
        form.addRow("Manoeuvring analysis", self.status)
        form.addRow("Heading", self.heading)
        layout.addLayout(form)
        layout.addWidget(QLabel("Findings"))
        self.text = QPlainTextEdit(findings.findings)
        self.text.setMinimumHeight(90)
        layout.addWidget(self.text)
        suggest = QPushButton("Suggest from the analysis")
        suggest.clicked.connect(lambda: self.suggest(options))
        layout.addWidget(suggest)
        layout.addWidget(QLabel("Measured from the tested path (filled in automatically)"))
        self.table = QTableWidget(0, 2)
        self.table.horizontalHeader().hide()
        self.table.verticalHeader().hide()
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        self.table.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeMode.Stretch)
        layout.addWidget(self.table, 1)
        self.refresh_table(options)
        self.status.currentTextChanged.connect(self._status_changed)
        for signal in (self.include.toggled, self.status.currentTextChanged, self.heading.textChanged,
                       self.text.textChanged):
            signal.connect(changed)

    def _status_changed(self, status: str) -> None:
        heading = self.heading.text()
        if not heading or heading.startswith(("CONFORMING", "NON-CONFORMING", "NOT ASSESSED")):
            if not heading.startswith(status.upper()):
                self.heading.setText({CONFORMING: "CONFORMING MANOEUVRE", NON_CONFORMING: "NON-CONFORMING MANOEUVRE",
                                      NOT_ASSESSED: "NOT ASSESSED"}[status])

    def suggest(self, options: ReportOptions) -> None:
        status, heading = self.findings.suggested_status(options)
        self.status.setCurrentText(status)
        self.heading.setText(heading)
        self.text.setPlainText(self.findings.suggested_findings(options))

    def refresh_table(self, options: ReportOptions) -> None:
        rows = self.findings.rows(options)
        self.table.setRowCount(len(rows))
        for row, (label, value) in enumerate(rows):
            self.table.setItem(row, 0, QTableWidgetItem(label))
            self.table.setItem(row, 1, QTableWidgetItem(value))

    def apply(self) -> None:
        f = self.findings
        f.include = self.include.isChecked()
        f.status = self.status.currentText()
        f.heading = self.heading.text().strip()
        f.findings = self.text.toPlainText().strip()


class ReportDialog(QDialog):
    """Study details, per-path findings, a live page preview, and Save and Print."""

    def __init__(self, parent, options: ReportOptions, paths: list[PathFindings], vehicles: list[str],
                 default_name: Path) -> None:
        super().__init__(parent)
        self.setWindowTitle("Analysis report")
        self.resize(1360, 860)
        self.options = options
        self.paths = paths
        self.default_name = default_name
        outer = QVBoxLayout(self)
        splitter = QSplitter()
        outer.addWidget(splitter, 1)

        # Study details.
        details = QWidget()
        form = QFormLayout(details)
        self.title = QLineEdit(options.title)
        self.subtitle = QLineEdit(options.subtitle)
        self.parking_class = QComboBox()
        self.parking_class.addItems(PARKING_CLASSES)
        self.parking_class.setCurrentText(options.parking_class)
        self.max_moves = QSpinBox()
        self.max_moves.setRange(1, 20)
        self.max_moves.setValue(options.max_moves)
        self.test_gap = QDoubleSpinBox()
        self.test_gap.setRange(0.0, 2.0)
        self.test_gap.setDecimals(2)
        self.test_gap.setSingleStep(0.05)
        self.test_gap.setSuffix(" m")
        self.test_gap.setValue(options.test_gap_m)
        self.standards = _check_list(STANDARDS, options.standards)
        self.mechanics = _check_list(MECHANICS, options.mechanics)
        self.codes = QLineEdit(options.codes)
        self.codes.setPlaceholderText("e.g. Sutherland Shire DCP 2015, Chapter 35 Parking")
        self.templates = _check_list(vehicles, options.templates or vehicles)
        self.notes = QPlainTextEdit(options.notes)
        self.notes.setMaximumHeight(80)
        self.sources = QLineEdit(options.sources)
        self.study_date = QDateEdit()
        self.study_date.setCalendarPopup(True)
        self.study_date.setDisplayFormat("d MMMM yyyy")
        parsed = QDate.fromString(options.study_date, "d MMMM yyyy")
        self.study_date.setDate(parsed if parsed.isValid() else QDate.currentDate())
        self.revision = QLineEdit(options.revision)
        form.addRow("Title", self.title)
        form.addRow("Subtitle", self.subtitle)
        form.addRow("Parking class", self.parking_class)
        form.addRow("Moves allowed", self.max_moves)
        form.addRow("Test clearance", self.test_gap)
        form.addRow("Applicable standards", self.standards)
        form.addRow("Movement mechanics", self.mechanics)
        form.addRow("Codes", self.codes)
        form.addRow("Vehicle templates", self.templates)
        form.addRow("Notes", self.notes)
        form.addRow("Sources", self.sources)
        form.addRow("Date of study", self.study_date)
        form.addRow("Revision", self.revision)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(details)
        scroll.setMinimumWidth(380)
        splitter.addWidget(scroll)

        # One tab per path.
        self.tabs = QTabWidget()
        self.path_tabs: list[_PathTab] = []
        for findings in paths:
            tab = _PathTab(findings, options, self._refresh_preview)
            self.path_tabs.append(tab)
            self.tabs.addTab(tab, findings.name)
        self.tabs.currentChanged.connect(self._refresh_preview)
        splitter.addWidget(self.tabs)

        # Preview of the current path's page.
        preview_box = QGroupBox("Page preview")
        preview_layout = QVBoxLayout(preview_box)
        self.preview = QLabel()
        self.preview.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.preview.setMinimumWidth(420)
        preview_layout.addWidget(self.preview, 1)
        splitter.addWidget(preview_box)
        splitter.setSizes([400, 420, 540])

        for widget in (self.title, self.subtitle, self.codes, self.sources, self.revision):
            widget.textChanged.connect(self._refresh_preview)
        for widget in (self.standards, self.mechanics, self.templates):
            widget.itemChanged.connect(self._refresh_preview)
        self.parking_class.currentTextChanged.connect(self._refresh_preview)
        self.max_moves.valueChanged.connect(self._refresh_preview)
        self.test_gap.valueChanged.connect(self._refresh_preview)
        self.notes.textChanged.connect(self._refresh_preview)
        self.study_date.dateChanged.connect(self._refresh_preview)

        buttons = QDialogButtonBox()
        self.save_button = buttons.addButton("Save…", QDialogButtonBox.ButtonRole.ActionRole)
        self.save_button.setToolTip("Save as an editable Word document (.docx) or as a PDF")
        self.print_button = buttons.addButton("Print…", QDialogButtonBox.ButtonRole.ActionRole)
        close = buttons.addButton(QDialogButtonBox.StandardButton.Close)
        close.clicked.connect(self.accept)
        self.save_button.clicked.connect(self.save)
        self.print_button.clicked.connect(self.print_report)
        outer.addWidget(buttons)
        self._refresh_preview()

    def collect(self) -> ReportOptions:
        o = self.options
        o.title = self.title.text().strip()
        o.subtitle = self.subtitle.text().strip()
        o.parking_class = self.parking_class.currentText()
        o.max_moves = self.max_moves.value()
        o.test_gap_m = self.test_gap.value()
        o.standards = _checked(self.standards)
        o.mechanics = _checked(self.mechanics)
        o.codes = self.codes.text().strip()
        o.templates = _checked(self.templates)
        o.notes = self.notes.toPlainText().strip()
        o.sources = self.sources.text().strip()
        o.study_date = self.study_date.date().toString("d MMMM yyyy")
        o.revision = self.revision.text().strip()
        for tab in self.path_tabs:
            tab.apply()
        return o

    def _refresh_preview(self, *_args) -> None:
        options = self.collect()
        for tab in self.path_tabs:
            tab.refresh_table(options)
        index = max(0, self.tabs.currentIndex())
        if not self.paths:
            return
        included = [p for p in self.paths if p.include]
        path = self.paths[index]
        page = included.index(path) + 1 if path in included else 0
        image = page_image(options, path, page, len(included), 1400)
        width = max(320, self.preview.width() - 8)
        from PySide6.QtGui import QPixmap

        self.preview.setPixmap(QPixmap.fromImage(image).scaledToWidth(width, Qt.TransformationMode.SmoothTransformation))

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        if hasattr(self, "preview"):
            self._refresh_preview()

    def save(self) -> None:
        options = self.collect()
        if not any(p.include for p in self.paths):
            QMessageBox.information(self, "Analysis report", "Include at least one path.")
            return
        filename, chosen = QFileDialog.getSaveFileName(
            self, "Save analysis report", str(self.default_name.with_suffix(".docx")),
            "Word document, editable (*.docx);;PDF (*.pdf)",
        )
        if not filename:
            return
        target = Path(filename)
        pdf = target.suffix.lower() == ".pdf" or ("pdf" in chosen.lower() and target.suffix.lower() != ".docx")
        target = target.with_suffix(".pdf" if pdf else ".docx")
        try:
            if pdf:
                save_pdf(target, options, self.paths)
            else:
                save_docx(target, options, self.paths)
        except Exception as error:  # noqa: BLE001 - shown to the user
            QMessageBox.critical(self, "Could not save the report", str(error))
            return
        QMessageBox.information(self, "Analysis report", f"Saved {target.name}")

    def print_report(self) -> None:
        options = self.collect()
        printer = _a4_printer()
        dialog = QPrintDialog(printer, self)
        if dialog.exec() != QDialog.DialogCode.Accepted:
            return
        printer.setPageOrientation(QPageLayout.Orientation.Landscape)
        paint_pages(printer, options, self.paths)

