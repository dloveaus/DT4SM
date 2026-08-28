"""
Enable Aerospace branded Excel workbook builder.

Usage:
    from ea_workbook import create_ea_workbook, add_data_sheet, apply_traffic_lights, finalise_workbook
"""

import os
import shutil
import tempfile
from datetime import datetime
from zipfile import ZipFile, ZIP_DEFLATED
try:
    from lxml import etree
except ImportError:  # theme patching is optional
    etree = None
from openpyxl import Workbook
from openpyxl.styles import Font, PatternFill, Alignment, Border, Side, NamedStyle
from openpyxl.utils import get_column_letter
from openpyxl.drawing.image import Image as XlImage
from openpyxl.worksheet.page import PageMargins
from openpyxl.worksheet.properties import PageSetupProperties

# ── EA Brand Colours ──────────────────────────────────────────────────────────
EA_ORANGE     = "FF7200"
EA_CHARCOAL   = "333333"
EA_NAVY       = "131A2B"
EA_BLUE       = "6188CD"
EA_LIGHT_GREY = "D5D5D5"
EA_WHITE      = "FFFFFF"
EA_RED        = "C00000"
EA_GREEN      = "3ED292"
EA_AMBER      = "FFC000"
EA_CYAN       = "00DBFF"
EA_PURPLE     = "9A57CD"
EA_BLUE_TINT  = "DCE6F1"

# ── Reusable styles ──────────────────────────────────────────────────────────
HEADER_FONT   = Font(name="Arial", bold=True, size=11, color=EA_WHITE)
HEADER_FILL   = PatternFill("solid", fgColor=EA_ORANGE)
SUBHEADER_FONT = Font(name="Arial", bold=True, size=10, color=EA_WHITE)
SUBHEADER_FILL = PatternFill("solid", fgColor=EA_BLUE)
BODY_FONT     = Font(name="Arial", size=10, color=EA_CHARCOAL)
BODY_FONT_BOLD = Font(name="Arial", size=10, color=EA_CHARCOAL, bold=True)
ALT_ROW_FILL  = PatternFill("solid", fgColor=EA_BLUE_TINT)
NO_FILL       = PatternFill(fill_type=None)
THIN_BORDER   = Border(
    left=Side(style="thin", color=EA_LIGHT_GREY),
    right=Side(style="thin", color=EA_LIGHT_GREY),
    top=Side(style="thin", color=EA_LIGHT_GREY),
    bottom=Side(style="thin", color=EA_LIGHT_GREY),
)
BODY_ALIGN    = Alignment(vertical="top", wrap_text=False)
BODY_ALIGN_WRAP = Alignment(vertical="top", wrap_text=True)
CENTER_ALIGN  = Alignment(horizontal="center", vertical="top")

# Logo aspect ratio is ~4.15:1
LOGO_HEADER_WIDTH  = 120  # px
LOGO_HEADER_HEIGHT = 29   # px


def _logo_path():
    """Resolve the EA logo path relative to this script."""
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.join(here, "..", "assets", "ea-logo.png")


def _apply_page_setup(sheet, logo_path=None, title=""):
    """Configure landscape A4 printing with logo header and footers."""
    sheet.page_setup.orientation = "landscape"
    sheet.page_setup.paperSize = sheet.PAPERSIZE_A4
    sheet.page_setup.fitToWidth = 1
    sheet.page_setup.fitToHeight = 0
    sheet.sheet_properties.pageSetUpPr = PageSetupProperties(fitToPage=True)

    # Margins in inches: L/R 1.5cm≈0.59", T 2.0cm≈0.79", B 1.5cm≈0.59"
    sheet.page_margins = PageMargins(
        left=0.59, right=0.59, top=0.79, bottom=0.59,
        header=0.3, footer=0.3
    )

    # Header: logo top-right on every printed page
    if logo_path and os.path.exists(logo_path):
        sheet.oddHeader.right.text = "&G"
        img = XlImage(logo_path)
        img.width = LOGO_HEADER_WIDTH
        img.height = LOGO_HEADER_HEIGHT
        sheet.oddHeader.right.image = img

    # Footers
    left_text = title if title else "&A"  # &A = sheet name
    sheet.oddFooter.left.text = left_text
    sheet.oddFooter.left.font = "Arial"
    sheet.oddFooter.left.size = 8
    sheet.oddFooter.left.color = EA_CHARCOAL

    sheet.oddFooter.center.text = "Confidential — Enable Aerospace Pty Ltd"
    sheet.oddFooter.center.font = "Arial"
    sheet.oddFooter.center.size = 8
    sheet.oddFooter.center.color = EA_CHARCOAL

    sheet.oddFooter.right.text = "Page &P of &N"
    sheet.oddFooter.right.font = "Arial"
    sheet.oddFooter.right.size = 8
    sheet.oddFooter.right.color = EA_CHARCOAL


def create_ea_workbook(
    title,
    description="",
    doc_number="",
    revision="Rev A",
    date=None,
    prepared_by="",
    approved_by="",
    status="Draft",
    confidentiality="CONFIDENTIAL — Enable Aerospace Pty Ltd",
    abstract="",
):
    """
    Create a new workbook with an EA-branded Cover sheet.

    Returns the openpyxl Workbook object. The Cover sheet is already populated.
    """
    wb = Workbook()
    ws = wb.active
    ws.title = "Cover"

    logo_path = _logo_path()
    date = date or datetime.now().strftime("%d %b %Y")

    # ── White background (default) — print-friendly cover ──
    # No bulk fill needed; white is the default.

    # Column widths to create a nice layout
    ws.column_dimensions["A"].width = 4    # left gutter
    ws.column_dimensions["B"].width = 22   # labels
    ws.column_dimensions["C"].width = 30   # values
    ws.column_dimensions["D"].width = 5    # spacer
    ws.column_dimensions["E"].width = 22   # labels col 2
    ws.column_dimensions["F"].width = 25   # values col 2
    ws.column_dimensions["G"].width = 5    # spacer
    ws.column_dimensions["H"].width = 20   # logo area
    ws.column_dimensions["I"].width = 4    # right gutter

    # ── Logo (top right) ──
    if os.path.exists(logo_path):
        logo = XlImage(logo_path)
        logo.width = 280
        logo.height = 67
        ws.add_image(logo, "F1")

    # ── Orange accent bar across the top (row 5) ──
    orange_fill = PatternFill("solid", fgColor=EA_ORANGE)
    for col in range(1, 10):
        ws.cell(row=5, column=col).fill = orange_fill
    ws.row_dimensions[5].height = 6

    # ── Title ──
    title_cell = ws.cell(row=7, column=2)
    title_cell.value = title
    title_cell.font = Font(name="Arial", bold=True, size=24, color=EA_CHARCOAL)
    title_cell.alignment = Alignment(horizontal="left", vertical="center")
    ws.merge_cells("B7:H8")

    # ── Thin orange separator below title ──
    for col in range(2, 9):
        ws.cell(row=9, column=col).fill = orange_fill
    ws.row_dimensions[9].height = 4

    # ── Document info block ──
    label_font = Font(name="Arial", bold=True, size=11, color=EA_ORANGE)
    value_font = Font(name="Arial", size=11, color=EA_CHARCOAL)

    info_fields = [
        ("Document Number", doc_number, 11),
        ("Revision", revision, 12),
        ("Date", date, 13),
        ("Status", status, 14),
        ("Prepared By", prepared_by, 15),
        ("Approved By", approved_by, 16),
    ]

    for label, value, row in info_fields:
        lc = ws.cell(row=row, column=2)
        lc.value = label
        lc.font = label_font
        lc.alignment = Alignment(horizontal="right", vertical="center")

        vc = ws.cell(row=row, column=3)
        vc.value = value
        vc.font = value_font
        vc.alignment = Alignment(horizontal="left", vertical="center")

    # ── Confidentiality ──
    conf_label = ws.cell(row=18, column=2)
    conf_label.value = "Confidentiality"
    conf_label.font = label_font
    conf_label.alignment = Alignment(horizontal="right", vertical="center")

    conf_val = ws.cell(row=18, column=3)
    conf_val.value = confidentiality
    conf_val.font = Font(name="Arial", bold=True, size=11, color=EA_RED)
    conf_val.alignment = Alignment(horizontal="left", vertical="center")
    ws.merge_cells("C18:H18")

    # ── Abstract / Executive Summary ──
    abs_header = ws.cell(row=20, column=2)
    abs_header.value = "Abstract"
    abs_header.font = Font(name="Arial", bold=True, size=14, color=EA_ORANGE)

    # Orange line under abstract header
    for col in range(2, 9):
        ws.cell(row=21, column=col).fill = orange_fill
    ws.row_dimensions[21].height = 3

    abs_text = ws.cell(row=22, column=2)
    abs_text.value = abstract if abstract else description
    abs_text.font = Font(name="Arial", size=11, color=EA_CHARCOAL)
    abs_text.alignment = Alignment(horizontal="left", vertical="top", wrap_text=True)
    ws.merge_cells("B22:H30")

    # ── Confidentiality notice at bottom ──
    notice = (
        "This document contains confidential and proprietary information of "
        "Enable Aerospace Pty Ltd. It must not be reproduced, distributed, or "
        "disclosed to third parties without prior written consent."
    )
    notice_cell = ws.cell(row=35, column=2)
    notice_cell.value = notice
    notice_cell.font = Font(name="Arial", italic=True, size=9, color="999999")
    notice_cell.alignment = Alignment(horizontal="left", vertical="center", wrap_text=True)
    ws.merge_cells("B35:H37")

    # ── Bottom orange accent bar ──
    for col in range(1, 10):
        ws.cell(row=39, column=col).fill = orange_fill
    ws.row_dimensions[39].height = 6

    # ── Print setup for cover ──
    _apply_page_setup(ws, logo_path=None, title=title)  # No header logo on cover (logo is inline)
    ws.page_setup.orientation = "landscape"
    ws.page_setup.paperSize = ws.PAPERSIZE_A4
    ws.sheet_properties.pageSetUpPr = PageSetupProperties(fitToPage=True)
    ws.page_setup.fitToWidth = 1
    ws.page_setup.fitToHeight = 1  # Cover should fit on one page

    # Hide gridlines on cover
    ws.sheet_view.showGridLines = False

    return wb


def add_data_sheet(
    wb,
    name,
    headers,
    data=None,
    col_widths=None,
    freeze_row=1,
    title_for_footer="",
):
    """
    Add a branded data sheet to the workbook.

    Args:
        wb: The workbook (from create_ea_workbook)
        name: Sheet tab name
        headers: List of column header strings
        data: Optional list of rows (each row is a list of values)
        col_widths: Optional dict mapping column index (0-based) to width in characters
        freeze_row: Row number to freeze panes at (default 1 = freeze header row)
        title_for_footer: Text for the left footer (defaults to sheet name)

    Returns:
        The worksheet object for further customisation.
    """
    ws = wb.create_sheet(title=name)
    logo_path = _logo_path()

    # ── Write headers ──
    for col_idx, header in enumerate(headers, 1):
        cell = ws.cell(row=1, column=col_idx)
        cell.value = header
        cell.font = HEADER_FONT
        cell.fill = HEADER_FILL
        cell.alignment = Alignment(horizontal="center", vertical="center", wrap_text=True)
        cell.border = THIN_BORDER

    ws.row_dimensions[1].height = 28

    # ── Write data ──
    if data:
        for row_idx, row_data in enumerate(data, 2):
            for col_idx, value in enumerate(row_data, 1):
                cell = ws.cell(row=row_idx, column=col_idx)
                cell.value = value
                cell.font = BODY_FONT
                cell.border = THIN_BORDER
                cell.alignment = BODY_ALIGN  # top-aligned, no wrap by default
                # Alternating row shading
                if row_idx % 2 == 0:
                    cell.fill = ALT_ROW_FILL
                else:
                    cell.fill = NO_FILL

    # ── Column widths ──
    if col_widths:
        for col_idx, width in col_widths.items():
            ws.column_dimensions[get_column_letter(col_idx + 1)].width = width
    else:
        _auto_fit_columns(ws, headers, data)

    # ── Freeze panes ──
    if freeze_row:
        ws.freeze_panes = f"A{freeze_row + 1}"

    # ── Print setup ──
    _apply_page_setup(ws, logo_path=logo_path, title=title_for_footer or name)

    # Print title rows (repeat header on every printed page)
    ws.print_title_rows = "1:1"

    return ws


def add_subheader_row(ws, row_num, text, col_count):
    """Insert a sub-header row spanning all columns with blue fill."""
    ws.merge_cells(
        start_row=row_num, start_column=1,
        end_row=row_num, end_column=col_count
    )
    cell = ws.cell(row=row_num, column=1)
    cell.value = text
    cell.font = SUBHEADER_FONT
    cell.fill = SUBHEADER_FILL
    cell.alignment = Alignment(horizontal="left", vertical="center")
    cell.border = THIN_BORDER


def apply_traffic_lights(ws, col_letter, start_row, end_row, rules=None):
    """
    Apply red/amber/green fill to cells based on their values.

    Args:
        ws: Worksheet
        col_letter: Column letter (e.g., "E")
        start_row: First data row
        end_row: Last data row
        rules: Optional dict mapping cell values to colours.
               Defaults to {"Red": EA_RED, "Amber": EA_AMBER, "Green": EA_GREEN,
                            "High": EA_RED, "Medium": EA_AMBER, "Low": EA_GREEN}
    """
    if rules is None:
        rules = {
            "Red": EA_RED, "Amber": EA_AMBER, "Green": EA_GREEN,
            "HIGH": EA_RED, "MEDIUM": EA_AMBER, "LOW": EA_GREEN,
            "High": EA_RED, "Medium": EA_AMBER, "Low": EA_GREEN,
            "Critical": EA_RED, "Warning": EA_AMBER, "OK": EA_GREEN,
            "Fail": EA_RED, "At Risk": EA_AMBER, "Pass": EA_GREEN,
            "No": EA_RED, "Partial": EA_AMBER, "Yes": EA_GREEN,
        }

    for row in range(start_row, end_row + 1):
        cell = ws[f"{col_letter}{row}"]
        val = str(cell.value).strip() if cell.value else ""
        if val in rules:
            colour = rules[val]
            cell.fill = PatternFill("solid", fgColor=colour)
            # Use white text on darker fills for contrast, no bold
            if colour in (EA_RED, EA_GREEN):
                cell.font = Font(name="Arial", size=10, color=EA_WHITE)
            else:
                cell.font = Font(name="Arial", size=10, color=EA_CHARCOAL)
            cell.alignment = CENTER_ALIGN


def _auto_fit_columns(ws, headers, data):
    """
    Set column widths to fit content on one line where possible.

    Strategy: size each column to its longest value + padding, up to a generous
    per-column cap (50 chars). If the total exceeds the A4 landscape printable
    width (~105 chars in Arial 10pt), scale down proportionally, and any column
    whose content no longer fits on one line gets wrap_text enabled.
    """
    max_total = 105  # target total character width for A4 landscape

    # Measure natural (single-line) width for each column
    natural_widths = []
    for i, header in enumerate(headers):
        hdr_text = str(header).replace("\n", " ") if header else ""
        max_len = len(hdr_text)
        if data:
            for row in data:
                if i < len(row) and row[i] is not None:
                    max_len = max(max_len, len(str(row[i])))
        natural_widths.append(max_len + 3)  # padding

    # Cap individual columns
    capped = [min(w, 50) for w in natural_widths]

    # Scale if total exceeds page width
    total = sum(capped)
    if total > max_total:
        scale = max_total / total
        final_widths = [max(8, int(w * scale)) for w in capped]
    else:
        final_widths = capped

    for i, w in enumerate(final_widths):
        ws.column_dimensions[get_column_letter(i + 1)].width = w

    return final_widths, natural_widths


def _apply_wrap_where_needed(ws, final_widths, natural_widths):
    """
    Enable wrap_text only on cells whose content exceeds the allocated column
    width. Keeps short-content cells clean and single-line.
    """
    for col_idx in range(len(final_widths)):
        col_letter = get_column_letter(col_idx + 1)
        # Only bother if the column was squeezed below its natural width
        if final_widths[col_idx] < natural_widths[col_idx]:
            for row in range(2, ws.max_row + 1):
                cell = ws.cell(row=row, column=col_idx + 1)
                val = str(cell.value) if cell.value is not None else ""
                if len(val) > final_widths[col_idx] - 2:
                    cell.alignment = Alignment(
                        vertical="top",
                        wrap_text=True,
                        horizontal=cell.alignment.horizontal,
                    )


def _register_ea_styles(wb):
    """
    Register named cell styles in the workbook so the EA brand colours
    appear in Excel's Cell Styles gallery for manual authoring.
    """
    styles = [
        ("EA Header", Font(name="Arial", bold=True, size=11, color=EA_WHITE),
         PatternFill("solid", fgColor=EA_ORANGE), Alignment(horizontal="center", vertical="center")),
        ("EA Subheader", Font(name="Arial", bold=True, size=10, color=EA_WHITE),
         PatternFill("solid", fgColor=EA_BLUE), Alignment(horizontal="left", vertical="top")),
        ("EA Body", Font(name="Arial", size=10, color=EA_CHARCOAL),
         PatternFill(fill_type=None), Alignment(vertical="top")),
        ("EA Body Alt", Font(name="Arial", size=10, color=EA_CHARCOAL),
         PatternFill("solid", fgColor=EA_BLUE_TINT), Alignment(vertical="top")),
        ("EA Accent Orange", Font(name="Arial", size=10, color=EA_WHITE),
         PatternFill("solid", fgColor=EA_ORANGE), Alignment(vertical="top")),
        ("EA Accent Blue", Font(name="Arial", size=10, color=EA_WHITE),
         PatternFill("solid", fgColor=EA_BLUE), Alignment(vertical="top")),
        ("EA Accent Navy", Font(name="Arial", size=10, color=EA_WHITE),
         PatternFill("solid", fgColor=EA_NAVY), Alignment(vertical="top")),
        ("EA RAG Red", Font(name="Arial", size=10, color=EA_WHITE),
         PatternFill("solid", fgColor=EA_RED), Alignment(horizontal="center", vertical="top")),
        ("EA RAG Amber", Font(name="Arial", size=10, color=EA_CHARCOAL),
         PatternFill("solid", fgColor=EA_AMBER), Alignment(horizontal="center", vertical="top")),
        ("EA RAG Green", Font(name="Arial", size=10, color=EA_WHITE),
         PatternFill("solid", fgColor=EA_GREEN), Alignment(horizontal="center", vertical="top")),
        ("EA Input", Font(name="Arial", size=10, color="0000FF"),
         PatternFill("solid", fgColor="FFFFCC"), Alignment(vertical="top")),
        ("EA Total", Font(name="Arial", bold=True, size=10, color=EA_CHARCOAL),
         PatternFill(fill_type=None), Alignment(vertical="top")),
        ("EA Highlight", Font(name="Arial", size=10, color=EA_CHARCOAL),
         PatternFill("solid", fgColor=EA_CYAN), Alignment(vertical="top")),
    ]

    for name, font, fill, align in styles:
        if name not in wb.named_styles:
            ns = NamedStyle(name=name)
            ns.font = font
            ns.fill = fill
            ns.alignment = align
            ns.border = THIN_BORDER
            wb.add_named_style(ns)


def _patch_ea_theme(xlsx_path):
    """
    Patch the saved .xlsx file to replace the default Office theme with the
    Enable Aerospace theme.  This sets:
      - Theme name → "Enable Aerospace"
      - Colour scheme name → "Enable Aerospace" (appears in Page Layout → Colors)
      - Font scheme → Arial body + Arial headings (appears in Page Layout → Fonts)

    The EA colour scheme matches the PowerPoint template exactly.
    """
    if etree is None:
        return  # lxml not installed; keep the default Office theme

    NS_A = "http://schemas.openxmlformats.org/drawingml/2006/main"

    # The replacement colour scheme XML — matches the EA PowerPoint theme
    ea_clr_scheme = f"""<a:clrScheme xmlns:a="{NS_A}" name="Enable Aerospace">
  <a:dk1><a:srgbClr val="{EA_CHARCOAL}"/></a:dk1>
  <a:lt1><a:sysClr val="window" lastClr="FFFFFF"/></a:lt1>
  <a:dk2><a:srgbClr val="{EA_NAVY}"/></a:dk2>
  <a:lt2><a:srgbClr val="{EA_LIGHT_GREY}"/></a:lt2>
  <a:accent1><a:srgbClr val="{EA_BLUE}"/></a:accent1>
  <a:accent2><a:srgbClr val="{EA_ORANGE}"/></a:accent2>
  <a:accent3><a:srgbClr val="{EA_GREEN}"/></a:accent3>
  <a:accent4><a:srgbClr val="{EA_RED}"/></a:accent4>
  <a:accent5><a:srgbClr val="{EA_PURPLE}"/></a:accent5>
  <a:accent6><a:srgbClr val="{EA_CYAN}"/></a:accent6>
  <a:hlink><a:srgbClr val="C55A11"/></a:hlink>
  <a:folHlink><a:srgbClr val="7F7F7F"/></a:folHlink>
</a:clrScheme>"""

    # Font scheme — Arial for both headings and body
    ea_font_scheme = f"""<a:fontScheme xmlns:a="{NS_A}" name="Enable Aerospace">
  <a:majorFont>
    <a:latin typeface="Arial"/>
    <a:ea typeface=""/>
    <a:cs typeface=""/>
  </a:majorFont>
  <a:minorFont>
    <a:latin typeface="Arial"/>
    <a:ea typeface=""/>
    <a:cs typeface=""/>
  </a:minorFont>
</a:fontScheme>"""

    new_clr = etree.fromstring(ea_clr_scheme.encode())
    new_font = etree.fromstring(ea_font_scheme.encode())

    # Read, patch, rewrite the xlsx (which is a zip)
    tmp_fd, tmp_path = tempfile.mkstemp(suffix=".xlsx")
    os.close(tmp_fd)

    with ZipFile(xlsx_path, "r") as zin, ZipFile(tmp_path, "w", ZIP_DEFLATED) as zout:
        for item in zin.infolist():
            data = zin.read(item.filename)

            if item.filename == "xl/theme/theme1.xml":
                root = etree.fromstring(data)

                # Set theme name
                root.attrib["name"] = "Enable Aerospace"

                # Replace colour scheme
                ns = {"a": NS_A}
                theme_elements = root.find("a:themeElements", ns)
                if theme_elements is not None:
                    old_clr = theme_elements.find("a:clrScheme", ns)
                    if old_clr is not None:
                        idx = list(theme_elements).index(old_clr)
                        theme_elements.remove(old_clr)
                        theme_elements.insert(idx, new_clr)

                    old_font = theme_elements.find("a:fontScheme", ns)
                    if old_font is not None:
                        idx = list(theme_elements).index(old_font)
                        theme_elements.remove(old_font)
                        theme_elements.insert(idx, new_font)

                data = etree.tostring(root, xml_declaration=True, encoding="UTF-8", standalone=True)

            zout.writestr(item, data)

    shutil.move(tmp_path, xlsx_path)


def finalise_workbook(wb, output_path):
    """
    Final pass: register EA named styles, auto-fit columns, enable wrap only
    where needed, save, then patch the theme XML so the Enable Aerospace colour
    scheme and theme appear in Excel's Page Layout ribbon.
    """
    _register_ea_styles(wb)

    for ws in wb.worksheets:
        if ws.title == "Cover":
            continue
        if ws.max_row > 1 and ws.max_column > 0:
            headers = [ws.cell(row=1, column=c).value for c in range(1, ws.max_column + 1)]
            data = []
            for r in range(2, ws.max_row + 1):
                data.append([ws.cell(row=r, column=c).value for c in range(1, ws.max_column + 1)])
            final_w, natural_w = _auto_fit_columns(ws, headers, data)
            _apply_wrap_where_needed(ws, final_w, natural_w)

    wb.save(output_path)
    _patch_ea_theme(output_path)
    print(f"Saved: {output_path}")
    return output_path
