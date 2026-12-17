"""Build the formatted VP774A Group Final Project Report (.docx) from the University of Skövde template."""

from pathlib import Path
import copy
import docx
from docx.shared import Inches, Pt, Cm, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.enum.section import WD_ORIENT, WD_SECTION
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.oxml import OxmlElement, parse_xml
from docx.oxml.ns import qn, nsdecls

BASE_DIR = Path('/home/mullai/fika/report_evidence')
TEMPLATE_PATH = BASE_DIR / 'Individual_Reports/sample group report/Report-CoffeeProject(1).docx'
OUT_DOCX = BASE_DIR / '12_Group_Final_Project_Report_FINAL.docx'

FIG_GROUP = BASE_DIR / 'figures/group_report'
FIG_MAIN = BASE_DIR / 'figures'
DIAG_MAIN = BASE_DIR / 'diagrams'
DIAG_SUB = BASE_DIR / 'diagrams/subsystems'


def set_update_fields(doc: docx.Document) -> None:
    """Enable automatic field/TOC updates when opened in Word."""
    settings = doc.settings.element
    update_fields = OxmlElement('w:updateFields')
    update_fields.set(qn('w:val'), 'true')
    settings.append(update_fields)


def clear_main_body_from_paragraph(doc: docx.Document, start_idx: int) -> None:
    """Remove all body paragraphs and tables from start_idx onward, keeping section break."""
    body = doc.element.body
    start_p = doc.paragraphs[start_idx]._p
    children = list(body)
    found = False
    for child in children:
        if child is start_p:
            found = True
        if found and not child.tag.endswith('sectPr'):
            body.remove(child)


def add_body_p(doc: docx.Document, text: str, bold_prefix: str = None) -> docx.text.paragraph.Paragraph:
    """Add a justified Normal (Web) body paragraph in serif font."""
    p = doc.add_paragraph(style='Normal (Web)')
    p.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
    p.paragraph_format.space_before = Pt(0)
    p.paragraph_format.space_after = Pt(6)
    p.paragraph_format.line_spacing = 1.15
    if bold_prefix:
        r_pre = p.add_run(bold_prefix)
        r_pre.bold = True
        r_pre.font.name = 'Georgia'
        r_pre.font.size = Pt(10.5)
    r = p.add_run(text)
    r.font.name = 'Georgia'
    r.font.size = Pt(10.5)
    return p


def add_bullet(doc: docx.Document, text: str, bold_prefix: str = None) -> docx.text.paragraph.Paragraph:
    """Add a clean justified bullet item using hanging indent."""
    p = doc.add_paragraph(style='Normal (Web)')
    p.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
    p.paragraph_format.left_indent = Inches(0.30)
    p.paragraph_format.first_line_indent = Inches(-0.16)
    p.paragraph_format.space_before = Pt(0)
    p.paragraph_format.space_after = Pt(4)
    p.paragraph_format.line_spacing = 1.13
    rb = p.add_run('•  ')
    rb.font.name = 'Georgia'
    rb.font.size = Pt(10.5)
    if bold_prefix:
        r_pre = p.add_run(bold_prefix)
        r_pre.bold = True
        r_pre.font.name = 'Georgia'
        r_pre.font.size = Pt(10.5)
    r = p.add_run(text)
    r.font.name = 'Georgia'
    r.font.size = Pt(10.5)
    return p


def add_h1(doc: docx.Document, text: str, unnumbered: bool = False) -> docx.text.paragraph.Paragraph:
    p = doc.add_paragraph(text, style='Rubrik 1')
    p.paragraph_format.space_before = Pt(14)
    p.paragraph_format.space_after = Pt(6)
    p.paragraph_format.keep_with_next = True
    if unnumbered:
        pPr = p._p.get_or_add_pPr()
        numPr = parse_xml(f'<w:numPr {nsdecls("w")}><w:numId w:val="0"/></w:numPr>')
        pPr.append(numPr)
        p.paragraph_format.left_indent = Inches(0)
        p.paragraph_format.first_line_indent = Inches(0)
    return p


def add_h2(doc: docx.Document, text: str) -> docx.text.paragraph.Paragraph:
    p = doc.add_paragraph(text, style='Heading 2')
    p.paragraph_format.space_before = Pt(11)
    p.paragraph_format.space_after = Pt(4)
    p.paragraph_format.keep_with_next = True
    pPr = p._p.get_or_add_pPr()
    pPr.append(parse_xml(f'<w:numPr {nsdecls("w")}><w:numId w:val="0"/></w:numPr>'))
    p.paragraph_format.left_indent = Inches(0)
    p.paragraph_format.first_line_indent = Inches(0)
    return p


def add_h3(doc: docx.Document, text: str) -> docx.text.paragraph.Paragraph:
    p = doc.add_paragraph(text, style='Heading 3')
    p.paragraph_format.space_before = Pt(8)
    p.paragraph_format.space_after = Pt(3)
    p.paragraph_format.keep_with_next = True
    pPr = p._p.get_or_add_pPr()
    pPr.append(parse_xml(f'<w:numPr {nsdecls("w")}><w:numId w:val="0"/></w:numPr>'))
    p.paragraph_format.left_indent = Inches(0)
    p.paragraph_format.first_line_indent = Inches(0)
    return p


def add_figure(doc: docx.Document, img_path: Path, caption: str, width_in: float = 5.4, height_in: float = None) -> None:
    """Insert a centered figure with italic caption matching the template."""
    p_img = doc.add_paragraph()
    p_img.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p_img.paragraph_format.space_before = Pt(6)
    p_img.paragraph_format.space_after = Pt(2)
    p_img.paragraph_format.keep_with_next = True
    run = p_img.add_run()
    if height_in is not None:
        run.add_picture(str(img_path), height=Inches(height_in))
    else:
        run.add_picture(str(img_path), width=Inches(width_in))

    p_cap = doc.add_paragraph()
    p_cap.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p_cap.paragraph_format.space_before = Pt(0)
    p_cap.paragraph_format.space_after = Pt(8)
    rc = p_cap.add_run(caption)
    rc.italic = True
    rc.font.name = 'Georgia'
    rc.font.size = Pt(9.5)
    rc.font.color.rgb = RGBColor(0x37, 0x41, 0x51)


def style_booktabs_table(table: docx.table.Table) -> None:
    """Apply clean academic booktabs borders (top, header-bottom, table-bottom, no vertical lines)."""
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    tblPr = table._tbl.tblPr
    borders = parse_xml(
        f'<w:tblBorders {nsdecls("w")}>'
        '<w:top w:val="single" w:sz="8" w:space="0" w:color="1F2937"/>'
        '<w:bottom w:val="single" w:sz="8" w:space="0" w:color="1F2937"/>'
        '<w:insideH w:val="none"/>'
        '<w:left w:val="none"/>'
        '<w:right w:val="none"/>'
        '<w:insideV w:val="none"/>'
        '</w:tblBorders>'
    )
    existing = tblPr.find(qn('w:tblBorders'))
    if existing is not None:
        tblPr.remove(existing)
    tblPr.append(borders)

    # Header bottom rule
    for cell in table.rows[0].cells:
        tcPr = cell._tc.get_or_add_tcPr()
        tcBorders = parse_xml(
            f'<w:tcBorders {nsdecls("w")}>'
            '<w:bottom w:val="single" w:sz="6" w:space="0" w:color="1F2937"/>'
            '</w:tcBorders>'
        )
        tcPr.append(tcBorders)


def add_table(doc: docx.Document, caption: str, headers: list[str], rows: list[list[str]], col_widths_in: list[float] = None) -> None:
    """Add an italic caption above a booktabs-styled table."""
    p_cap = doc.add_paragraph()
    p_cap.paragraph_format.space_before = Pt(6)
    p_cap.paragraph_format.space_after = Pt(2)
    p_cap.paragraph_format.keep_with_next = True
    rc = p_cap.add_run(caption)
    rc.italic = True
    rc.font.name = 'Georgia'
    rc.font.size = Pt(9.5)

    table = doc.add_table(rows=1 + len(rows), cols=len(headers))
    style_booktabs_table(table)

    # Header
    for j, h in enumerate(headers):
        cell = table.rows[0].cells[j]
        p = cell.paragraphs[0]
        p.paragraph_format.space_before = Pt(2)
        p.paragraph_format.space_after = Pt(2)
        r = p.add_run(h)
        r.bold = True
        r.font.name = 'Georgia'
        r.font.size = Pt(9.0)

    # Body rows
    for i, row_data in enumerate(rows):
        for j, val in enumerate(row_data):
            cell = table.rows[i + 1].cells[j]
            p = cell.paragraphs[0]
            p.paragraph_format.space_before = Pt(2)
            p.paragraph_format.space_after = Pt(2)
            r = p.add_run(val)
            r.font.name = 'Georgia'
            r.font.size = Pt(9.0)

    if col_widths_in:
        for row in table.rows:
            for j, w in enumerate(col_widths_in):
                row.cells[j].width = Inches(w)

    p_sp = doc.add_paragraph()
    p_sp.paragraph_format.space_before = Pt(0)
    p_sp.paragraph_format.space_after = Pt(4)


def continue_page_numbering(sec) -> None:
    """Ensure section continues page numbering from previous section instead of restarting at 1."""
    sectPr = sec._sectPr
    pgNumType = sectPr.find(qn('w:pgNumType'))
    if pgNumType is not None:
        sectPr.remove(pgNumType)


def add_landscape_section(doc: docx.Document):
    """Start a new A4 landscape section with continuous page numbering."""
    sec = doc.add_section(WD_SECTION.NEW_PAGE)
    sec.orientation = WD_ORIENT.LANDSCAPE
    sec.page_width = Cm(29.7)
    sec.page_height = Cm(21.0)
    sec.left_margin = Cm(2.0)
    sec.right_margin = Cm(2.0)
    sec.top_margin = Cm(1.6)
    sec.bottom_margin = Cm(1.6)
    continue_page_numbering(sec)
    return sec


def add_portrait_section(doc: docx.Document):
    """Return to A4 portrait section matching template margins."""
    sec = doc.add_section(WD_SECTION.NEW_PAGE)
    sec.orientation = WD_ORIENT.PORTRAIT
    sec.page_width = Cm(21.0)
    sec.page_height = Cm(29.7)
    sec.left_margin = Cm(2.5)
    sec.right_margin = Cm(2.8)
    sec.top_margin = Cm(2.5)
    sec.bottom_margin = Cm(2.5)
    continue_page_numbering(sec)
    return sec


def rebuild_toc(doc: docx.Document) -> None:
    """Replace stale cached TOC entries inside sdtContent while preserving section breaks."""
    from docx.enum.text import WD_TAB_ALIGNMENT, WD_TAB_LEADER
    body = doc.element.body
    sdts = body.findall(qn('w:sdt'))
    if not sdts:
        return
    sdtContent = sdts[0].find(qn('w:sdtContent'))
    if sdtContent is None:
        return

    for child in list(sdtContent):
        if child.find('.//' + qn('w:sectPr')) is None:
            sdtContent.remove(child)

    entries = [
        ('Table of Contents', None, True),
        ('1   Introduction and Project Objectives', '1', False),
        ('2   Technical Approach and Solution', '2', False),
        ('3   Implementation and Development', '8', False),
        ('4   Testing and Evaluation', '11', False),
        ('5   Discussion and Critical Reflection', '17', False),
        ('6   Future Work and Project Handover', '17', False),
        ('7   Conclusions', '18', False),
        ('Appendix A: Full System and Calibration Diagrams', '19', False),
        ('Appendix B: Team Attribution and Hardware Signal Map', '22', False),
        ('Appendix C: Appendix Overview, Repositories, and Documentation', '25', False),
    ]

    for offset, (label, pg, is_title) in enumerate(entries):
        p_el = OxmlElement('w:p')
        sdtContent.insert(offset, p_el)
        p = docx.text.paragraph.Paragraph(p_el, doc._body)
        if is_title:
            p.paragraph_format.space_before = Pt(6)
            p.paragraph_format.space_after = Pt(12)
            r = p.add_run(label)
            r.bold = True
            r.font.name = 'Arial'
            r.font.size = Pt(16)
        else:
            p.paragraph_format.space_before = Pt(2)
            p.paragraph_format.space_after = Pt(4)
            p.paragraph_format.tab_stops.add_tab_stop(Cm(15.0), WD_TAB_ALIGNMENT.RIGHT, WD_TAB_LEADER.DOTS)
            r1 = p.add_run(label + '\t')
            r1.font.name = 'Georgia'
            r1.font.size = Pt(10.5)
            r2 = p.add_run(pg)
            r2.font.name = 'Georgia'
            r2.font.size = Pt(10.5)


def build_report() -> None:
    doc = docx.Document(str(TEMPLATE_PATH))
    set_update_fields(doc)
    rebuild_toc(doc)

    # Update student names on cover page to full names & remove stray empty bullet if present
    name_map = {
        'Mullainathan': 'Mullainathan Venkatachalapathy Hemamalini',
        'David': 'David Krähmer',
        'Safwan': 'Safwan',
        'Maritza Albán': 'Maritza Elizabeth Albán Escobar',
        'Malcom': 'Malcom Paul',
    }
    for p in doc.paragraphs[:14]:
        txt = p.text.strip()
        if txt in name_map and p.runs:
            p.runs[0].text = name_map[txt]
            for r in p.runs[1:]:
                r.text = ''
    if len(doc.paragraphs) > 11 and doc.paragraphs[11].text.strip() == '' and doc.paragraphs[11].style.name == 'Förstasida':
        p11 = doc.paragraphs[11]._p
        p11.getparent().remove(p11)

    # Locate paragraph 'Introduction and Project Objectives' and clear from there onward
    start_idx = None
    for idx, p in enumerate(doc.paragraphs):
        if 'Introduction and Project Objectives' in p.text:
            start_idx = idx
            break
    if start_idx is None:
        raise RuntimeError('Could not locate Section 1 heading in template.')
    clear_main_body_from_paragraph(doc, start_idx)

    # Slightly widen Section 2 right margin from 35mm to 28mm for cleaner table fit
    sec2 = doc.sections[2]
    sec2.left_margin = Cm(2.5)
    sec2.right_margin = Cm(2.8)
    sec2.top_margin = Cm(2.5)
    sec2.bottom_margin = Cm(2.5)

    # =========================================================================
    # SECTION 1: INTRODUCTION AND PROJECT OBJECTIVES
    # =========================================================================
    add_h1(doc, 'Introduction and Project Objectives')

    add_h2(doc, '1.1 Engineering Problem and Background')
    add_body_p(
        doc,
        'Collaborative industrial robots are increasingly used in shared environments where machines operate close to people. '
        'However, coordinating two multi-axis robotic arms inside a compact, overlapping workspace remains a demanding engineering challenge. '
        'Unlike isolated single-arm pick-and-place stations, handling liquids with two robots introduces tight spatial clearances, synchronized timing requirements, '
        'changing payload weights, and strict safety rules for public demonstrations.'
    )
    add_body_p(
        doc,
        'The FIKA (Collaborative Coffee Robots) project at the ASSAR Industrial Innovation Arena addresses this challenge by transforming a dual-robot benchtop workcell '
        'into an autonomous coffee-serving demonstration station. The workcell combines a UR10e robot dedicated to handling and pouring from a kettle with a UR10 robot '
        'dedicated to picking, holding, and serving a cup. A visitor places an order through a web interface, the system verifies the workspace using an overhead camera '
        'and a custom weighing scale, pours the requested coffee volume without collisions, and notifies the visitor when the drink is ready for pickup.'
    )

    add_h2(doc, '1.2 Purpose and Overall Objectives')
    add_body_p(
        doc,
        'The overall purpose of the project was to design, build, integrate, and test a safe, repeatable, and engaging dual-arm coffee-serving system '
        'that can be demonstrated to visitors at ASSAR and handed over cleanly to future student groups. Specifically, the group targeted four main objectives:'
    )
    add_bullet(doc, 'Coordinate the kettle robot and the cup robot inside a shared workspace with zero physical collisions and smooth, singularity-free motion.', bold_prefix='Coordinated Dual-Arm Execution: ')
    add_bullet(doc, 'Verify cup and kettle readiness with an overhead camera and measure kettle liquid mass on a digital weighing scale to adapt pouring parameters dynamically.', bold_prefix='Sensor-Driven Verification and Weighing: ')
    add_bullet(doc, 'Deliver an intuitive, multilingual web interface accessible on a kiosk tablet or visitor smartphone, complete with live progress tracking and technician fault recovery.', bold_prefix='Accessible Human–Machine Interaction: ')
    add_bullet(doc, 'Validate localization accuracy, pouring mass precision, cycle time, and collision clearances through structured simulation and physical trials.', bold_prefix='Quantitative Engineering Evaluation: ')

    add_h2(doc, '1.3 Project Scope, Limitations, and Main Requirements')
    add_body_p(
        doc,
        'At the start of the semester, eight core requirements (R1 to R8) were established in the Project Plan to guide development and final acceptance testing. '
        'Table 1 summarizes these requirements together with their target acceptance criteria and final achieved scope.'
    )

    add_table(
        doc,
        'Table 1. Project requirements and target scope summary.',
        ['ID', 'Requirement', 'Target Scope and Acceptance Criterion'],
        [
            ['R1', 'Robot operation', 'Coordinated operation of both robots inside the shared benchtop cell.'],
            ['R2', 'HMI and order management', 'Visitor web interface for submitting orders and tracking live preparation steps.'],
            ['R3', 'Vision-based identification', 'Reliable overhead camera localization of cups and kettle (>= 90% detection).'],
            ['R4', 'Safe handling and coordination', 'Collision-free motion, safe speed/force limits, and 20 dry test cycles without collision.'],
            ['R5', 'Complete serving sequence', 'End-to-end cup pickup, coffee pouring, kettle return, and cup delivery.'],
            ['R6', 'System communication', 'Reliable data exchange between interface, sensors, and both robot controllers.'],
            ['R7', 'Optional customization', 'Support for multiple drink quantities; milk and specialty pours evaluated by priority.'],
            ['R8', 'Optional conveyor / scale', 'Conveyor integration or alternative automated measurement/handling enhancement.'],
        ],
        col_widths_in=[0.55, 1.85, 3.60]
    )

    add_body_p(
        doc,
        'To ensure reliable operation for public demonstrations within the available project timeline, the group focused final physical testing on black coffee dispensed '
        'into standard disposable paper cups for two sizes: Small (90 ml) and Medium (120 ml). Stretch concepts from early brainstorming—including milk dispensing, '
        'heavy ceramic mugs with handle-orientation constraints, a physical conveyor feed, and a mid-air theatrical pour—were deferred from the final demonstration. '
        'A Large (180 ml) option was also disabled in the ordering screen after preliminary tests showed inconsistent high-angle pouring.'
    )

    # =========================================================================
    # SECTION 2: TECHNICAL APPROACH AND SOLUTION
    # =========================================================================
    add_h1(doc, 'Technical Approach and Solution')

    add_h2(doc, '2.1 Developed System and Prototype Overview')
    add_body_p(
        doc,
        'The physical FIKA prototype is mounted on an extruded aluminum table at ASSAR, as shown in Figure 1. '
        'A UR10e robot equipped with a parallel two-finger gripper handles the red coffee kettle, while an opposing UR10 robot with an identical gripper '
        'manages the disposable paper cups. An overhead 1080p webcam mounted on an aluminum gantry looks down onto a white 410 by 310 mm staging board '
        'where cups and the kettle rest before and after each cycle. Directly beneath the kettle staging position sits a custom load-cell weighing scale topped '
        'with a 3D-printed centering plate.'
    )
    add_figure(
        doc,
        FIG_GROUP / 'fig01_assar_full_cell.jpg',
        'Figure 1. Complete physical FIKA dual-arm workcell at ASSAR, showing both robots, the overhead camera gantry, kettle on the scale plate, cup staging zone, tablet interface, and status displays.',
        width_in=5.0
    )
    add_body_p(
        doc,
        'Before committing to physical waypoints, the entire table, robot bases, grippers, and camera gantry were modeled in computer-aided design software (Figure 2). '
        'This digital layout allowed the team to verify robot reachability, check mounting clearances, and export geometric models for collision-aware motion simulation.'
    )
    add_figure(
        doc,
        FIG_GROUP / 'fig02_solidworks_top_cad.png',
        'Figure 2. Top-down computer-aided design layout of the dual-arm aluminum table, robot mounting bases, and overhead camera frame.',
        width_in=4.4
    )

    add_h2(doc, '2.2 Dual Control Approaches')
    add_body_p(
        doc,
        'To reduce integration risk and evaluate two distinct engineering paradigms, the group developed and tested two complementary control architectures:'
    )
    add_body_p(
        doc,
        'In the first approach, each robot executes its own program directly on its Universal Robots teach pendant. A lightweight Python script on the workstation '
        'reads the kettle weight, computes the required pour angle from an empirical lookup table, and sends the start trigger and target angle to the kettle robot '
        'via Real-Time Data Exchange (RTDE). Coordination between the kettle robot and the cup robot is handled through seven hard-wired 24 V digital input/output signals '
        '(Figure 3). This design provided a fast, deterministic baseline independent of external middleware.',
        bold_prefix='Approach 1 – Robot-Side Control with Digital Handshaking: '
    )
    add_figure(
        doc,
        DIAG_SUB / 'sub04_approach1_arch.png',
        'Figure 3. Architecture of Approach 1, linking the scale/order script to the kettle robot and coordinating both robots via hard-wired digital signals.',
        width_in=5.0
    )
    add_body_p(
        doc,
        'In the second approach, both robots are placed in external control mode and orchestrated by a central supervisory controller built on ROS 2 and a live physics-based '
        'digital twin. As illustrated in Figure 4, the supervisory controller fuses live inputs from the web ordering interface, the overhead vision system, and the USB weighing scale. '
        'It checks every planned trajectory against exact 3D cell geometry to guarantee at least 20 mm clearance, computes synchronized dual-arm motions to reduce cycle time, '
        'and verifies grasp and placement completion before advancing to the next stage.',
        bold_prefix='Approach 2 – Central Supervisory Control with Sensor Fusion: '
    )
    add_figure(
        doc,
        DIAG_SUB / 'sub05_approach2_arch.png',
        'Figure 4. Architecture of Approach 2, where a central supervisory controller combines web orders, overhead vision, and scale telemetry to command both robots.',
        width_in=4.8
    )

    add_h2(doc, '2.3 Subsystem Architectures and Mechanical Design')

    add_h3(doc, '2.3.1 Overhead Vision and Localization')
    add_body_p(
        doc,
        'The vision subsystem (Figure 5) captures high-definition top-down frames from the overhead webcam and applies a four-point perspective transformation '
        'to remove camera tilt and map pixel coordinates onto a flat 410 by 310 mm metric workspace (Figure 6). A custom pose-estimation neural network trained on 686 annotated '
        'workcell images detects circular cups and kettle keypoints (body center, spout tip, and handle). Before motion starts, the supervisor checks that the kettle, '
        'requested cup, and serving zone are within position and orientation tolerances.'
    )
    add_figure(
        doc,
        DIAG_SUB / 'sub01_vision_arch.png',
        'Figure 5. Vision subsystem pipeline from overhead image capture to supervisory tolerance verification.',
        width_in=5.2
    )
    add_figure(
        doc,
        FIG_GROUP / 'fig09_homography_calibration.png',
        'Figure 6. Four-point perspective calibration on the overhead camera view (left) and the resulting rectified metric workspace image (right).',
        width_in=4.8
    )
    add_table(
        doc,
        'Table 2. Vision training, validation, and test dataset breakdown.',
        ['Dataset Split', 'Images', 'Purpose'],
        [
            ['Training', '580', 'Model training with augmented views of cups and kettle.'],
            ['Validation', '65', 'Checkpoint selection during training.'],
            ['Test', '41', 'Held-out evaluation across circular cup, handled cup, and kettle classes.'],
            ['Total', '686', 'Complete CVAT-annotated overhead workspace dataset.'],
        ],
        col_widths_in=[1.2, 0.8, 4.0]
    )

    add_h3(doc, '2.3.2 Weighing Scale, Mechanical Centering Plate, and Pouring Control')
    add_body_p(
        doc,
        'As shown in Figure 7, a strain-gauge load cell connected to a 24-bit amplifier and microcontroller streams averaged mass readings five times per second over USB serial. '
        'Because placing the kettle directly on a bare load cell caused repeatability errors, a 140 mm diameter centering plate with three 3 mm tall guiding wedges spaced 120 degrees apart '
        'was designed and 3D-printed in PLA (40.3 g material, 54 minutes print time, Figure 8). When an order arrives, the supervisor subtracts the empty kettle weight to find the remaining '
        'coffee mass, interpolates the tilt angle from a 36-experiment lookup table, and adjusts the hold duration dynamically. Crucially, the pouring rotation pivots around a virtual '
        'tool point located at the kettle spout rather than the robot wrist flange, keeping the liquid stream aimed squarely into the cup.',
        bold_prefix=''
    )
    add_figure(
        doc,
        DIAG_SUB / 'sub02_scale_pouring_arch.png',
        'Figure 7. Weighing scale and adaptive pouring control pipeline.',
        width_in=5.2
    )
    add_figure(
        doc,
        FIG_GROUP / 'fig06_scale_plate_cad_print.png',
        'Figure 8. 3D-printed 140 mm centering plate with three 3 mm guiding wedges mounted on the load cell.',
        width_in=4.8
    )

    add_h3(doc, '2.3.3 Human–Machine Interface (HMI)')
    add_body_p(
        doc,
        'The visitor interface (Figure 9) is a responsive web application built with Nuxt 4 that runs both on a table-side tablet and on visitors’ own mobile phones via QR code. '
        'It supports five languages (English, Swedish, Tamil, Arabic, and Spanish), displays live step-by-step preparation progress, requires an explicit customer pickup confirmation '
        'before starting the next order, and includes a PIN-protected technician screen for scale taring, calibration, and fault recovery (Figure 10).'
    )
    add_figure(
        doc,
        DIAG_SUB / 'sub03_hmi_arch.png',
        'Figure 9. Customer and technician web interface architecture connected over a live WebSocket link.',
        width_in=5.0
    )
    add_figure(
        doc,
        FIG_GROUP / 'fig08_hmi_screens_flow.png',
        'Figure 10. Visitor web interface screens showing order customization (left), live preparation progress (center), and pickup confirmation (right).',
        width_in=4.9
    )

    add_h2(doc, '2.4 Design Decisions and Changes from the Original Project Plan')
    add_body_p(
        doc,
        'Several architectural choices evolved from the initial Project Plan based on hands-on laboratory findings. Table 3 summarizes the major changes and their engineering rationale.'
    )
    add_table(
        doc,
        'Table 3. Key changes from the original Project Plan and engineering justifications.',
        ['Area', 'Original Project Plan', 'Final Implemented Solution', 'Justification'],
        [
            ['Control architecture', 'Robot-side programs only (ROS 2 out of scope)', 'Dual paths: Robot-side RTDE + ROS 2 supervisory control', 'Approach 1 secured a reliable baseline; Approach 2 enabled 20 mm collision checking and live sensor fusion.'],
            ['Vision algorithm', 'Basic color/edge detection or bounding boxes', 'Pose-estimation model with keypoints', 'Keypoint output directly provides kettle spout orientation under varying hall lighting.'],
            ['Scale interface', '0–10 V analog input wired to robot controller', 'Microcontroller + 24-bit ADC over USB serial', 'Eliminated analog noise and enabled software taring, calibration, and direct logging.'],
            ['Web framework', 'Plain HTML/JavaScript + Python REST API', 'Nuxt 4 web app + real-time WebSocket', 'Delivered reactive multi-language screens, QR ordering, and instant state updates.'],
            ['Drink menu', 'Black coffee, milk, 3 sizes, theatrical pour', 'Black coffee in 90 ml & 120 ml paper cups', 'Prioritized repeatable dosing accuracy and collision safety for public demonstrations.'],
        ],
        col_widths_in=[1.15, 1.45, 1.60, 1.80]
    )

    # =========================================================================
    # SECTION 3: IMPLEMENTATION AND DEVELOPMENT
    # =========================================================================
    add_h1(doc, 'Implementation and Development')

    add_h2(doc, '3.1 Development Activities Across Work Packages')
    add_body_p(
        doc,
        'Development was organized across five work packages covering robot programming, computer vision, supervisory software and electronics, mechanical setup, and full-cell integration. '
        'Both robots were first calibrated to a single shared four-point origin on the white staging board so that vision coordinates and robot motions referenced the exact same physical frame.'
    )
    add_body_p(
        doc,
        'For Approach 1, native robot routines were written and tested in the URSim offline simulator before deployment onto the physical teach pendants (Figure 11). '
        'For Approach 2, a synchronized 3D digital twin paired real-time joint telemetry with the web interface (Figure 12), allowing every trajectory and safety check to be validated virtually '
        'before running on hardware. Meanwhile, the custom weighing electronics were wired beneath the centering plate, and cable ties were added to keep the kettle lid shut during steep tilts '
        'and to reinforce gripper finger pads (Figure 13).'
    )
    add_figure(
        doc,
        FIG_GROUP / 'fig05_rtde_pendant_setup.png',
        'Figure 11. Approach 1 development environment combining offline robot simulation, Python control scripting, and the physical teach pendant.',
        width_in=4.8
    )
    add_figure(
        doc,
        FIG_GROUP / 'fig03_rviz_hmi_digital_twin.png',
        'Figure 12. Approach 2 live 3D digital twin synchronized with the customer order-tracking screen.',
        width_in=4.7
    )
    add_figure(
        doc,
        FIG_GROUP / 'fig07_scale_kettle_assembly.jpeg',
        'Figure 13. Physical assembly of the load-cell amplifier (left), microcontroller wiring on the board (center), and cable-tie kettle lid retention on the centering plate (right).',
        width_in=4.8
    )

    add_h2(doc, '3.2 Key Technical Challenges and Solutions')

    add_h3(doc, '3.2.1 Collision Clearances and Wrist Singularities')
    add_body_p(
        doc,
        'Early path testing revealed wrist-singularity warnings on the kettle robot and overly permissive self-collision exemptions in the initial simulation model—18 link pairs were '
        'unchecked. By removing those 18 exemptions in the physics-based collision checker and enforcing a strict 20 mm minimum safety margin against the table, gantry, and opposing arm, '
        'all dual-arm crossover motions were verified collision-free before physical execution.'
    )

    add_h3(doc, '3.2.2 Premature Motion and Gripper Confirmation')
    add_body_p(
        doc,
        'During early integration, robots occasionally began moving before gripper closure completed or reacted to stale digital signals left over from an aborted run. '
        'In Approach 1, explicit startup signal resets were added to clear latched outputs. In Approach 2, closed-loop execution and grasp verification checks required joint positions '
        'and gripper contact status to settle within tight tolerances before the state machine could advance.'
    )

    add_h3(doc, '3.2.3 Spout Drift, Pouring Calibration, and Trajectory Speedup')
    add_body_p(
        doc,
        'Pivoting the kettle around the robot wrist flange caused the spout tip to shift laterally by 37.6 mm during pouring, risking cup misses. Redefining the active tool point '
        'at the physical spout tip reduced modeled spout drift to under 1 mm. To handle varying liquid levels, the team modeled pouring as a trapezoidal flow-rate profile (Figure 14): '
        'tilting smoothly to a fill-dependent angle, holding for a dynamically scaled duration, and tilting back. In addition, overlapping safe non-conflicting robot movements in the '
        'supervisory planner reduced simulated cycle time from 87.58 s down to 55.38 s while keeping clearances above 23.8 mm.'
    )
    add_figure(
        doc,
        FIG_GROUP / 'fig11_pouring_trapezoid_model.png',
        'Figure 14. Trapezoidal flow-rate model illustrating the tilt-in, steady-angle hold, and tilt-back phases.',
        width_in=4.7
    )

    add_h3(doc, '3.2.4 Post-Serve Camera Occlusion and Controller Contention')
    add_body_p(
        doc,
        'After the cup robot placed a filled cup at the serving spot, its forearm blocked the overhead camera’s view of the cup, triggering false missing-cup faults. '
        'Inserting a short intermediate retreat waypoint cleared the camera line-of-sight prior to post-serve verification. Finally, to prevent multiple workstation scripts from '
        'sending conflicting commands to the robot controllers, a file-based ownership lock was introduced so only one control process can command the hardware at a time.'
    )

    # =========================================================================
    # SECTION 4: TESTING AND EVALUATION (Preserving & Integrating Team's Results)
    # =========================================================================
    add_h1(doc, 'Testing and Evaluation')
    add_body_p(
        doc,
        'The system was evaluated in stages: independent validation of the vision and weighing subsystems, simulation-based trajectory profiling, '
        'physical testing of Approach 1 (robot-side control with scale feedback), and physical evaluation of Approach 2 (fully integrated supervisory control). '
        'Testing focused on localization accuracy, pouring mass precision, cycle time, collision clearance, and fault-handling reliability.'
    )

    add_h2(doc, '4.1 Vision Subsystem Validation')
    add_body_p(
        doc,
        'Workspace perspective calibration was evaluated using 48 manually selected reference points spaced 50 mm apart across a physical grid (Figure 15). '
        'Their calculated coordinates were compared against known physical positions, and Table 4 summarizes the resulting errors. Mean absolute errors remained below 1.3 mm on both axes.'
    )
    add_figure(
        doc,
        FIG_GROUP / 'fig13_yolo_48pt_grid.png',
        'Figure 15. 48-point rectified workspace grid used to quantify overhead camera calibration accuracy.',
        width_in=4.5
    )
    add_table(
        doc,
        'Table 4. Workspace calibration accuracy across 48 grid points.',
        ['Metric (mm)', 'X-axis', 'Y-axis'],
        [
            ['Mean signed error', '+0.21', '+1.23'],
            ['Standard deviation', '0.62', '0.63'],
            ['Mean absolute error', '0.46', '1.23'],
            ['Maximum absolute error', '2.00', '2.50'],
        ],
        col_widths_in=[2.4, 1.2, 1.2]
    )
    add_body_p(
        doc,
        'The pose-estimation vision model was then tested across multiple cup and kettle positions and orientations, as well as under changing hall lighting conditions (Figure 16, Table 5). '
        'Circular cup localization remained accurate well within the 25 mm tolerance gate, whereas kettle estimates showed higher variability under strong shadows and occasional '
        'spout misdetections.'
    )
    add_figure(
        doc,
        FIG_GROUP / 'fig10_yolo_pose_verification.jpeg',
        'Figure 16. Live pose-estimation verification displaying cup position tolerance (yellow circle) and kettle center and orientation vector (magenta).',
        width_in=4.0
    )
    add_table(
        doc,
        'Table 5. Pose-estimation localization and orientation evaluation.',
        ['Object', 'Test condition / metric', 'Mean error', 'Standard deviation'],
        [
            ['Circular cup', 'Three positions – X (mm)', '1.37', '1.71'],
            ['', 'Three positions – Y (mm)', '1.61', '2.39'],
            ['', 'Lighting – X (mm)', '0.02', '1.24'],
            ['', 'Lighting – Y (mm)', '1.07', '1.80'],
            ['Kettle', 'Five positions and rotations – X (mm)', '-2.18', '5.84'],
            ['', 'Five positions and rotations – Y (mm)', '-2.76', '4.76'],
            ['', 'Orientation (°)', '-0.21', '4.12'],
            ['', 'Lighting – X (mm)', '-9.67', '2.12'],
            ['', 'Lighting – Y (mm)', '4.12', '1.23'],
            ['', 'Lighting – orientation (°)', '-1.85', '8.58'],
        ],
        col_widths_in=[1.1, 2.7, 1.0, 1.2]
    )

    add_h2(doc, '4.2 Weighing Scale Bench Verification')
    add_body_p(
        doc,
        'The custom microcontroller weighing scale was verified against a commercial digital kitchen scale using three reference objects: an empty ceramic mug, '
        'the coffee kettle, and a 1 L water bottle (Figure 17). As listed in Table 6, static errors remained within 0.6% across the full operating range, '
        'and mid-session live checks during integrated trials showed only a 0.7 g baseline drift.'
    )
    add_figure(
        doc,
        FIG_GROUP / 'fig12_scale_verification_test.jpeg',
        'Figure 17. Bench verification comparing the reference digital scale (left: 273 g mug, 617 g kettle) against the custom scale diagnostic readout (right: 274.0 g and 620.6 g).',
        width_in=4.5
    )
    add_table(
        doc,
        'Table 6. Custom weighing scale verification against a commercial reference scale.',
        ['Test Object', 'Reference Scale (g)', 'Custom Scale (g)', 'Relative Difference'],
        [
            ['Ceramic mug', '273.0', '274.0', '+0.4%'],
            ['Coffee kettle', '617.0', '620.6', '+0.6%'],
            ['1 L water bottle', '~1000.0', '996.8', '-0.3%'],
        ],
        col_widths_in=[1.6, 1.4, 1.4, 1.4]
    )

    add_h2(doc, '4.3 Simulation-Based Trajectory Optimization')
    add_body_p(
        doc,
        'Five trajectory strategies were benchmarked in the physics-based digital twin prior to physical deployment (Table 7). Moving from sequential baseline execution to coordinated '
        'overlapping motions reduced simulated cycle time from 87.58 s to 55.38 s (a 36.8% improvement, Figure 18) while preserving smooth 3D paths (Figure 19) and a minimum '
        'modeled clearance of at least 23.8 mm.'
    )
    add_table(
        doc,
        'Table 7. Simulated trajectory profiles and modeled minimum clearances.',
        ['Profile', 'Cycle (s)', 'Stops', 'Min. Clearance (mm)', 'Path Length (m)'],
        [
            ['Baseline', '87.58', '25', '23.8', '9.200'],
            ['Conservative', '78.53', '19', '23.8', '8.449'],
            ['Balanced', '67.79', '19', '23.9', '8.168'],
            ['Fastest', '58.37', '19', '23.9', '8.168'],
            ['Coordinated', '55.38', '19', '23.9', '8.168'],
        ],
        col_widths_in=[1.4, 1.0, 0.8, 1.5, 1.3]
    )
    add_figure(
        doc,
        FIG_MAIN / 'cycle_time_and_iterations.png',
        'Figure 18. Simulated cycle-time reduction across five trajectory optimization iterations.',
        width_in=4.5
    )
    add_figure(
        doc,
        FIG_MAIN / 'cartesian_paths_3d_baseline_vs_fastest.png',
        'Figure 19. 3D Cartesian tool-path comparison between baseline sequential motion and the fastest coordinated profile.',
        width_in=4.3
    )

    add_h2(doc, '4.4 Approach 1 – Robot-Side Control Physical Evaluation')
    add_body_p(
        doc,
        'Ten consecutive physical trials were conducted with Approach 1 on December 7 using a 90 ml target dose at 85% and 100% teach-pendant speed settings (Table 8). '
        'All 10 cycles completed without collision, averaging 104.10 s at 85% speed and 90.94 s at 100% speed. However, because Approach 1 used a fixed 10 s hold time, '
        'mean dispensed mass exceeded the 90 ml target with wide trial-to-trial variation (mean absolute error 28.9 g), motivating dynamic hold scaling in Approach 2.'
    )
    add_table(
        doc,
        'Table 8. Approach 1 physical pouring performance (90 ml target).',
        ['Pendant speed', 'Trials', 'Target (ml)', 'Mean dispensed (g)', 'Standard deviation (g)', 'Mean cycle time (s)'],
        [
            ['85%', '5', '90', '113.90', '41.23', '104.10'],
            ['100%', '5', '90', '107.22', '35.87', '90.94'],
        ],
        col_widths_in=[1.0, 0.6, 0.8, 1.2, 1.2, 1.2]
    )

    add_h2(doc, '4.5 Approach 2 – Fully Integrated System Physical Evaluation')
    add_body_p(
        doc,
        'On December 11, 34 physical trials were recorded using the fully integrated supervisory system across 90 ml and 120 ml orders (Table 9). '
        'Thirty-two trials completed successfully (94.1% completion rate); the two halted runs correctly caught a missing cup and a temporary camera communication timeout, '
        'demonstrating effective fault gating. Across physical runs, modeled minimum clearance remained 25.7 mm.'
    )
    add_table(
        doc,
        'Table 9. Integrated system (Approach 2) execution summary.',
        ['Metric', 'Result'],
        [
            ['Total recorded trials', '34'],
            ['Completed trials', '32'],
            ['Fault-halted trials (missing cup / camera timeout)', '2'],
            ['Completion rate', '94.1%'],
        ],
        col_widths_in=[3.5, 2.0]
    )
    add_body_p(
        doc,
        'As shown in Table 10, dynamic hold-time scaling brought mean dispensed masses (estimated from kettle weight loss) closely in line with both the 90 ml and 120 ml targets, '
        'cutting mean absolute error to 13.5 g (90 ml) and 17.3 g (120 ml), while 100% pendant speed shortened cycle times to approximately 87–88 s.'
    )
    add_table(
        doc,
        'Table 10. Integrated system (Approach 2) pouring performance by dose and speed.',
        ['Target (ml)', 'Pendant speed', 'Trials recorded', 'Mean dispensed (g)', 'Standard deviation (g)', 'Mean cycle time (s)'],
        [
            ['90', '85%', '3', '91.07', '19.15', '93.49'],
            ['120', '85%', '14', '120.83', '24.02', '95.28'],
            ['90', '100%', '11', '91.98', '16.60', '87.89'],
            ['120', '100%', '6', '125.32', '13.90', '87.11'],
        ],
        col_widths_in=[0.85, 0.95, 0.95, 1.15, 1.10, 1.00]
    )
    add_body_p(
        doc,
        'The served cup was also weighed independently after each cycle (Table 11). Cup-collected masses were consistently 9 to 14 g lower than kettle weight-loss estimates, '
        'reflecting residual droplets on the spout, minor splashing, and a 9 g empty-kettle tare discrepancy (620 g vs. 629 g) between software configurations.'
    )
    add_table(
        doc,
        'Table 11. Independent cup liquid mass verification and kettle-to-cup comparison.',
        ['Target (ml)', 'Pendant speed', 'Mean cup liquid mass (g)', 'Standard deviation (g)', 'Mean cup-to-kettle diff. (g)'],
        [
            ['90', '85%', '77.33', '19.31', '-13.73'],
            ['120', '85%', '111.60', '26.97', '-9.15'],
            ['90', '100%', '79.12', '16.83', '-12.86'],
            ['120', '100%', '112.57', '13.95', '-12.75'],
        ],
        col_widths_in=[0.85, 0.95, 1.45, 1.35, 1.40]
    )

    add_h2(doc, '4.6 Comparison and Evaluation Against Project Requirements')
    add_body_p(
        doc,
        'Table 12 contrasts the two control approaches, and Table 13 evaluates the final integrated system against requirements R1–R8. '
        'All mandatory requirements were fulfilled, while the optional conveyor (R8) was replaced by the custom weighing scale and optional milk/mug customization (R7) was deferred.'
    )
    add_table(
        doc,
        'Table 12. Comparison of Approach 1 and Approach 2.',
        ['Feature', 'Approach 1 (Robot-Side)', 'Approach 2 (Supervisory Control)'],
        [
            ['Robot control', 'Local teach-pendant programs', 'Central supervisory controller'],
            ['Weight-scale feedback', 'Yes (fixed 10 s hold)', 'Yes (dynamic hold scaling)'],
            ['Vision integration', 'No', 'Yes (pre-motion, pre-pour, post-serve)'],
            ['Collision checking', 'Manual waypoint verification', 'Live 20 mm physics-based checking'],
            ['Fault handling', 'Initial digital-signal checks', 'Full verification and operator recovery'],
        ],
        col_widths_in=[1.5, 2.1, 2.4]
    )
    add_table(
        doc,
        'Table 13. Evaluation against original Project Plan requirements (R1–R8).',
        ['ID', 'Requirement', 'Evaluation and Evidence'],
        [
            ['R1', 'Robot operation', 'Fulfilled. Both robots operated reliably across 42 combined physical cycles (10 + 32).'],
            ['R2', 'HMI and order management', 'Fulfilled. All physical orders were submitted and tracked via the web interface.'],
            ['R3', 'Vision-based identification', 'Fulfilled. 31 of 32 identifications succeeded (96.9%) with < 1.3 mm calibration MAE.'],
            ['R4', 'Safe handling and coordination', 'Fulfilled. Zero physical collisions; 25.7 mm modeled minimum physical clearance.'],
            ['R5', 'Complete serving sequence', 'Fulfilled. Completed trials delivered coffee reliably to the serving zone.'],
            ['R6', 'System communication', 'Fulfilled. One recoverable camera timeout occurred across 34 trials.'],
            ['R7', 'Optional customization', 'Partially fulfilled. 90 ml & 120 ml implemented; 180 ml, milk, and mugs deferred.'],
            ['R8', 'Optional conveyor / scale', 'Adapted. Conveyor omitted; custom digital weighing scale integrated instead.'],
        ],
        col_widths_in=[0.5, 1.7, 3.8]
    )

    # =========================================================================
    # SECTION 5: DISCUSSION AND CRITICAL REFLECTION
    # =========================================================================
    add_h1(doc, 'Discussion and Critical Reflection')

    add_h2(doc, '5.1 Achievement of Objectives and Engineering Trade-Offs')
    add_body_p(
        doc,
        'The group achieved a working, publicly demonstrated dual-arm robotic coffee station at ASSAR that satisfies all core functional and safety requirements. '
        'Developing both Approach 1 and Approach 2 proved to be a decisive risk-management strategy: Approach 1 gave the team an early, reliable physical baseline, '
        'while Approach 2 unlocked vision-gated autonomy, collision-checked trajectory optimization, and real-time web telemetry.'
    )

    add_h2(doc, '5.2 What Worked Well vs. Limitations')
    add_body_p(
        doc,
        'Dividing ownership across clear work packages, calibrating both robots to a shared physical origin, pivoting the kettle around its spout tip, '
        'and adding the 3D-printed centering plate all yielded immediate gains in repeatability. Conversely, relying on open-loop timed holds—even with scale-based '
        'angle interpolation—still left 13.5 to 17.3 g average pouring variation due to liquid slosh and spout surface tension. In addition, overhead camera orientation '
        'precision degraded under harsh ASSAR hall spotlights, and physical robot electrical energy consumption was not logged by the energy monitor during hardware runs.'
    )

    add_h2(doc, '5.3 Safety, Reliability, Sustainability, and Ethics')
    add_body_p(
        doc,
        'Operational safety rests on collaborative 100 N protective force limits, accessible emergency stops, 20 mm modeled collision margins, speed scaling, '
        'and physical kettle-lid retention. Key remaining reliability risks include the lack of live closed-loop weight cutoff during pouring (the kettle is lifted off '
        'the scale to pour) and sensitivity to dynamic USB port assignments for the scale. From a sustainability and ethics perspective, letting visitors scan a QR code '
        'to order on their own smartphones eliminated paper tickets and stored zero personal user data, while compact 3D-printed PLA tooling minimized prototyping waste.'
    )

    # =========================================================================
    # SECTION 6: FUTURE WORK AND PROJECT HANDOVER
    # =========================================================================
    add_h1(doc, 'Future Work and Project Handover')

    add_h2(doc, '6.1 Current System Status')
    add_body_p(
        doc,
        'Table 14 summarizes what is fully implemented and verified versus what remains partially complete or deferred for next year’s student cohort.'
    )
    add_table(
        doc,
        'Table 14. Handover status of FIKA subsystems and features.',
        ['Status Category', 'Subsystems and Features'],
        [
            ['Implemented and Tested', 'Dual-arm 90 ml & 120 ml black coffee service (Approaches 1 & 2), overhead vision gates, digital weighing scale, multilingual web HMI, 3D-printed centering plate.'],
            ['Partially Completed', '180 ml large-cup pouring (disabled after over-pour outliers); hardware energy telemetry logging.'],
            ['Deferred / Future Scope', 'Milk dispensing, ceramic mugs, mid-air theatrical pour, automated cup dispenser/conveyor.'],
        ],
        col_widths_in=[1.8, 4.2]
    )

    add_h2(doc, '6.2 Known Issues and Prioritized Next Steps')
    add_bullet(doc, 'Standardize the empty kettle tare mass (currently 620 g in HMI/scale settings vs. 629 g in pouring math) into one shared configuration parameter.', bold_prefix='Unify Kettle Tare Constant: ')
    add_bullet(doc, 'Install a second load cell directly beneath the cup pouring zone so pouring stops automatically when target cup weight is reached, eliminating open-loop hold error and enabling safe 180 ml pours.', bold_prefix='Closed-Loop Cup-Side Weighing (Priority 1): ')
    add_bullet(doc, 'Add diffused overhead LED lighting and persistent USB device rules for the scale and camera to eliminate ASSAR hall shadow sensitivity and port-number swaps.', bold_prefix='Lighting & Hardware Robustness (Priority 2): ')
    add_bullet(doc, 'Enable live robot joint-current reading in the energy monitor and add a mechanical cup dispenser before re-introducing milk or ceramic mugs.', bold_prefix='Energy Logging & Drink Expansion (Priority 3): ')

    # =========================================================================
    # SECTION 7: CONCLUSIONS
    # =========================================================================
    add_h1(doc, 'Conclusions')
    add_body_p(
        doc,
        'The FIKA project successfully demonstrated an autonomous dual-arm collaborative coffee-serving system at ASSAR Industrial Innovation Arena. '
        'By combining a deterministic robot-side baseline with a sensor-driven supervisory architecture, the team achieved collision-free operation across 42 physical runs, '
        '96.9% vision identification reliability, under 0.6% static weighing error, and a 36.8% simulated cycle-time reduction. The documented codebase, hardware mounts, '
        'and handover roadmap provide a solid, reproducible starting point for the next student team.'
    )

    # =========================================================================
    # APPENDICES (Landscape for wide diagrams, Portrait for tall diagrams & tables)
    # =========================================================================
    add_landscape_section(doc)
    add_h1(doc, 'Appendix A: Full System and Calibration Diagrams', unnumbered=True)
    add_figure(
        doc,
        DIAG_MAIN / '01_system_architecture.png',
        'Figure A1. End-to-end FIKA supervisory software, sensor, and robot communication architecture (landscape view).',
        height_in=5.1
    )

    add_portrait_section(doc)
    add_figure(
        doc,
        DIAG_MAIN / '03_state_machine_and_faults.png',
        'Figure A2. Supervisory state machine, sensor verification gates, and operator fault recovery paths.',
        width_in=5.5
    )

    add_landscape_section(doc)
    add_figure(
        doc,
        DIAG_MAIN / '04_kettle_pouring_calibration.png',
        'Figure A3. Kettle pre-weighing, lookup-table interpolation, and spout-centered pouring calibration flow (landscape view).',
        width_in=9.8
    )

    add_portrait_section(doc)
    add_figure(
        doc,
        FIG_GROUP / 'fig04_rtde_sequence_diagram.png',
        'Figure A4. Approach 1 robot-side communication and digital signal handshaking sequence.',
        width_in=4.8
    )

    # =========================================================================
    # APPENDIX B: WORK PACKAGE ATTRIBUTION & DIGITAL I/O MAP
    # =========================================================================
    add_h1(doc, 'Appendix B: Team Attribution and Hardware Signal Map', unnumbered=True)
    add_table(
        doc,
        'Table B1. Work package leadership and primary technical deliverables.',
        ['Work Package', 'Team Member(s)', 'Primary Deliverables'],
        [
            ['WP1: Robot Programming & Coordination', 'David (Lead, Kettle Robot & Coordinator), Safwan (Cup Robot & I/O)', 'Teach-pendant programs, RTDE runner, shared workpiece frame, digital signal handshake.'],
            ['WP2: Vision & Perception', 'Maritza (Lead)', '4-point calibration, 686-image annotated dataset, pose-estimation model, vision bridge.'],
            ['WP3: Supervisory Control, Scale & HMI', 'Mullainathan (Lead, Supervisory & Digital Twin), Malcom (HMI & Scale)', 'ROS 2 & physics-based planner, spout-centered pouring, Nuxt 4 web app, scale firmware.'],
            ['WP4: Mechanical Setup', 'Safwan (Lead), Malcom, David', '3D-printed 140 mm centering plate, load-cell mount, lid & cable retention.'],
            ['WP5: Integration & Evaluation', 'All Five Members', 'Simulation trials, ASSAR public demo, Dec 7 RTDE tests, Dec 11 integrated evaluation.'],
        ],
        col_widths_in=[1.6, 1.8, 2.6]
    )
    add_table(
        doc,
        'Table B2. Approach 1 hard-wired 24 V Digital I/O handshaking map.',
        ['Signal Direction', 'Pin Mapping', 'Function'],
        [
            ['Kettle Robot -> Cup Robot', 'DO[3] -> DI[3]', 'Start cup pickup sequence'],
            ['Kettle Robot -> Cup Robot', 'DO[0] -> DI[0]', 'Kettle positioned at pour pose'],
            ['Kettle Robot -> Cup Robot', 'DO[1] -> DI[1]', 'Pouring complete'],
            ['Kettle Robot -> Cup Robot', 'DO[2] -> DI[2]', 'Kettle returned to staging plate'],
            ['Cup Robot -> Kettle Robot', 'DO[5] -> DI[1]', 'Cup robot at safe clearance position'],
            ['Cup Robot -> Kettle Robot', 'DO[4] -> DI[0]', 'Cup positioned under kettle spout'],
        ],
        col_widths_in=[1.8, 1.4, 2.8]
    )
    add_table(
        doc,
        'Table B3. 3D-printed kettle centering plate dimensions and fabrication settings.',
        ['Parameter', 'Original Plate', '3D-Printed Replacement Plate'],
        [
            ['Diameter & thickness', '98 mm × 2.0 mm', '140 mm × 2.2 mm (5.2 mm at wedges)'],
            ['Load-cell mounting', 'Existing fixture', 'Ø5 mm hole 20 mm from center + Ø2 mm center hole'],
            ['Centering features', 'None', '3 wedges at 0°, 120°, 240° (3.0 mm rise, 3.16 mm flat top, R70–R75)'],
            ['Print settings', 'Not applicable', 'PLA, 0.4 mm nozzle, 0.2 mm layer height, 50% grid infill, 3 walls, tree supports'],
            ['Material & print time', 'Not applicable', '40.3 g PLA, 54 minutes (Bambu Lab H2S)'],
        ],
        col_widths_in=[1.4, 1.5, 3.1]
    )
    add_table(
        doc,
        'Table B4. Approach 1 physical 10-run sweep log (7 December, 90 ml target).',
        ['Time', 'Speed', 'Net Fill (g)', 'Tilt (°)', 'Kettle Loss (g)', 'Cycle (s)'],
        [
            ['17:05:39', '85%', '998.8', '−53.47', '179.2', '96.85'],
            ['17:11:15', '85%', '820.1', '−62.12', '124.0', '101.16'],
            ['17:14:29', '85%', '696.0', '−69.13', '75.2', '104.81'],
            ['17:17:21', '85%', '620.8', '−73.86', '107.0', '107.20'],
            ['17:20:38', '85%', '513.9', '−80.29', '84.1', '110.47'],
            ['17:28:19', '100%', '977.2', '−54.88', '165.8', '85.23'],
            ['17:31:04', '100%', '811.5', '−62.67', '108.6', '88.72'],
            ['17:33:07', '100%', '702.8', '−68.70', '70.6', '91.32'],
            ['17:35:26', '100%', '632.3', '−73.16', '102.6', '93.44'],
            ['17:37:35', '100%', '529.1', '−79.37', '88.5', '95.97'],
        ],
        col_widths_in=[0.9, 0.7, 1.0, 0.9, 1.2, 0.9]
    )

    # =========================================================================
    # APPENDIX C: APPENDIX OVERVIEW, GITHUB REPOSITORIES & DOCUMENTATION (LAST PAGE)
    # =========================================================================
    doc.add_page_break()
    add_h1(doc, 'Appendix C: Appendix Overview, Repositories, and Documentation', unnumbered=True)
    add_body_p(
        doc,
        'This final overview indexes all codebases, CAD models, datasheets, test tables, and diagrams supporting the FIKA project for handover and verification.'
    )

    add_table(
        doc,
        'Table C1. Repository and deliverable index by team member.',
        ['Member', 'Deliverables & Scope', 'Repository / Status'],
        [
            ['Mullainathan', 'Supervisory control, physics-based digital twin, CAD/URDF digital twin files, pouring & trajectory optimization', 'Public GitHub: https://github.com/mullainathan29/FIKA_Project'],
            ['David', 'RTDE robot-side solution code, PolyScope sequence, and operational README', 'To be uploaded to the new team Git repository (also mirrored in Collaborative-robotic-coffee-serving-system)'],
            ['Safwan', '3D-printed scale centering plate CAD model (.stl/.step) and sliced print file', 'To be uploaded to the new team Git repository'],
            ['Malcom', 'Weighing scale firmware and Nuxt 4 HMI code (integrated in supervisory repo)', 'HMI reference: https://github.com/Malkithefreshdon/fika-robot-hmi (and to be uploaded to the new Git)'],
            ['Maritza', 'Overhead camera calibration, dataset tools, and YOLO pose vision code', 'Included inside Mullainathan’s public GitHub repository (FIKA_Project)'],
        ],
        col_widths_in=[1.1, 2.4, 2.5]
    )

    add_table(
        doc,
        'Table C2. Additional technical documentation, datasheets, and report artifacts.',
        ['Category', 'Contents & Location'],
        [
            ['Equipment Datasheets', 'Logitech C922 Pro HD camera guide; ESP32-C6 & HX711 datasheets (exact 5 kg load-cell model to be verified in lab); Universal Robots UR10 CB3 & UR10e user/hardware manuals and teach pendant specs (check lab hardware revision).'],
            ['Test Results', 'All quantitative subsystem and integrated physical test results are compiled in Tables 4–13 of Section 4 and Table B4 of Appendix B, with raw CSV logs archived in the repository.'],
            ['System Diagrams', 'All high-level and subsystem architecture/flow diagrams (Figures 3–5, 7, 9, and A1–A4) are embedded in this report and uploaded to GitHub in both Mermaid (.mmd) and PNG formats.'],
        ],
        col_widths_in=[1.5, 4.5]
    )

    doc.save(str(OUT_DOCX))
    print(f'Successfully wrote {OUT_DOCX}')


if __name__ == '__main__':
    build_report()
