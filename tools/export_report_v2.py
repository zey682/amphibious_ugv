#!/usr/bin/env python3
"""Format the report as DOCX, then ask LibreOffice to update its TOC and export PDF."""
import argparse
import json
import os
import re
import subprocess
import uuid
from pathlib import Path

from docx import Document
from docx.enum.section import WD_SECTION_START
from docx.enum.table import WD_CELL_VERTICAL_ALIGNMENT, WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_BREAK, WD_LINE_SPACING
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Inches, Pt, RGBColor
from PIL import Image

BODY_FONT = 'AR PL UMing CN'
HEADING_FONT = 'Droid Sans Fallback'
LATIN_FONT = 'Liberation Serif'
CODE_FONT = 'Liberation Mono'
PAGE_WIDTH_CM = 21.0
PAGE_HEIGHT_CM = 29.7
TEXT_WIDTH_CM = 15.92


def set_font(run, size=None, bold=None, east_asia=BODY_FONT, latin=LATIN_FONT, color=None):
    run.font.name = latin
    if size is not None:
        run.font.size = Pt(size)
    if bold is not None:
        run.bold = bold
    if color is not None:
        run.font.color.rgb = RGBColor.from_string(color)
    props = run._element.get_or_add_rPr()
    fonts = props.find(qn('w:rFonts'))
    if fonts is None:
        fonts = OxmlElement('w:rFonts')
        props.insert(0, fonts)
    fonts.set(qn('w:ascii'), latin)
    fonts.set(qn('w:hAnsi'), latin)
    fonts.set(qn('w:eastAsia'), east_asia)
    fonts.set(qn('w:cs'), latin)
    lang = OxmlElement('w:lang')
    lang.set(qn('w:val'), 'en-US')
    lang.set(qn('w:eastAsia'), 'zh-CN')
    props.append(lang)


def set_style_font(style, size, bold=False, east_asia=BODY_FONT, latin=LATIN_FONT):
    style.font.name = latin
    style.font.size = Pt(size)
    style.font.bold = bold
    style.font.color.rgb = RGBColor.from_string('000000')
    props = style.element.get_or_add_rPr()
    fonts = props.find(qn('w:rFonts'))
    if fonts is None:
        fonts = OxmlElement('w:rFonts')
        props.insert(0, fonts)
    for attr in list(fonts.attrib):
        if attr.endswith('Theme'):
            del fonts.attrib[attr]
    for key, value in [('ascii', latin), ('hAnsi', latin), ('eastAsia', east_asia), ('cs', latin)]:
        fonts.set(qn('w:' + key), value)


def add_field(paragraph, instruction, fallback=''):
    begin = OxmlElement('w:fldChar')
    begin.set(qn('w:fldCharType'), 'begin')
    run = paragraph.add_run()
    run._r.append(begin)
    code = OxmlElement('w:instrText')
    code.set(qn('xml:space'), 'preserve')
    code.text = instruction
    paragraph.add_run()._r.append(code)
    separate = OxmlElement('w:fldChar')
    separate.set(qn('w:fldCharType'), 'separate')
    paragraph.add_run()._r.append(separate)
    if fallback:
        set_font(paragraph.add_run(fallback), 11)
    end = OxmlElement('w:fldChar')
    end.set(qn('w:fldCharType'), 'end')
    paragraph.add_run()._r.append(end)


def chinese_number(value):
    digits = '零一二三四五六七八九'
    if value < 10:
        return digits[value]
    if value < 20:
        return '十' + (digits[value % 10] if value % 10 else '')
    return digits[value // 10] + '十' + (digits[value % 10] if value % 10 else '')


def inline(paragraph, text, size=None):
    # The document uses readable prose. Preserve inline commands as text rather than screenshots.
    chunks = re.split(r'(\*\*[^*]+\*\*|`[^`]+`|\[[^\]]+\]\([^\)]+\))', text)
    for chunk in chunks:
        if not chunk:
            continue
        if chunk.startswith('**') and chunk.endswith('**'):
            set_font(paragraph.add_run(chunk[2:-2]), size, True)
        elif chunk.startswith('`') and chunk.endswith('`'):
            set_font(paragraph.add_run(chunk[1:-1]), size or 10.5, latin=CODE_FONT)
        else:
            match = re.fullmatch(r'\[([^\]]+)\]\(([^\)]+)\)', chunk)
            set_font(paragraph.add_run(match[1] if match else chunk), size)


def body_paragraph(document, text, style=None, indent=True):
    p = document.add_paragraph(style=style)
    p.paragraph_format.first_line_indent = Pt(24) if indent else Pt(0)
    p.paragraph_format.widow_control = True
    inline(p, text)
    return p


def normalize_heading(text, level, major, minor):
    if level == 1:
        cleaned = re.sub(r'^(?:\d+[.、．]?\s*|[一二三四五六七八九十]+[、．]\s*)', '', text)
        return f'{chinese_number(major)}、{cleaned}'
    if level == 2:
        cleaned = re.sub(r'^\d+(?:\.\d+)*[.、．]?\s*', '', text)
        return f'{major}.{minor} {cleaned}'
    return text


def add_cover(document, title, subtitle):
    p = document.add_paragraph()
    p.paragraph_format.space_before = Pt(64)
    p.paragraph_format.space_after = Pt(12)
    p.paragraph_format.line_spacing = Pt(30)
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    set_font(p.add_run('北京理工大学'), 20, True, east_asia=HEADING_FONT)
    p = document.add_paragraph()
    p.paragraph_format.space_after = Pt(58)
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    set_font(p.add_run('ROS 编程技术'), 15)
    p = document.add_paragraph()
    p.paragraph_format.space_after = Pt(12)
    p.paragraph_format.line_spacing = Pt(36)
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    set_font(p.add_run('大作业'), 24, True, east_asia=HEADING_FONT)
    p = document.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.space_after = Pt(8)
    p.paragraph_format.line_spacing = Pt(40)
    # A long project name is split deliberately, avoiding an accidental wrap across pages.
    for i, line in enumerate(title.split('\n')):
        if i:
            p.add_run().add_break()
        set_font(p.add_run(line), 24 if len(line) > 15 else 26, True, east_asia=HEADING_FONT)
    if subtitle:
        p = document.add_paragraph()
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.space_after = Pt(10)
        set_font(p.add_run(subtitle), 13)
    p = document.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.space_after = Pt(25)
    set_font(p.add_run('_______________________________'), 12)
    for label in ['学号：1120243547', '姓名：张恩延', '任课教师：于会龙']:
        p = document.add_paragraph()
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.space_after = Pt(9)
        set_font(p.add_run(label), 14)
    document.add_page_break()


def configure_document(document):
    section = document.sections[0]
    section.page_width = Cm(PAGE_WIDTH_CM)
    section.page_height = Cm(PAGE_HEIGHT_CM)
    section.top_margin = Cm(2.54)
    section.bottom_margin = Cm(2.54)
    section.left_margin = Cm(2.54)
    section.right_margin = Cm(2.54)
    section.header_distance = Cm(1.0)
    section.footer_distance = Cm(0.90)
    normal = document.styles['Normal']
    set_style_font(normal, 12)
    fmt = normal.paragraph_format
    fmt.line_spacing_rule = WD_LINE_SPACING.EXACTLY
    fmt.line_spacing = Pt(18)
    fmt.space_after = Pt(7)
    fmt.first_line_indent = Pt(24)
    for name, size, before, after in [('Heading 1', 16, 12, 10), ('Heading 2', 14, 8, 7), ('Heading 3', 12, 7, 5)]:
        style = document.styles[name]
        set_style_font(style, size, True, HEADING_FONT)
        pf = style.paragraph_format
        pf.first_line_indent = Pt(0)
        pf.space_before = Pt(before)
        pf.space_after = Pt(after)
        pf.line_spacing = Pt(size * 1.5)
        pf.keep_with_next = True
        pf.page_break_before = False
    set_style_font(document.styles['Caption'], 10)
    cap = document.styles['Caption'].paragraph_format
    cap.first_line_indent = Pt(0)
    cap.space_before = Pt(3)
    cap.space_after = Pt(8)
    cap.line_spacing = Pt(15)
    cap.keep_together = True
    cap.widow_control = True
    for name in ['TOC 1', 'TOC 2']:
        if name not in document.styles:
            from docx.enum.style import WD_STYLE_TYPE
            document.styles.add_style(name, WD_STYLE_TYPE.PARAGRAPH)
        style = document.styles[name]
        set_style_font(style, 11)
        style.paragraph_format.first_line_indent = Pt(0)
        style.paragraph_format.line_spacing = Pt(22)
        style.paragraph_format.space_after = Pt(0)
    footer = section.footer.paragraphs[0]
    footer.alignment = WD_ALIGN_PARAGRAPH.CENTER
    footer.paragraph_format.first_line_indent = Pt(0)
    footer.paragraph_format.line_spacing = Pt(12)
    footer.paragraph_format.space_after = Pt(0)
    set_font(footer.add_run('第 '), 9)
    add_field(footer, ' PAGE ', '1')
    set_font(footer.add_run(' 页'), 9)
    settings = document.settings.element
    update = OxmlElement('w:updateFields')
    update.set(qn('w:val'), 'true')
    settings.append(update)
    # Disable word processor automatic Latin/Chinese spacing so layout follows the reference.
    compat = settings.find(qn('w:compat'))
    if compat is None:
        compat = OxmlElement('w:compat')
        settings.append(compat)
    document.core_properties.title = '履带式水陆两栖无人车仿真实施报告'
    document.core_properties.subject = 'ROS 编程技术大作业：城市、越野与水域综合工况'
    document.core_properties.author = '张恩延（1120243547）'
    document.core_properties.keywords = 'ROS 2 Jazzy; Gazebo Harmonic; 履带两栖; 操作记录'


def add_table(document, rows):
    table = document.add_table(rows=0, cols=len(rows[0]))
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    table.style = 'Table Grid'
    command_column = next((i for i, title in enumerate(rows[0]) if '指令' in title or '命令' in title), None)
    command_widths = [2.5, 9.0, 4.42] if len(rows[0]) == 3 and command_column == 1 else None
    table.autofit = command_widths is None
    if command_widths:
        for column, width in zip(table.columns, command_widths):
            column.width = Cm(width)
    for i, values in enumerate(rows):
        cells = table.add_row().cells
        if command_widths:
            for cell, width in zip(cells, command_widths):
                cell.width = Cm(width)
        for cell, value in zip(cells, values):
            cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
            p = cell.paragraphs[0]
            p.paragraph_format.first_line_indent = Pt(0)
            p.paragraph_format.line_spacing = Pt(15)
            p.paragraph_format.space_after = Pt(3)
            p.paragraph_format.space_before = Pt(3)
            inline(p, value, 10)
            if i == 0:
                for run in p.runs:
                    run.bold = True
                shading = OxmlElement('w:shd')
                shading.set(qn('w:fill'), 'F0F0F0')
                cell._tc.get_or_add_tcPr().append(shading)
        tr_pr = table.rows[-1]._tr.get_or_add_trPr()
        cant_split = OxmlElement('w:cantSplit')
        tr_pr.append(cant_split)
        if i == 0:
            repeat = OxmlElement('w:tblHeader')
            tr_pr.append(repeat)
    p = document.add_paragraph()
    p.paragraph_format.space_after = Pt(2)
    p.paragraph_format.line_spacing = Pt(2)
    return table


def read_markdown(document, source, image_records):
    text = source.read_text()
    lines = text.splitlines()
    i = 0
    major = minor = 0
    figure_count = 0
    headings = []
    while i < len(lines):
        line = lines[i].strip()
        if not line:
            i += 1
            continue
        # The source title is carried by the cover; section headings begin at ##.
        if line.startswith('# '):
            i += 1
            continue
        if line.startswith('```'):
            block = []
            i += 1
            while i < len(lines) and not lines[i].strip().startswith('```'):
                block.append(lines[i])
                i += 1
            for command in block:
                p = document.add_paragraph()
                p.paragraph_format.first_line_indent = Pt(0)
                p.paragraph_format.line_spacing = Pt(13)
                p.paragraph_format.space_after = Pt(1)
                p.paragraph_format.keep_together = True
                set_font(p.add_run(command), 9, latin=CODE_FONT)
            i += 1
            continue
        if line.startswith('|') and i + 1 < len(lines) and re.match(r'^\|?\s*:?-{3,}', lines[i + 1].strip()):
            rows = [[c.strip() for c in line.strip('|').split('|')]]
            i += 2
            while i < len(lines) and lines[i].strip().startswith('|'):
                rows.append([c.strip() for c in lines[i].strip().strip('|').split('|')])
                i += 1
            add_table(document, rows)
            continue
        image = re.fullmatch(r'!\[([^\]]*)\]\((.+)\)', line)
        if image:
            alt, rel = image.groups()
            rel = rel.strip('<>')
            path = Path(rel)
            if not path.is_absolute():
                path = source.parent / path
            path = path.resolve()
            if not path.exists():
                raise FileNotFoundError(f'Report image not found: {path}')
            # Caption immediately after the image wins over a repeated alt label.
            caption = alt
            j = i + 1
            while j < len(lines) and not lines[j].strip():
                j += 1
            if j < len(lines) and re.match(r'^(?:图\s*\d*\s*[：:、.．]?|Figure\s+\d+)', lines[j].strip()):
                caption = lines[j].strip()
                i = j
            figure_count += 1
            caption = re.sub(r'^(?:图\s*\d*\s*[：:、.．]?|Figure\s+\d+[.：:]?)\s*', '', caption)
            caption = f'图 {figure_count}  {caption}'
            with Image.open(path) as im:
                width, height = im.size
            max_width_cm = 15.35
            max_height_cm = 17.2
            scale = min(max_width_cm / width, max_height_cm / height)
            p = document.add_paragraph()
            p.alignment = WD_ALIGN_PARAGRAPH.CENTER
            p.paragraph_format.first_line_indent = Pt(0)
            p.paragraph_format.line_spacing_rule = WD_LINE_SPACING.SINGLE
            p.paragraph_format.space_before = Pt(3)
            p.paragraph_format.space_after = Pt(0)
            p.paragraph_format.keep_with_next = True
            p.paragraph_format.keep_together = True
            p.add_run().add_picture(str(path), width=Cm(width * scale), height=Cm(height * scale))
            p = document.add_paragraph(style='Caption')
            p.alignment = WD_ALIGN_PARAGRAPH.CENTER
            inline(p, caption, 10)
            image_records.append({'figure': figure_count, 'caption': caption, 'source': str(path), 'width_cm': width * scale, 'height_cm': height * scale})
            i += 1
            continue
        heading = re.match(r'^(#{2,4})\s+(.+)', line)
        if heading:
            level = len(heading[1]) - 1
            if level == 1:
                major += 1
                minor = 0
            elif level == 2:
                minor += 1
            title = normalize_heading(heading[2], level, major, minor)
            hp = document.add_paragraph(style=f'Heading {level}')
            set_font(hp.add_run(title), [16, 14, 12][level - 1], True, east_asia=HEADING_FONT, color='000000')
            headings.append({'level': level, 'title': title})
            i += 1
            continue
        if line.startswith('---') or line.startswith('<!--'):
            i += 1
            continue
        if re.match(r'^[-*+]\s+', line):
            p = body_paragraph(document, '• ' + re.sub(r'^[-*+]\s+', '', line), indent=False)
            p.paragraph_format.left_indent = Pt(12)
            p.paragraph_format.first_line_indent = Pt(-12)
            i += 1
            continue
        if re.match(r'^\d+[.)]\s+', line):
            body_paragraph(document, line, indent=False)
            i += 1
            continue
        # Join soft wrapped lines, while preserving explicit two-space markdown breaks.
        paragraph = [line]
        i += 1
        while i < len(lines):
            following = lines[i].strip()
            if not following or re.match(r'^(?:#{1,4} |!\[|\||```|[-*+]\s+)', following):
                break
            if re.match(r'^(?:图\s*\d+|Figure\s+\d+)', following):
                break
            paragraph.append(following)
            i += 1
        body_paragraph(document, ' '.join(paragraph))
    return headings


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('--output-dir', type=Path)
    parser.add_argument('--stem', default='大作业-1120243547-张恩延-履带式水陆两栖无人车')
    parser.add_argument('--title', default='履带式水陆两栖无人车\n综合场景仿真实施报告')
    parser.add_argument('--subtitle', default='城市道路、越野试验与水域过渡')
    parser.add_argument('--container', default='amphibious-jazzy')
    parser.add_argument('--docx-only', action='store_true')
    args = parser.parse_args()
    source = args.source.resolve()
    output = (args.output_dir or source.parent / '报告').resolve()
    output.mkdir(parents=True, exist_ok=True)
    docx = output / (args.stem + '.docx')
    pdf = output / (args.stem + '.pdf')
    document = Document()
    configure_document(document)
    document.core_properties.title = source.read_text().splitlines()[0].lstrip('# ').strip()
    document.core_properties.subject = 'ROS 编程技术大作业：连续越野渡河、城市侦察与自主巡线返回'
    add_cover(document, args.title, args.subtitle)
    p = document.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.first_line_indent = Pt(0)
    p.paragraph_format.space_after = Pt(18)
    set_font(p.add_run('目录'), 18, True, east_asia=HEADING_FONT)
    p = document.add_paragraph()
    p.paragraph_format.first_line_indent = Pt(0)
    add_field(p, ' TOC \\o "1-1" \\h \\z \\u ', '目录将在 LibreOffice 导出时按实际分页更新。')
    document.add_page_break()
    images = []
    headings = read_markdown(document, source, images)
    document.save(docx)
    metadata = {'reference': '/home/zhangenyan/作业/大作业资料/作业三-1120243547-张恩延.pdf', 'source': str(source), 'docx': str(docx), 'page_cm': [21.0, 29.7], 'margins_cm': [2.54, 2.54, 2.54, 2.54], 'body_font': BODY_FONT, 'body_pt': 12, 'body_line_pt': 18, 'heading_pt': [16, 14, 12], 'caption_pt': 10, 'footer_pt': 9, 'image_count': len(images), 'images': images, 'headings': headings}
    if not args.docx_only:
        helper = Path(__file__).with_name('render_docx_v2.py')
        directory = '/tmp/amphibious_report_' + uuid.uuid4().hex[:12]
        subprocess.run(['docker', 'exec', args.container, 'mkdir', '-p', directory], check=True)
        subprocess.run(['docker', 'cp', str(docx), args.container + ':' + directory + '/report.docx'], check=True)
        subprocess.run(['docker', 'cp', str(helper), args.container + ':' + directory + '/render_docx_v2.py'], check=True)
        subprocess.run(['docker', 'exec', args.container, 'python3', directory + '/render_docx_v2.py', directory + '/report.docx'], check=True)
        subprocess.run(['docker', 'cp', args.container + ':' + directory + '/report.docx', str(docx)], check=True)
        subprocess.run(['docker', 'cp', args.container + ':' + directory + '/report.pdf', str(pdf)], check=True)
        metadata['pdf'] = str(pdf)
        try:
            import fitz
            result = fitz.open(pdf)
            metadata['pages'] = len(result)
            metadata['missing_figures_in_text'] = [im['figure'] for im in images if not any(re.search(r'图\s*' + str(im['figure']) + r'\s', p.get_text()) for p in result)]
            metadata['toc_text'] = result[1].get_text()
            metadata['page_1_text'] = result[0].get_text()
            metadata['font_names'] = sorted({s['font'] for page in result for b in page.get_text('dict')['blocks'] if b['type'] == 0 for line in b['lines'] for s in line['spans']})
        except ImportError:
            pass
        subprocess.run(['docker', 'exec', args.container, 'rm', '-rf', directory], check=True)
    (output / '版式核验.json').write_text(json.dumps(metadata, ensure_ascii=False, indent=2))
    print(json.dumps({k: metadata[k] for k in ['docx', 'pdf', 'pages', 'image_count'] if k in metadata}, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
