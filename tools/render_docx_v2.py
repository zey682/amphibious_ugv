#!/usr/bin/env python3
"""Use the installed LibreOffice Writer engine to update fields and export a DOCX."""
import argparse
import subprocess
import tempfile
import time
from pathlib import Path

import uno
from com.sun.star.beans import PropertyValue


def prop(name, value):
    item = PropertyValue()
    item.Name = name
    item.Value = value
    return item


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('document', type=Path)
    args = parser.parse_args()
    source = args.document.resolve()
    pdf = source.with_suffix('.pdf')
    profile = tempfile.mkdtemp(prefix='amphibious_lo_profile_')
    port = 21000 + int(time.time_ns() % 18000)
    process = subprocess.Popen(['soffice', '-env:UserInstallation=file://' + profile, '--headless', '--norestore', '--nodefault', '--nofirststartwizard', f'--accept=socket,host=127.0.0.1,port={port};urp;StarOffice.ComponentContext'], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    local = uno.getComponentContext()
    resolver = local.ServiceManager.createInstanceWithContext('com.sun.star.bridge.UnoUrlResolver', local)
    context = None
    deadline = time.monotonic() + 45
    while time.monotonic() < deadline:
        try:
            context = resolver.resolve(f'uno:socket,host=127.0.0.1,port={port};urp;StarOffice.ComponentContext')
            break
        except Exception:
            if process.poll() is not None:
                raise RuntimeError(process.stderr.read().decode('utf-8', errors='replace'))
            time.sleep(.2)
    if context is None:
        process.terminate()
        raise RuntimeError('LibreOffice UNO did not start within 45 seconds')
    desktop = context.ServiceManager.createInstanceWithContext('com.sun.star.frame.Desktop', context)
    document = desktop.loadComponentFromURL(uno.systemPathToFileUrl(str(source)), '_blank', 0, (prop('Hidden', True), prop('UpdateDocMode', 3), prop('ReadOnly', False)))
    if document is None:
        raise RuntimeError('LibreOffice failed to open DOCX')
    try:
        styles = document.StyleFamilies.getByName('ParagraphStyles')
        for name in ['Contents 1', 'Contents 2', 'TOC 1', 'TOC 2']:
            if styles.hasByName(name):
                style = styles.getByName(name)
                style.CharFontName = 'Liberation Serif'
                style.CharFontNameAsian = 'AR PL UMing CN'
                style.CharHeight = 11.0
                style.CharHeightAsian = 11.0
                style.ParaFirstLineIndent = 0
                style.ParaTopMargin = 0
                style.ParaBottomMargin = 0
        for _ in range(3):
            document.refresh()
            indexes = document.getDocumentIndexes()
            for i in range(indexes.getCount()):
                indexes.getByIndex(i).update()
            document.TextFields.refresh()
            # Query the page cursor to force final pagination after index updates.
            cursor = document.CurrentController.getViewCursor()
            cursor.jumpToLastPage()
        document.storeAsURL(uno.systemPathToFileUrl(str(source)), (prop('FilterName', 'Office Open XML Text'), prop('Overwrite', True)))
        document.storeToURL(uno.systemPathToFileUrl(str(pdf)), (prop('FilterName', 'writer_pdf_Export'), prop('Overwrite', True), prop('FilterData', (prop('ExportBookmarks', True), prop('PDFViewSelection', 0), prop('ExportDocumentProperties', True)))))
        print('LibreOffice updated indexes and exported', str(pdf))
    finally:
        document.close(True)
        desktop.terminate()
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.terminate()


if __name__ == '__main__':
    main()
