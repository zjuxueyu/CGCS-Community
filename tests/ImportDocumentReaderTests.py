"""Real document fixtures for the bundled offline reader (no Office required)."""
import importlib.util
import json
import pathlib
import subprocess
import sys
import tempfile
import unittest
import zipfile

ROOT = pathlib.Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("import_reader", ROOT / "tools/import_reader/reader.py")
reader = importlib.util.module_from_spec(spec)
spec.loader.exec_module(reader)
NS = 'http://schemas.openxmlformats.org/spreadsheetml/2006/main'


class ReaderTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = pathlib.Path(self.temp.name)

    def workbook(self, cells, extra=None):
        path = self.path / 'source.xlsx'
        with zipfile.ZipFile(path, 'w', zipfile.ZIP_DEFLATED) as z:
            z.writestr('xl/workbook.xml', f'<workbook xmlns="{NS}" xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships"><sheets><sheet name="节点" sheetId="1" r:id="s1"/></sheets></workbook>')
            z.writestr('xl/_rels/workbook.xml.rels', '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Id="s1" Target="worksheets/sheet1.xml"/></Relationships>')
            z.writestr('xl/worksheets/sheet1.xml', f'<worksheet xmlns="{NS}"><sheetData>{cells}</sheetData></worksheet>')
            if extra:
                for name, value in extra.items():
                    z.writestr(name, value)
        return path

    def test_sparse_cells_and_shared_strings(self):
        path = self.workbook('<row r="5"><c r="A5" t="s"><v>0</v></c><c r="C5"><v>123.5</v></c></row>',
            {'xl/sharedStrings.xml': f'<sst xmlns="{NS}"><si><t>节点 甲</t></si></sst>'})
        value = reader.extract(path)
        self.assertEqual(value['lines'][1], '5\t节点 甲\t\t123.5')
        self.assertIn('第 5 行', value['locations'][1])

    def test_formula_is_not_a_trusted_cached_number(self):
        value = reader.extract(self.workbook('<row r="1"><c r="A1"><f>1+2</f><v>999</v></c></row>'))
        self.assertIn('FORMULA=1+2; CACHED=999', value['lines'][1])
        self.assertTrue(value['warnings'])

    def test_duplicate_cells_rejected(self):
        with self.assertRaisesRegex(ValueError, '重复'):
            reader.extract(self.workbook('<row r="1"><c r="A1"><v>1</v></c><c r="A1"><v>2</v></c></row>'))

    def test_inconsistent_locations_and_negative_string_index_rejected(self):
        with self.assertRaisesRegex(ValueError, '地址'):
            reader.extract(self.workbook('<row r="1"><c r="A2"><v>1</v></c></row>'))
        with self.assertRaisesRegex(ValueError, '索引'):
            reader.extract(self.workbook('<row r="1"><c r="A1" t="s"><v>-1</v></c></row>',
                {'xl/sharedStrings.xml': f'<sst xmlns="{NS}"><si><t>wrong</t></si></sst>'}))

    def test_docx_paragraph_and_table(self):
        path = self.path / 'source.docx'
        with zipfile.ZipFile(path, 'w') as z:
            z.writestr('word/document.xml', '<w:document xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main"><w:body><w:p><w:r><w:t>单位 mm N</w:t></w:r></w:p><w:tbl><w:tr><w:tc><w:p><w:r><w:t>节点</w:t></w:r></w:p></w:tc><w:tc><w:p><w:r><w:t>1</w:t></w:r></w:p></w:tc></w:tr></w:tbl></w:body></w:document>')
        value = reader.extract(path)
        self.assertEqual(value['lines'], ['单位 mm N', '# TABLE 2', '节点\t1'])

    def test_pdf_text_and_blank_scan_handling(self):
        from pypdf import PdfWriter
        from pypdf.generic import DictionaryObject, NameObject, DecodedStreamObject
        path = self.path / 'text.pdf'
        writer = PdfWriter()
        page = writer.add_blank_page(width=300, height=300)
        font = DictionaryObject({NameObject('/Type'): NameObject('/Font'), NameObject('/Subtype'): NameObject('/Type1'), NameObject('/BaseFont'): NameObject('/Helvetica')})
        page[NameObject('/Resources')] = DictionaryObject({NameObject('/Font'): DictionaryObject({NameObject('/F1'): writer._add_object(font)})})
        stream = DecodedStreamObject()
        stream.set_data(b'BT /F1 12 Tf 20 200 Td (NODE 1 0 0 0) Tj ET')
        page[NameObject('/Contents')] = writer._add_object(stream)
        writer.write(path)
        value = reader.extract(path)
        self.assertTrue(any('NODE 1' in line for line in value['lines']))
        writer = PdfWriter(); writer.add_blank_page(width=300, height=300); writer.write(path)
        with self.assertRaisesRegex(ValueError, '没有可提取文字'):
            reader.extract(path)

    def test_packaged_reader_has_no_python_dependency(self):
        executable = ROOT / 'build/import-reader-dist/cgcs_document_reader/cgcs_document_reader.exe'
        if not executable.exists():
            self.skipTest('reader not packaged in this build')
        path = self.workbook('<row r="1"><c r="A1"><v>12</v></c></row>')
        output = self.path / 'out.json'
        subprocess.run([str(executable), str(path), str(output)], check=True, timeout=20)
        self.assertEqual(json.loads(output.read_text(encoding='utf-8'))['lines'][1], '1\t12')


if __name__ == '__main__':
    unittest.main()
