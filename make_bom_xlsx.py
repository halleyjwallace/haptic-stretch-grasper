"""Bill of materials spreadsheet. Run: python3 make_bom_xlsx.py -> bill_of_materials.xlsx"""
from openpyxl import Workbook
from openpyxl.styles import Font, Border, Side, Alignment
from openpyxl.comments import Comment
B = [  # item, description, qty, unit price, source, link, price note
 ('Arduino Nano Every', 'Microcontroller', 1, 14.00, 'Arduino Store', 'https://store.arduino.cc/products/arduino-nano-every', 'Estimate'),
 ('Force-sensing resistor', 'Contact detection on grasper jaws', 2, 3.95, 'Adafruit #166', 'https://www.adafruit.com/product/166', 'Adafruit list price, checked Dec 2026'),
 ('Flex sensor (short)', 'Jaw closure at grasper hinge', 1, 7.95, 'Adafruit #1070', 'https://www.adafruit.com/product/1070', 'Adafruit list price, checked Dec 2026'),
 ('Micro servo motor (SG92R)', 'Drives rack-and-pinion tactors', 2, 5.95, 'Adafruit #169', 'https://www.adafruit.com/product/169', 'Adafruit list price, checked Dec 2026'),
 ('Perfboard (SBB1605-1)', 'Soldered circuit board', 1, 4.00, 'Amazon (search)', 'https://www.amazon.com/s?k=SBB1605-1+perfboard', 'Estimate'),
 ('3D-printed parts (PLA)', 'Racks, gears, tactors, servo frame', 1, 5.50, 'Amazon (search)', 'https://www.amazon.com/s?k=PLA+filament+1.75mm', 'Estimate: filament used, not a full spool'),
]
wb = Workbook(); ws = wb.active; ws.title = 'Bill of Materials'
F = 'Arial'; thin = Side(style='thin', color='000000'); box = Border(left=thin, right=thin, top=thin, bottom=thin)
ws['A1'] = 'Bill of Materials: Haptic Skin-Stretch Grasper'; ws['A1'].font = Font(name=F, size=14, bold=True)
H = ['Item', 'Description', 'Qty', 'Unit price ($)', 'Cost ($)', 'Source', 'Link', 'Price note']
for c, h in enumerate(H, 1):
    x = ws.cell(row=3, column=c, value=h); x.font = Font(name=F, bold=True); x.border = box
r0 = 4
for i, (it, d, q, p, src, url, note) in enumerate(B):
    r = r0 + i
    vals = [it, d, q, p, f'=C{r}*D{r}', src, url, note]
    for c, v in enumerate(vals, 1):
        x = ws.cell(row=r, column=c, value=v); x.border = box; x.font = Font(name=F)
    ws.cell(row=r, column=3).font = Font(name=F, color='0000FF'); ws.cell(row=r, column=4).font = Font(name=F, color='0000FF')
    ws.cell(row=r, column=3).alignment = Alignment(horizontal='center')
    for c in (4, 5): ws.cell(row=r, column=c).number_format = '$#,##0.00'
    lk = ws.cell(row=r, column=7); lk.hyperlink = url; lk.value = 'Open link'; lk.font = Font(name=F, color='0563C1', underline='single')
rt = r0 + len(B)
ws.cell(row=rt, column=1, value='Total').font = Font(name=F, bold=True)
t = ws.cell(row=rt, column=5, value=f'=SUM(E{r0}:E{rt-1})'); t.font = Font(name=F, bold=True); t.number_format = '$#,##0.00'
for c in range(1, 9): ws.cell(row=rt, column=c).border = box
ws.cell(row=rt + 2, column=1, value='Blue numbers (Qty, Unit price) can be edited; Cost and Total update automatically.').font = Font(name=F, italic=True, size=9)
ws.cell(row=rt + 3, column=1, value='Prices are U.S. retail estimates; Amazon links are search pages, so pick any matching listing.').font = Font(name=F, italic=True, size=9)
for col, w in zip('ABCDEFGH', [28, 34, 6, 14, 11, 17, 12, 38]): ws.column_dimensions[col].width = w
wb.save('bill_of_materials.xlsx')
