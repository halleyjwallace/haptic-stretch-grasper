"""Bill of materials figure (main items). Run: python3 plot_bom.py -> figures/bill_of_materials.png  (prices are estimates)"""
import os, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
B = [  # item, description, qty, unit price (USD, estimate)
 ('Arduino Nano Every', 'Microcontroller', 1, 14.00),
 ('Force-sensing resistor', 'Contact detection on grasper jaws', 2, 3.95),
 ('Flex sensor (short)', 'Jaw closure at grasper hinge', 1, 7.95),
 ('Micro servo motor (SG92R)', 'Drives rack-and-pinion tactors', 2, 5.95),
 ('Perfboard', 'Soldered circuit board', 1, 4.00),
 ('3D-printed parts (PLA)', 'Racks, gears, tactors, servo frame', 1, 5.50),
]
rows = [[i, d, str(q), f'${p:.2f}', f'${q*p:.2f}'] for i, d, q, p in B]
total = sum(q * p for *_, q, p in B); rows.append(['Total', '', '', '', f'${total:.2f}'])
fig, ax = plt.subplots(figsize=(10, 0.42 * (len(rows) + 1))); ax.axis('off')
t = ax.table(cellText=rows, colLabels=['Item', 'Description', 'Qty', 'Unit price', 'Cost'], bbox=[0, 0, 1, 1],
             cellLoc='left', colLoc='left', colWidths=[.28, .38, .08, .14, .12])
t.auto_set_font_size(False); t.set_fontsize(11)
for (r, c), cell in t.get_celld().items():
    cell.set_facecolor('white'); cell.set_edgecolor('black'); cell.set_linewidth(.7)
    if c >= 2: a = 'center' if c == 2 else 'right'; cell._loc = a; cell.get_text().set_ha(a)
    if r == 0 or r == len(rows): cell.set_text_props(fontweight='bold')
fig.text(.5, .0, 'Prices are estimated U.S. retail costs.', ha='center', fontsize=9.5, style='italic')
fig.savefig('figures/bill_of_materials.png', dpi=300, bbox_inches='tight'); print(f'total ${total:.2f}')
