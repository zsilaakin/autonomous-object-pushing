#!/usr/bin/env python3
"""Yeni kaydedilen haritayi arena koordinatlarina hizalar ve sol bolumdeki
gurultu noktalarini temizler. Haritayi kaydettikten hemen sonra bir kez calistirin:

    cd ~/cse412_ws/src/autonomous-object-pushing/pushing_navigation
    python3 tools/align_and_clean_map.py

1) Hizalama: SLAM'in map frame'i robotun dogdugu noktada (-2.4, -1.4) baslar.
   arena.yaml'daki origin bu kadar kaydirilir; boylece map koordinatlari
   sartnamedeki arena koordinatlariyla ayni olur. Ikinci kez calistirilirsa
   tekrar kaydirmaz (yaml'a isaret yazilir).
2) Temizlik: sol bolumun ic kismindaki (duvarlardan uzak) siyah pikseller
   bos alana cevrilir. Orijinal harita arena_backup.pgm olarak saklanir.
"""
import os
import re
import shutil

START_X, START_Y = -2.4, -1.4
MARK = '# aligned_to_arena'
# Temizlenecek bolge (arena koordinatlari, m): sol bolumun ici, duvarlara 0.2 m pay
CLEAN_BOX = (-2.75, -0.6, -1.75, 1.75)  # x_min, x_max, y_min, y_max

here = os.path.dirname(os.path.abspath(__file__))
maps = os.path.join(here, '..', 'maps')
yaml_path = os.path.join(maps, 'arena.yaml')
pgm_path = os.path.join(maps, 'arena.pgm')

yml = open(yaml_path).read()
res = float(re.search(r'resolution:\s*([\d.]+)', yml).group(1))
m = re.search(r'origin:\s*\[\s*([-\d.e]+)\s*,\s*([-\d.e]+)\s*,\s*([-\d.e]+)\s*\]', yml)
ox, oy = float(m.group(1)), float(m.group(2))

if MARK in yml:
    print('Harita zaten hizali, origin degistirilmedi.')
else:
    ox, oy = ox + START_X, oy + START_Y
    yml = yml.replace(m.group(0), 'origin: [%.3f, %.3f, %s]' % (ox, oy, m.group(3)))
    open(yaml_path, 'w').write(yml.rstrip('\n') + '\n' + MARK + '\n')
    print('Origin arena koordinatlarina kaydirildi: [%.3f, %.3f]' % (ox, oy))

shutil.copy(pgm_path, os.path.join(maps, 'arena_backup.pgm'))
data = open(pgm_path, 'rb').read()
tokens, i = [], 0
while len(tokens) < 4:
    while data[i:i + 1].isspace():
        i += 1
    if data[i:i + 1] == b'#':
        while data[i:i + 1] != b'\n':
            i += 1
        continue
    j = i
    while not data[j:j + 1].isspace():
        j += 1
    tokens.append(data[i:j])
    i = j
i += 1
w, h = int(tokens[1]), int(tokens[2])
header, px = data[:i], bytearray(data[i:])
x0, x1, y0, y1 = CLEAN_BOX
cleared = 0
for r in range(h):
    y = oy + (h - r - 0.5) * res
    for c in range(w):
        x = ox + (c + 0.5) * res
        if x0 <= x <= x1 and y0 <= y <= y1 and px[r * w + c] < 100:
            px[r * w + c] = 254
            cleared += 1
open(pgm_path, 'wb').write(header + px)
print('Temizlenen piksel sayisi:', cleared)
