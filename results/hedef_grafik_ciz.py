import csv
import os
import matplotlib.pyplot as plt

RESULTS_DIR = os.path.expanduser('~/vrx_ws/src/vrx_odev/results')
yol_path = os.path.join(RESULTS_DIR, 'hedef_yol.csv')
arr_path = os.path.join(RESULTS_DIR, 'hedef_sureler.csv')

xs, ys = [], []
with open(yol_path, 'r') as f:
    for row in csv.DictReader(f):
        xs.append(float(row['x']))
        ys.append(float(row['y']))

wps = []
with open(arr_path, 'r') as f:
    for row in csv.DictReader(f):
        wps.append((
            int(row['hedef_no']),
            float(row['x_hedef']),
            float(row['y_hedef']),
            float(row['varis_suresi_s']),
        ))

fig, ax = plt.subplots(figsize=(7, 7))
ax.plot(xs, ys, 'b-', linewidth=2.0, label='Tekne Rotasi')
ax.plot(0, 0, 'go', markersize=9, label='Baslangic (0, 0)')

for no, wx, wy, t_arr in wps:
    ax.plot(wx, wy, 'rx', markersize=10, markeredgewidth=2.5)
    circle = plt.Circle((wx, wy), 3.0, color='r', fill=False, linestyle='--', alpha=0.6)
    ax.add_patch(circle)
    ax.annotate(f'H{no} ({t_arr:.1f}s)', (wx, wy), textcoords='offset points', xytext=(8, 8))

ax.set_title('3 Hedef Nokta Takibi (XY Rotasi)')
ax.set_xlabel('Dogu - x (m)')
ax.set_ylabel('Kuzey - y (m)')
ax.axis('equal')
ax.grid(True, alpha=0.4)
ax.legend()
fig.tight_layout()
out_png = os.path.join(RESULTS_DIR, 'hedef_rota.png')
fig.savefig(out_png, dpi=150)
plt.close(fig)

print('\n--- HEDEF VARIS SURELERI ---')
print('| Hedef | Koordinat (x, y) | Varis Suresi (s) |')
print('| :---: | :---: | :---: |')
for no, wx, wy, t_arr in wps:
    print(f'| Hedef {no} | ({wx:.1f}, {wy:.1f}) | {t_arr:.2f} s |')
print(f'\nGrafik kaydedildi: {out_png}')
