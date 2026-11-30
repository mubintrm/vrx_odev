import csv
import math
import os
import matplotlib.pyplot as plt

RESULTS_DIR = os.path.expanduser('~/vrx_ws/src/vrx_odev/results')
RUNS = [
    ('p', 'Sadece P'),
    ('pi', 'PI'),
    ('pid', 'PID'),
]

def break_wraps(xs, ys):
    nx, ny = [], []
    for i, (x, y) in enumerate(zip(xs, ys)):
        if i > 0 and abs(y - ys[i - 1]) > 180.0:
            nx.append(float('nan'))
            ny.append(float('nan'))
        nx.append(x)
        ny.append(y)
    return nx, ny

def analyze_step2(ts, es_deg):
    s2 = [(t, e) for t, e in zip(ts, es_deg) if 30.0 <= t < 60.0]
    if not s2:
        return 0.0, None, 0.0
    s2_t = [p[0] for p in s2]
    s2_e = [p[1] for p in s2]

    after_half = [e for e in s2_e if e < 45.0]
    min_e = min(after_half) if after_half else 0.0
    overshoot_pct = (max(0.0, -min_e) / 90.0) * 100.0

    out_idx = [i for i, e in enumerate(s2_e) if abs(e) > 5.0]
    if not out_idx:
        settling = 0.0
    elif out_idx[-1] == len(s2_e) - 1:
        settling = None
    else:
        settling = s2_t[out_idx[-1] + 1] - 30.0

    tail = [abs(e) for t, e in s2 if t >= 55.0]
    ss_err = sum(tail) / len(tail) if tail else 0.0
    return overshoot_pct, settling, ss_err

fig_all, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
table_lines = [
    '| Kontrolcu | Asim (%) | Yerlesme Suresi (+-5 deg, s) | Kalici Hata (deg) |',
    '| :--- | :---: | :---: | :---: |',
]

for idx, (key, title) in enumerate(RUNS):
    path = os.path.join(RESULTS_DIR, f'yon_{key}.csv')
    if not os.path.exists(path):
        print(f'UYARI: {path} bulunamadi!')
        continue

    ts, refs, psis, es = [], [], [], []
    with open(path, 'r') as f:
        for row in csv.DictReader(f):
            ts.append(float(row['t']))
            refs.append(math.degrees(float(row['psi_ref'])))
            psis.append(math.degrees(float(row['psi'])))
            es.append(math.degrees(float(row['e'])))

    os_pct, settle_s, ss_deg = analyze_step2(ts, es)
    settle_str = f'{settle_s:.2f}' if settle_s is not None else '> 30 (Yerlesmedi)'
    table_lines.append(f'| {title} | {os_pct:.1f}% | {settle_str} | {ss_deg:.2f}° |')

    rx, ry = break_wraps(ts, refs)
    px, py = break_wraps(ts, psis)

    # Tekil grafik kaydet
    fig, ax = plt.subplots(figsize=(9, 4))
    ax.plot(rx, ry, 'r--', linewidth=1.8, label='Hedef (psi_ref)')
    ax.plot(px, py, 'b-', linewidth=1.5, label='Olculen (psi)')
    ax.set_title(f'Yon Kontrolu - {title}')
    ax.set_xlabel('Zaman (s)')
    ax.set_ylabel('Bas Acisi (derece)')
    ax.set_ylim(-190, 190)
    ax.grid(True, alpha=0.4)
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(RESULTS_DIR, f'yon_{key}.png'), dpi=150)
    plt.close(fig)

    # Karsilastirma grafigine ekle
    ax_all = axes[idx]
    ax_all.plot(rx, ry, 'r--', linewidth=1.6, label='Hedef (psi_ref)')
    ax_all.plot(px, py, 'b-', linewidth=1.4, label='Olculen (psi)')
    ax_all.set_title(f'{title}  (Asim: {os_pct:.1f}%, Yerlesme: {settle_str} s, Kalici Hata: {ss_deg:.2f}°)')
    ax_all.set_ylabel('Aci (derece)')
    ax_all.set_ylim(-190, 190)
    ax_all.grid(True, alpha=0.4)
    ax_all.legend(loc='upper right')

axes[-1].set_xlabel('Zaman (s)')
fig_all.tight_layout()
fig_all.savefig(os.path.join(RESULTS_DIR, 'yon_karsilastirma.png'), dpi=150)
plt.close(fig_all)

print('\n--- PERFORMANS TABLOSU (30-60s +90 deg basamagi) ---')
for line in table_lines:
    print(line)
print(f'\nGrafikler kaydedildi: {RESULTS_DIR}')
