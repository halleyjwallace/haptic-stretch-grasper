"""Calibration figure from a GraspApp trials file (Tools > Save trials ... _raw.csv).
Run: python3 plot_calibration.py [file]   (default: newest matlab/*_raw.csv)  -> figures/calibration.png
Same math as GraspApp: grasp = FSR >= 0.15 V; dR% = |R/R0 - 1|*100 with R = (5-V)/V."""
import glob, os, sys, numpy as np, pandas as pd, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
here = os.path.dirname(os.path.abspath(__file__))
A = [x for x in sys.argv[1:] if not x.startswith('--')]
f = A[0] if A else max(glob.glob(here + '/matlab/*_raw.csv'), key=os.path.getmtime)
D = pd.read_csv(f); TOUCH = 0.15
NAME = {'Soft': 'Soft', 'Hard': 'Hard'} if '--generic' in sys.argv else {'Soft': 'Sponge', 'Hard': 'Wooden slab'}; COL = {'Soft': '#eb6834', 'Hard': '#2a78d6'}
plt.rcParams.update({'font.size': 12, 'axes.spines.top': False, 'axes.spines.right': False, 'savefig.dpi': 300})
rel = lambda v: (5 - v) / v
G, curves = [], []
for _, g in D.groupby('trial'):
    m = g.material.iloc[0]; fs = g[['fsr1_V', 'fsr2_V']].max(axis=1).values; x = np.clip(g.flex_V.values, .02, 4.98); t = g.time_s.values
    e = np.diff(np.r_[0, (fs >= TOUCH).astype(int), 0]); a = np.where(e == 1)[0]; b = np.where(e == -1)[0] - 1
    xo = np.median(x[fs < TOUCH]) if (fs < TOUCH).any() else x[0]
    for i, j in zip(a, b):
        if j - i < 5: continue
        s = rel(x[i:j + 1]); G.append((m, 100 * np.abs(s / rel(x[i]) - 1).max(), 100 * np.abs(s / rel(xo) - 1).max()))
        curves.append((m, t[i:j + 1] - t[i], 100 * np.abs(s / rel(x[i]) - 1), 100 * np.abs(s / rel(xo) - 1)))
G = pd.DataFrame(G, columns=['mat', 'touch', 'open'])
best, ref = -np.inf, 'touch'                                   # same choice rule as the app
for c in ['touch', 'open']:
    S, H = G[G.mat == 'Soft'][c], G[G.mat == 'Hard'][c]
    z = (S.mean() - H.mean()) / max(S.std() + H.std(), .1) + 100 * (S.min() > H.max())
    if z > best: best, ref = z, c
S, H = G[G.mat == 'Soft'][ref], G[G.mat == 'Hard'][ref]; thr = (S.mean() + H.mean()) / 2; k = 2 if ref == 'touch' else 3
TALL = '--tall' in sys.argv
fig, (a1, a2) = plt.subplots(2, 1, figsize=(7.5, 8.6)) if TALL else plt.subplots(1, 2, figsize=(12, 4.8), gridspec_kw={'width_ratios': [1.5, 1]})
for m in ['Hard', 'Soft']:
    for i, c in enumerate([c for c in curves if c[0] == m]):
        a1.plot(c[1], c[k], color=COL[m], lw=1.6, alpha=.8, label=NAME[m] if i == 0 else None)
a1.axhline(thr, color='k', ls='--', lw=1.3, label=f'Threshold ({thr:.1f}%)')
a1.set_xlabel('Time since contact (s)'); a1.set_ylabel('Flex resistance change, ΔR (%)'); a1.set_title('Calibration grasps'); a1.legend(frameon=False, ncol=3, loc='upper center', bbox_to_anchor=(.5, -.15))
for i, m in enumerate(['Hard', 'Soft']):
    v = G[G.mat == m][ref].values
    a2.plot(i + np.linspace(-.12, .12, len(v)), v, 'o', color=COL[m], ms=9, mec='k', mew=.5)
    a2.hlines(v.mean(), i - .25, i + .25, color='k', lw=2); a2.text(i + .3, v.mean(), f'{v.mean():.1f}%', va='center')
a2.axhline(thr, color='k', ls='--', lw=1.3); a2.set_xticks([0, 1], [f'{NAME[m]}\n(n = {sum(G.mat == m)})' for m in ['Hard', 'Soft']])
a2.set_xlim(-.5, 1.7); a2.set_ylabel('Peak ΔR (%)'); a2.set_title('Peak per grasp')
a2.text(.98, thr, 'heavy ↑\nlight ↓', transform=a2.get_yaxis_transform(), va='center', ha='right', backgroundcolor='w', fontsize=10, color='#444')
fig.suptitle(('Example calibration' if 'example' in f else 'Calibration') + f': ΔR measured from {"first contact" if ref == "touch" else "open jaws"}', fontweight='bold')
fig.tight_layout(); os.makedirs(here + '/figures', exist_ok=True); fig.savefig(here + '/figures/calibration_' + os.path.basename(f).replace('_raw.csv', '') + ('_tall' if TALL else '') + '.png', bbox_inches='tight')
print(f'{os.path.basename(f)}: reference={ref}, threshold={thr:.2f}%'); print(G.groupby('mat')[ref].describe().round(2))
