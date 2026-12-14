"""Makes PNG plots from saved CSVs.  Run: python3 plot_results.py
hard_vs_soft.png from matlab/*_raw.csv ; accuracy.png from matlab/blindtest_*.csv"""
import glob, os
import numpy as np, pandas as pd, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
here = os.path.dirname(os.path.abspath(__file__)); C = {'Hard': '#2a78d6', 'Soft': '#eb6834'}
plt.rcParams.update({'font.size': 12, 'axes.spines.top': False, 'axes.spines.right': False})

def grasps(files):
    out = []
    for f in files:
        for _, g in pd.read_csv(f).groupby('trial'):
            p = g[['fsr1_V', 'fsr2_V']].max(axis=1).values; r = (5 - g.flex_V.values) / g.flex_V.values
            e = np.diff(np.r_[0, (p >= 0.15).astype(int), 0])
            for a, b in zip(np.where(e == 1)[0], np.where(e == -1)[0]):
                if b - a >= 3: out.append((g.material.iloc[0], 100 * np.abs(r[a:b] / r[a] - 1).max(), p[a:b].max()))
    return pd.DataFrame(out, columns=['mat', 'flex', 'fsr'])

G = grasps(sorted(glob.glob(here + '/matlab/*_raw.csv')))
if len(G):
    fig, ax = plt.subplots(1, 2, figsize=(9, 4.5), dpi=200)
    for a, k, t in zip(ax, ['flex', 'fsr'], ['Flex resistance change after touch (%)', 'Peak force sensor (V)']):
        for i, m in enumerate(['Hard', 'Soft']):
            v = G[G.mat == m][k].values
            if not len(v): continue
            a.plot(i + np.linspace(-.12, .12, len(v)), v, 'o', color=C[m], ms=8, alpha=.8)
            a.hlines(v.mean(), i - .25, i + .25, color='k', lw=2); a.text(i + .28, v.mean(), f'{v.mean():.1f}', va='center')
        a.set_xticks([0, 1], [f"{m}\n(n={sum(G.mat == m)})" for m in ['Hard', 'Soft']]); a.set_xlim(-.5, 1.6)
        a.set_ylim(0, 5.2 if k == 'fsr' else None); a.set_ylabel(t)
    fig.suptitle('Hard vs soft: each dot is one grasp, line is the average'); fig.tight_layout(); fig.savefig(here + '/hard_vs_soft.png')
    print(G.groupby('mat').agg(['count', 'mean', 'std']).round(2))

B = sorted(glob.glob(here + '/matlab/blindtest_*.csv'))
if B:
    D = pd.concat([pd.read_csv(f) for f in B])
    A = (D.groupby(['participant', 'haptics']).correct.mean() * 100).unstack()[['off', 'on']]
    n = D.groupby(['participant', 'haptics']).size().unstack()[['off', 'on']]
    fig, ax = plt.subplots(figsize=(7, 4.5), dpi=200); x = np.arange(len(A) + 1); M = pd.concat([A, A.mean().to_frame('Average').T])
    for i, (c, l, col) in enumerate([('off', 'Haptics off', '#9a9a96'), ('on', 'Haptics on', '#2a78d6')]):
        ax.bar_label(ax.bar(x + (i - .5) * .38, M[c], .36, label=l, color=col), fmt='%.0f%%')
    ax.axhline(50, color='k', ls='--', lw=1, label='Guessing (50%)'); ax.set_xticks(x, M.index); ax.set_ylim(0, 110)
    ax.set_ylabel('Correct answers (%)'); ax.set_title('Telling hard from soft, with and without haptics')
    ax.legend(frameon=False, ncol=3, loc='upper center', bbox_to_anchor=(.5, -.1)); fig.tight_layout(); fig.savefig(here + '/accuracy.png')
    print(A, n)
else: print('No blindtest_*.csv found')
