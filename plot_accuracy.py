"""Blind test scores (% correct), typed in by hand. Run: python3 plot_accuracy.py"""
import os, numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
off = [50, 50, 50]; on = [90, 80, 80]
off.append(np.mean(off)); on.append(np.mean(on))
plt.rcParams.update({'font.size': 13, 'axes.spines.top': False, 'axes.spines.right': False})
fig, ax = plt.subplots(figsize=(8, 5), dpi=300); x = np.array([0, 1, 2, 3.3]); w = .36
for d, v, l, c in [(-.2, off, 'Haptics off', '#9a9a96'), (.2, on, 'Haptics on', '#2a78d6')]:
    ax.bar_label(ax.bar(x + d, v, w, label=l, color=c), fmt='%.0f%%', padding=3)
ax.axhline(50, color='k', ls='--', lw=1, label='Guessing (50%)')
ax.set_xticks(x, ['User 1', 'User 2', 'User 3', 'Average']); ax.set_ylim(0, 105); ax.set_ylabel('Correct answers (%)')
ax.set_title('Hard vs. soft identification accuracy (n = 3)', pad=12)
ax.legend(frameon=False, ncol=3, loc='upper center', bbox_to_anchor=(.5, -.1))
fig.tight_layout(); fig.savefig(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'accuracy.png'))
