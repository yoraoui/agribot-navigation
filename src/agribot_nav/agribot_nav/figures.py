"""Résume les CSV de results/ : tableaux à l'écran + figure results/resume.png."""
import csv, glob, os
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from agribot_nav.monde import RACINE, SITE


def main():
    RES = os.path.join(RACINE, 'results')
    lire = lambda m: [l for f in sorted(glob.glob(os.path.join(RES, m))) for l in csv.DictReader(open(f))]
    L, M = lire(f'lieux_{SITE}_*.csv'), lire(f'missions_{SITE}_*.csv')
    fig, ax = plt.subplots(1, 2, figsize=(11, 4), width_ratios=[2, 1])
    lum = [l for l in ('jour', 'soir', 'brume') if any(x['lumiere'] == l for x in L)]
    mod = list(dict.fromkeys(x['modele'] for x in L)); coul = ['#1b5e20', '#81c784', '#1565c0', '#9e9e9e']
    for i, m in enumerate(mod):
        v = [next(float(x['rappel1']) for x in L if x['modele'] == m and x['lumiere'] == l) for l in lum]
        b = ax[0].bar([k + i * .2 for k in range(len(lum))], v, .18, label=m, color=coul[i]); ax[0].bar_label(b, fmt='%.0f', fontsize=8)
    ax[0].set_xticks([k + .3 for k in range(len(lum))], lum); ax[0].set_ylabel('Rappel@1 (%)'); ax[0].set_ylim(0, 100)
    ax[0].set_title('Reconnaissance de lieux'); ax[0].legend(ncol=2, fontsize=8, frameon=False)
    g = list(dict.fromkeys(x['type'] for x in M)); ok = [[int(x['succes']) for x in M if x['type'] == t] for t in g]
    b = ax[1].bar(g, [100 * sum(o) / len(o) for o in ok], .5, color='#ef6c00'); ax[1].bar_label(b, [f'{sum(o)}/{len(o)}' for o in ok])
    ax[1].set_ylim(0, 110); ax[1].set_ylabel('Missions réussies (%)'); ax[1].set_title("Navigation selon le type d'objectif")
    for a in ax: a.spines[['top', 'right']].set_visible(False)
    fig.tight_layout(); fig.savefig(os.path.join(RES, 'resume.png'), dpi=150)
    for x in M: print(f"{x['type']:8} {x['but']:40} {'succès' if x['succes'] == '1' else 'ÉCHEC':7} {x['distance_cible_m']:>6} m")
    print('Figure : results/resume.png')


if __name__ == '__main__':
    main()
