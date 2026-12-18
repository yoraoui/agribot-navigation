"""Étape 2 : le robot visite le site, prend des photos et construit la carte.

La carte = des photos clés (image, profondeur, pose, descripteurs) + une grille libre/obstacle.
Pendant cette visite guidée, la pose vient du simulateur (équivalent d'un GPS RTK).
"""
import json, math, os
import numpy as np
from agribot_nav.monde import DATA, SITE, STATION
from agribot_nav.robot import Robot, angle, points3d, vers_carte, VMAX
from agribot_nav.vision import Vision, vlad, vocabulaire

PAS, X0, Y0, NX, NY = .1, -9.0, -8.0, 240, 160     # grille de 10 cm
T = 'tour'                                          # = tourner sur place pour tout voir
VISITE = [(-6.2, 0), T, (-6.2, 1.6), T, (-6.2, 0), (-5.6, -.9), T, (-6.2, 0), (-2.8, 0), T, (-2.8, 1.5), (-2.8, -1.5), T, (-2.8, 0), (.6, 0), T,
          (6, 0), T, (11.4, 0), T, (11.4, 2.4), T, (6, 2.4), T, (.8, 2.4), T, (.8, 5), (5, 5), T, (11, 5), T, (11.4, 0), (11.4, -2.4), T,
          (6, -2.4), T, (.8, -2.4), T, (.8, -5), (2, -5), T, (6, -5), T, (11, -5), T, (11.4, -2.4)]

if SITE == 'simple':
    VISITE = [(1, 0), T, (5, 0), T, (9, 0), T, (9, 2.5), T, (5, 2.5), T, (.6, 2.5), T, (.6, -2.5), T, (5, -2.4), T, (9, -2.5), T]


def cellule(x, y): return int((x - X0) / PAS), int((y - Y0) / PAS)


def main():
    r, vis = Robot(), Vision(); K = {k: [] for k in ('img', 'prof', 'pose', 'gem', 'zones', 'clip', 'lieu', 'voc')}
    occ, lib = np.zeros((NX, NY)), np.zeros((NX, NY))
    derniere = [None, -1.0]

    def photo():
        """Garde une photo clé tous les 40 cm ou 20°."""
        if r.t_rgb <= derniere[1] + .05 or abs(r.t_rgb - r.t_prof) > .01 or not r.hist or r.hist[-1][0] < r.t_rgb: return
        pose = min(r.hist, key=lambda h: abs(h[0] - r.t_rgb))[1]; p = derniere[0]; derniere[1] = r.t_rgb
        if p is not None and np.hypot(*(pose - p)[:2]) < .4 and abs(angle(pose[2] - p[2])) < .35: return
        derniere[0] = pose; img, prof = r.rgb.copy(), np.nan_to_num(r.prof, nan=0, posinf=0, neginf=0)
        for k, v in zip(K, (img, prof.astype(np.float16), pose)): K[k].append(v)
        pts = vers_carte(points3d(prof), pose)
        i, j = ((pts[:, 0] - X0) / PAS).astype(int), ((pts[:, 1] - Y0) / PAS).astype(int)
        ok = (i >= 0) & (i < NX) & (j >= 0) & (j < NY); h = pts[:, 2]
        np.add.at(occ, (i[ok & (h > .04) & (h < .70)], j[ok & (h > .04) & (h < .70)]), 1)
        np.add.at(lib, (i[ok & (h < .03)], j[ok & (h < .03)]), 1)

    r.teleporter(*((.6, 0, 0) if SITE == 'simple' else (-6.2, 0, 0))); n = 0
    for b in VISITE:
        if b == T:
            tot, a = 0, r.vrai[2]
            while tot < 2 * math.pi:
                r.vitesse(0, 1.0); r.tourner(); photo(); tot += angle(r.vrai[2] - a); a = r.vrai[2]
        else:
            while True:
                d = np.array(b) - r.vrai[:2]; e = angle(math.atan2(d[1], d[0]) - r.vrai[2])
                if np.hypot(*d) < .12: break
                r.vitesse(VMAX if abs(e) < .3 else 0, 2 * e); r.tourner(); photo()
            n += 1; print(f'point {n} {b} : {len(K["img"])} photos clés', flush=True)
    r.vitesse(0, 0); print('Calcul des descripteurs...', flush=True)
    for img in K['img']:
        d, z = vis.dino(img); K['gem'].append(d); K['zones'].append(z.astype(np.float16)); K['clip'].append(vis.clip_image(img))
    K['voc'] = vocabulaire(np.array(K['zones'])); K['lieu'] = [vlad(z, K['voc']) for z in K['zones']]
    obstacle = (occ >= 3) & (occ > .1 * lib)
    # deux fichiers compressés (moins de 50 Mo chacun) ; les zones DINOv2 sont arrondies sur 8 bits
    np.savez_compressed(os.path.join(DATA, 'zones.npz'), zones=np.round(np.array(K.pop('zones'), np.float32) * 127).astype(np.int8))
    np.savez_compressed(os.path.join(DATA, 'carte.npz'), **{k: np.array(v) for k, v in K.items()}, obstacle=obstacle, libre=(lib > 0) & ~obstacle)
    import cv2
    vue = np.full((NX, NY, 3), 128, np.uint8); vue[lib > 0] = 255; vue[obstacle] = 0
    for p in K['pose']: vue[cellule(*p[:2])] = (0, 120, 255)
    cv2.imwrite(os.path.join(DATA, '..', '..', 'results', 'carte.png'), cv2.resize(np.flipud(vue.transpose(1, 0, 2)), None, fx=4, fy=4, interpolation=0))
    # catalogue des objets : CLIP et OWL-ViT (lourds) ne tournent qu'ici, plus pendant les missions
    from agribot_nav.naviguer import CATALOGUE, DERNIERE, MOTS, Navigateur
    if os.path.exists(CATALOGUE): os.remove(CATALOGUE)
    nav = Navigateur(r, vis); print('Recherche des objets...', flush=True)
    cat = {m: [(float(s), [float(v) for v in p]) for s, p in nav.chercher(m)] for m in sorted(set(MOTS.values()))}
    json.dump(cat, open(CATALOGUE, 'w'), indent=1)
    r.teleporter(*STATION)
    if os.path.exists(DERNIERE): os.remove(DERNIERE)
    print(f'Carte enregistrée : {len(K["img"])} photos clés')


if __name__ == '__main__':
    main()
