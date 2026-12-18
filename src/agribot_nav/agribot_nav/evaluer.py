"""Étape 4 : mesurer les performances. Écrit un fichier CSV dans results/.

lieux      : compare des modèles pré-entraînés en reconnaissance de lieux (jour / soir / brume)
objets | images | textes : missions de navigation complètes, départ aléatoire et inconnu du robot
"""
import csv, json, os, sys
import numpy as np
import torch
from rclpy.utilities import remove_ros_args
from agribot_nav.monde import DATA, SITE, STATION
from agribot_nav.carte import PAS, X0, Y0
from agribot_nav.naviguer import DERNIERE, SEUIL, Navigateur
from agribot_nav.robot import RAYON, angle, points3d
from agribot_nav.vision import DEV, vlad
from scipy.ndimage import distance_transform_edt

RES = os.path.join(DATA, '..', '..', 'results'); VERITE = json.load(open(os.path.join(DATA, 'verite_terrain.json')))
TEXTES = [('va au refrigerateur', 'refrigerateur'), ('go to the red tractor', 'tracteur'), ('va au pommier près du tracteur', 'pommier~tracteur'),
          ('va au pommier à côté de la citerne', 'pommier~citerne'), ('je veux des livres', 'bibliotheque'), ('va vers le canapé', 'canape')]


def positions(nav, n, graine):
    """Positions libres au hasard (assez loin des obstacles)."""
    ok = np.argwhere(nav.c['libre'] & (distance_transform_edt(~nav.c['obstacle']) * PAS > RAYON + .05)); r = np.random.default_rng(graine)
    ok = ok[(ok[:, 0] * PAS + X0 > -7.8) & (ok[:, 0] * PAS + X0 < 12) & (abs(ok[:, 1] * PAS + Y0) < 5.5)]
    return [(X0 + (i + .5) * PAS, Y0 + (j + .5) * PAS, r.uniform(-np.pi, np.pi)) for i, j in ok[r.choice(len(ok), n, replace=False)]]


def lieux(nav, lum, n=80, graine=99):
    from torchvision.models import resnet18
    f = torch.hub.get_dir() + '/checkpoints/resnet18-f37072fd.pth'
    net = resnet18(); net.load_state_dict(torch.load(f)); net.fc = torch.nn.Identity(); net.to(DEV).eval()
    @torch.no_grad()
    def rn(img):
        x = torch.from_numpy(img).to(DEV).permute(2, 0, 1)[None].float() / 255
        x = net((x - x.new_tensor([.485, .456, .406])[:, None, None]) / x.new_tensor([.229, .224, .225])[:, None, None])[0].cpu().numpy()
        return x / np.linalg.norm(x)
    c = nav.c; base = {'DINOv2+VLAD': c['lieu'], 'DINOv2+GeM': c['gem'], 'CLIP': c['clip'], 'ResNet18': np.array([rn(i) for i in c['img']])}
    req = []; juste = {m: {1: 0, 5: 0} for m in base}; total = 0; err = []
    for p in positions(nav, n, int(os.environ.get('GRAINE', graine))):
        nav.r.teleporter(*p); img, prof, vrai = nav.r.image()
        # « même lieu » : photo de la carte à moins de 1,5 m et 45° (écartées : requêtes sans aucune photo valable)
        bon = (np.hypot(*(c['pose'][:, :2] - vrai[:2]).T) < 1.5) & (np.abs([angle(a - vrai[2]) for a in c['pose'][:, 2]]) < np.pi / 4)
        if not bon.any(): continue
        req.append((img, vrai, prof.astype(np.float16))); total += 1; g, z = nav.v.dino(img); q = {'DINOv2+VLAD': vlad(z, c['voc']), 'DINOv2+GeM': g, 'CLIP': nav.v.clip_image(img), 'ResNet18': rn(img)}
        for m in base:
            o = np.argsort(-(base[m] @ q[m]))
            for k in (1, 5): juste[m][k] += bon[o[:k]].any()
        e, k = nav.reconnaitre(img, prof); err.append(np.hypot(*(e - vrai)[:2]) if k >= SEUIL else np.nan)
    np.savez(os.path.join(DATA, f'requetes_{lum}.npz'), img=[a[0] for a in req], pose=[a[1] for a in req], prof=[a[2] for a in req])
    err = np.array(err); ok = ~np.isnan(err)
    lignes = [[lum, m, total, round(100 * v[1] / total, 1), round(100 * v[5] / total, 1)] for m, v in juste.items()]
    print('\n'.join(f'{l[0]:6} {l[1]:12} rappel@1 = {l[3]} %   rappel@5 = {l[4]} %   ({total} requêtes)' for l in lignes))
    loc = [round(100 * ok.mean(), 1), round(float(np.median(err[ok])), 3), round(100 * float((err[ok] < .5).mean()), 1)]
    print(f'{lum:6} localisation acceptée : {loc[0]} % ; erreur médiane {loc[1]} m ; acceptées correctes (<50 cm) : {loc[2]} %')
    ecrire(f'lieux_{SITE}_{lum}.csv', ['lumiere', 'modele', 'requetes', 'rappel1', 'rappel5', 'loc_acceptee_pct', 'loc_erreur_mediane_m', 'loc_correcte_pct'], [l + loc for l in lignes])


def ecrire(nom, tete, lignes):
    with open(os.path.join(RES, nom), 'w', newline='') as f: csv.writer(f).writerows([tete] + lignes)


def pommier_le_plus_pres(nom):
    from agribot_nav.monde import verger
    import re
    P = np.array([[float(v) for v in re.search(r'<pose>(\S+) (\S+)', m).groups()] for m in verger()])
    return P[np.argmin(np.hypot(*(P - VERITE[nom]).T))]


def missions(nav, genre, lum):
    import cv2
    g0 = int(os.environ.get('GRAINE', 99)); cibles = []
    if genre == 'images':                                           # photo valable = assez de repères visibles à moins de 6 m
        for p in positions(nav, 60, g0 + 1):
            nav.r.teleporter(*p); _, prof, _ = nav.r.image(); pts = points3d(prof)
            if (pts[:, 2] > .06).sum() > 1500 and len(cibles) < 6: cibles.append(p)
            if len(cibles) == 6: break
    if genre == 'objets': M = [(o, o) for o in VERITE]
    elif genre == 'textes': M = [m for m in TEXTES if m[1].split('~')[-1] in VERITE]
    else: M = [(f'image{i}', p) for i, p in enumerate(cibles)]
    dep = positions(nav, len(M), g0 + {'objets': 2, 'textes': 3, 'images': 4}[genre]); L = []
    for (but, cible), d in zip(M, dep):
        if os.environ.get('DEPART') != 'inconnu': d = STATION
        if genre == 'images':                                       # la photo-objectif n'est PAS dans la carte
            nav.r.teleporter(*cible); img, _, _ = nav.r.image(); but = os.path.join(RES, f'photo_{SITE}_{g0}_{but[5:]}.png'); cv2.imwrite(but, img[..., ::-1])
        nav.r.teleporter(*d); nav.odo = None; nav.corr = np.zeros(3); nav.extra[:] = False; nav.distance = 0
        nav.aller(but); v = nav.r.vrai
        if genre == 'images': xy, seuil = np.array(cible[:2]), 1.0
        elif '~' in cible: xy, seuil = pommier_le_plus_pres(cible.split('~')[1]), 1.5
        else: xy, seuil = np.array(VERITE[cible]), 1.6
        e = np.hypot(*(v[:2] - xy)); L.append([genre, os.path.basename(but), lum, int(e < seuil), round(float(e), 2), round(float(nav.distance), 1)])
        print('=>', 'SUCCÈS' if e < seuil else 'ÉCHEC', f'{os.path.basename(but)} : distance réelle à la cible {e:.2f} m\n', flush=True)
        ecrire(f'missions_{SITE}_{genre}_{lum}_{g0}.csv', ['type', 'but', 'lumiere', 'succes', 'distance_cible_m', 'trajet_m'], L)
    print(f'{genre} ({lum}) : {sum(l[3] for l in L)}/{len(L)} réussies')


def main():
    """ros2 run agribot_nav evaluer objets|images|textes|navigation|lieux"""
    args = remove_ros_args(sys.argv)[1:]; quoi = args[0] if args else 'navigation'
    f = os.path.join(DATA, 'lumiere'); lum = open(f).read().strip() if os.path.exists(f) else 'jour'; nav = Navigateur()
    if quoi == 'lieux': lieux(nav, lum)
    else:
        for g in (['objets', 'images', 'textes'] if quoi == 'navigation' else [quoi]): missions(nav, g, lum)
    nav.r.teleporter(*STATION)                                      # remettre le robot à sa station
    if os.path.exists(DERNIERE): os.remove(DERNIERE)


if __name__ == '__main__':
    main()
