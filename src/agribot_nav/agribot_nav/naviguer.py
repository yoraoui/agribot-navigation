"""Étape 3 : se localiser, comprendre l'objectif (image, objet ou texte), planifier et y aller.

ros2 run agribot_nav aller "va au tracteur"     |     ros2 run agribot_nav aller photo.png
"""
import json, math, os, re, sys, unicodedata
import cv2
import numpy as np
import rclpy
from rclpy.utilities import remove_ros_args
from scipy.ndimage import distance_transform_edt, map_coordinates
from scipy.optimize import least_squares
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from agribot_nav.monde import DATA, STATION
from agribot_nav.carte import NX, NY, PAS, X0, Y0, cellule
from agribot_nav.robot import CX, CAM, F, RAYON, Robot, VMAX, angle, compose, inverse, points3d, vers_carte
from agribot_nav.vision import Vision, vlad

DERNIERE = os.path.join(DATA, 'derniere_pose.json')         # où le robot pense être à la fin d'une mission
CATALOGUE = os.path.join(DATA, 'objets_trouves.json')      # rempli pendant la construction de la carte
# CLIP et OWL-ViT comprennent l'anglais : petit dictionnaire, facile à compléter
MOTS = {'tracteur': 'tractor', 'citerne': 'blue barrel', 'reservoir': 'blue barrel', 'banc': 'bench', 'cone': 'traffic cone',
        'refrigerateur': 'refrigerator', 'frigo': 'refrigerator', 'table': 'table', 'canape': 'couch', 'sofa': 'couch',
        'bibliotheque': 'bookshelf', 'etagere': 'bookshelf', 'livres': 'bookshelf', 'pommier': 'tree', 'arbre': 'tree'}
PRES = r'\b(?:pres (?:de|du|des)|a cote (?:de|du|des)|proche (?:de|du|des)|near|next to)\b'
sans_accent = lambda t: ''.join(c for c in unicodedata.normalize('NFD', t.lower()) if not unicodedata.combining(c))


def comprendre(texte):
    """'va au pommier près du tracteur' -> ('tree', 'tractor')"""
    def objet(t):
        for m in re.findall(r'[a-z]+', t):
            for c in (m, m.rstrip('s')):
                if c in MOTS: return MOTS[c]
        return re.sub(r"^\s*(?:(?:va|aller|vas|go|to|au|a|la|le|les|l|vers|the|jusqu)\b[\s']*)*", '', t).strip() or None
    p = re.split(PRES, sans_accent(texte), maxsplit=1)
    return objet(p[0]), (objet(p[1]) if len(p) > 1 else None)


SEUIL = 12      # nombre minimal de points cohérents pour accepter une localisation


class Navigateur:
    def __init__(self, robot=None, vision=None, graine=0):
        f = os.path.join(DATA, 'carte.npz')
        if not os.path.exists(f): raise SystemExit("Pas de carte : lancez d'abord  ros2 run agribot_nav carte")
        self.r, self.v = robot or Robot(), vision or Vision(); self.c = dict(np.load(f))
        self.c['zones'] = (np.load(os.path.join(DATA, 'zones.npz'))['zones'] / 127).astype(np.float16)
        self.alea = np.random.default_rng(graine); self.corr = np.zeros(3); self.odo = None
        self.catalogue = json.load(open(CATALOGUE)) if os.path.exists(CATALOGUE) else {}
        self.extra = np.zeros((NX, NY), bool); self.distance = 0
        self.champ = distance_transform_edt(~self.c['obstacle']) * PAS    # distance à l'obstacle le plus proche

    # ---------- localisation ----------
    def affiner(self, prof, pose):
        """Ajuste la pose pour que les obstacles vus (profondeur) tombent sur ceux de la carte.
        Renvoie (pose, accord entre 0 et 1) ; accord None s'il y a trop peu d'obstacles en vue."""
        P = points3d(prof, 6); P = P[(P[:, 2] > .06) & (P[:, 2] < .68) & (P[:, 0] < 5)]
        if len(P) < 60: return pose, None
        P = P[np.linspace(0, len(P) - 1, 400).astype(int)]
        def ecart(q):
            w = vers_carte(P, q); return map_coordinates(self.champ, [(w[:, 0] - X0) / PAS - .5, (w[:, 1] - Y0) / PAS - .5], order=1, mode='nearest')
        s = least_squares(ecart, pose, loss='soft_l1', f_scale=.1, diff_step=1e-3, max_nfev=30)
        return s.x, float((ecart(s.x) < .12).mean())

    def reconnaitre(self, img, prof=None, autour=None, k=8):
        """Retrouve le lieu (DINOv2 + VLAD), calcule la pose (PnP) puis la vérifie avec la profondeur.
        Renvoie (pose, nombre de points cohérents). 0 point = lieu incertain."""
        _, z = self.v.dino(img); s = self.c['lieu'] @ vlad(z, self.c['voc'])
        if autour is not None: s = np.where(np.hypot(*(self.c['pose'][:, :2] - autour[:2]).T) < 2.5, s, -1)
        ordre = np.argsort(-s)[:k]; R = []
        for i in ordre:
            p, n = self.v.position(img, z, self.c['img'][i], self.c['zones'][i].astype(np.float32), self.c['prof'][i].astype(np.float32), self.c['pose'][i])
            if p is None: continue
            if prof is not None:
                q, accord = self.affiner(prof, p)
                if accord is None: n = n // 2                       # rien pour vérifier : on est plus exigeant
                elif accord < .75 or np.hypot(*(q - p)[:2]) > 1.2: continue
                else: p, n = q, int(n * accord)
            R.append((p, n))
        R.sort(key=lambda x: -x[1])
        self.candidats = R
        if not R: return self.c['pose'][ordre[0]], 0
        p, n = R[0]                                                 # test d'ambiguïté : un autre lieu convient-il aussi bien ?
        rival = max([m for q, m in R[1:] if np.hypot(*(q - p)[:2]) > .7], default=0)
        return p, (n if rival < .7 * n else 0)

    def odometrie(self):
        """Odométrie imparfaite (3 % d'erreur + biais de cap) : comme de vrais encodeurs, elle dérive."""
        p = self.r.vrai
        if self.odo is None: self.prec, self.odo = p, np.zeros(3)
        if p is not self.prec:
            d = compose(inverse(self.prec), p); dist = np.hypot(*d[:2])
            self.odo = compose(self.odo, d * [1.03, 1.03, 1.02] + [0, 0, .02 * dist + self.alea.normal(0, .01) * dist ** .5]); self.prec = p
        return self.odo

    def pose(self): return compose(self.corr, self.odometrie())

    def voir(self, autour=None):
        """S'arrête, prend une photo, renvoie (image, profondeur, pose trouvée, nombre de points)."""
        self.r.vitesse(0, 0); t = self.r.t
        while self.r.t < t + .5: self.r.tourner(); self.odometrie()
        img, prof, _ = self.r.image(); self.odometrie()
        return (img, prof) + self.reconnaitre(img, prof, autour)

    def recaler(self, parcouru):
        """En route : corrige la dérive. La correction permise augmente avec la distance depuis le dernier recalage."""
        est = self.pose(); _, prof, p, n = self.voir(est); est = self.pose(); permis = .25 + .1 * parcouru
        if n < SEUIL or np.hypot(*(p - est)[:2]) > permis:          # pas de lieu reconnu : profondeur seule
            p, accord = self.affiner(prof, est)
            if accord is None or accord < .85 or np.hypot(*(p - est)[:2]) > min(.3, permis): return False
        self.corr = compose(p, inverse(self.odometrie())); return True

    def localiser(self):
        """Au départ, position inconnue : chaque vue vote pour une ou plusieurs positions possibles.
        On accepte une position soutenue par au moins deux vues, et nettement devant les autres."""
        vues = []; meilleur = (0, None)
        for essai in range(18):
            self.voir(); o = inverse(self.odometrie())              # même repère pour toutes les vues
            vues.append([(compose(p, o), n) for p, n in self.candidats if n >= 6])
            votes = []
            for c, _ in (x for v in vues for x in v):
                ici = compose(c, self.odometrie())
                def soutien(v):                                     # meilleur candidat de la vue v d'accord avec c
                    e = [(n, compose(q, self.odometrie())) for q, n in v]
                    return max([n for n, q in e if np.hypot(*(q - ici)[:2]) < .5 and abs(angle(q[2] - ici[2])) < .25], default=0)
                s = [soutien(v) for v in vues]; votes.append((sum(s), sum(x > 0 for x in s), c, ici))
            if votes:
                meilleur = max(votes, key=lambda v: (v[1] > 1, v[0])); total, nb, c, ici = meilleur
                rival = max([v[0] for v in votes if np.hypot(*(v[3] - ici)[:2]) > 1], default=0)
                if nb >= 2 and total >= 25 and total > 1.5 * rival: self.corr = c; return True
            self.pivoter(math.radians(50))
            if essai == 8:                                          # un tour sans certitude : avancer un peu
                t = self.r.t
                while self.r.t < t + 3 and self.r.sonar > .6: self.r.vitesse(.25, 0); self.r.tourner(); self.odometrie()
        if len(meilleur) == 4: self.corr = meilleur[2]
        return False

    def pivoter(self, a):
        but = angle(self.pose()[2] + a); t = self.r.t
        while abs(e := angle(but - self.pose()[2])) > .05 and self.r.t < t + 12:
            self.r.vitesse(0, np.sign(e) * max(.15, min(1, abs(2 * e)))); self.r.tourner()
        self.r.vitesse(0, 0)

    # ---------- objectif ----------
    def chercher(self, mot, n=40):
        """Positions possibles de l'objet : CLIP choisit les photos, OWL-ViT y localise l'objet."""
        if mot in self.catalogue: return [(s, np.array(p)) for s, p in self.catalogue[mot]]
        s = self.c['clip'] @ self.v.clip_texte(mot); groupes = []
        for i in np.argsort(-s)[:n]:
            for sc, (x1, y1, x2, y2) in self.v.detecter(self.c['img'][i], mot):
                u, v = (x1 + x2) / 2, (y1 + y2) / 2; dx, dy = (x2 - x1) / 4, (y2 - y1) / 4
                z = self.c['prof'][i][int(max(0, v - dy)):int(v + dy) + 1, int(max(0, u - dx)):int(u + dx) + 1].astype(float); z = z[z > .1]
                if not len(z) or np.percentile(z, 30) > 7: continue
                z = np.percentile(z, 30)
                p = compose(self.c['pose'][i], (z + CAM[0], -(u - CX) * z / F, 0))[:2]
                for g in groupes:
                    if np.hypot(*(np.mean(g['p'], 0) - p)) < .9: g['p'].append(p); g['s'].append(sc); break
                else: groupes.append({'p': [p], 's': [sc]})
        # un vrai objet est vu avec un bon score ET sur plusieurs photos
        return sorted([(max(g['s']) * min(1, .5 + len(g['p']) / 6), np.median(g['p'], 0)) for g in groupes], key=lambda g: -g[0])

    def objectif(self, but):
        """Transforme l'objectif en ('pose', x y cap) ou ('objet', x y)."""
        a, b = comprendre(but); print(f'Compris : objet = {a}' + (f', près de = {b}' if b else ''))
        A = self.chercher(a)
        if b and A:
            B = self.chercher(b)
            if B: A = [g for g in A if g[0] > .3 * A[0][0]]; A.sort(key=lambda g: np.hypot(*(g[1] - B[0][1])) if np.hypot(*(g[1] - B[0][1])) > .5 or a != b else 99)
        elif a == 'tree' and A: A = sorted([g for g in A if g[0] > .5 * A[0][0]], key=lambda g: np.hypot(*(g[1] - self.pose()[:2])))
        if A: print(f'Objet trouvé en {np.round(A[0][1], 2)} (confiance {A[0][0]:.2f})'); return 'objet', A[0][1]
        i = int(np.argmax(self.c['clip'] @ self.v.clip_texte(a))); print('Objet non détecté : je vais à la photo la plus ressemblante (CLIP)')
        return 'pose', self.c['pose'][i]

    def aller_image(self, fichier):
        """Objectif = photo. Essaie plusieurs lieux possibles et compare la vue à l'arrivée avec la photo."""
        but = cv2.resize(cv2.cvtColor(cv2.imread(fichier), cv2.COLOR_BGR2RGB), (480, 360)); _, z = self.v.dino(but)
        ordre = np.argsort(-(self.c['lieu'] @ vlad(z, self.c['voc'])))[:15]; c = self.c
        R = [self.v.position(but, z, c['img'][i], c['zones'][i].astype(np.float32), c['prof'][i].astype(np.float32), c['pose'][i]) for i in ordre]
        # candidats : poses calculées bien appuyées, puis photos de la carte les plus ressemblantes
        C = [p for p, n in sorted([r for r in R if r[0] is not None and r[1] >= 20], key=lambda r: -r[1])] + [c['pose'][i] for i in ordre]
        H = []
        for p in C:
            if all(np.hypot(*(p - h)[:2]) > 1 or abs(angle(p[2] - h[2])) > .8 for h in H): H.append(p)
        for k, h in enumerate(H[:5]):
            print(f'Hypothèse {k + 1} : {np.round(h, 2)}')
            if not self.suivre('pose', h): continue
            img, prof, _, _ = self.voir(self.pose()); _, zi = self.v.dino(img)
            p, n = self.v.position(but, z, img, zi, prof, self.pose())
            if n >= 30 and np.hypot(*(p - self.pose())[:2]) < 2.5:
                print(f'Vue confirmée ({n} points communs avec la photo)')
                return self.suivre('pose', p) if np.hypot(*(p - self.pose())[:2]) > .2 else True
            print(f'La vue ne correspond pas à la photo ({n} points)')
        return False

    # ---------- planification et conduite ----------
    def planifier(self, genre, but):
        """Plus court chemin (Dijkstra) en restant loin des obstacles."""
        marge = distance_transform_edt(~(self.c['obstacle'] | self.extra)) * PAS
        ok = self.c['libre'] | (marge > .5); ok &= marge > RAYON
        dep = np.array(cellule(*self.pose()[:2])); L = np.argwhere(ok)
        dep = tuple(L[np.argmin(((L - dep) ** 2).sum(1))]); cout = 1 + 3 * np.exp(-(marge - RAYON) / .12)
        idx = np.arange(NX * NY).reshape(NX, NY); li, co, va = [], [], []
        for a, b in ((1, 0), (0, 1), (1, 1), (1, -1)):
            A = (slice(0, NX - a), slice(max(0, -b), NY - max(0, b))); B = (slice(a, NX), slice(max(0, b), NY - max(0, -b)))
            m = ok[A] & ok[B]; li.append(idx[A][m]); co.append(idx[B][m]); va.append(((cout[A] + cout[B])[m]) / 2 * math.hypot(a, b) * PAS)
        g = coo_matrix((np.concatenate(va), (np.concatenate(li), np.concatenate(co))), shape=(NX * NY,) * 2).tocsr()
        dist, pred = dijkstra(g, directed=False, indices=idx[dep], return_predecessors=True); dist = dist.reshape(NX, NY)
        gx, gy = np.mgrid[0:NX, 0:NY]; d = np.hypot(X0 + (gx + .5) * PAS - but[0], Y0 + (gy + .5) * PAS - but[1])
        note = np.where(np.isfinite(dist), np.maximum(d, .75 if genre == 'objet' else 0) + .02 * dist, np.inf)
        if not np.isfinite(note).any(): return None
        n = idx[np.unravel_index(np.argmin(note), note.shape)]; ch = []
        while n >= 0: ch.append((X0 + (n // NY + .5) * PAS, Y0 + (n % NY + .5) * PAS)); n = pred[n]
        return np.array(ch[::-1])

    def suivre(self, genre, but, limite=240):
        t0 = self.r.t; ch = self.planifier(genre, but); parcouru = 0; avant = self.r.vrai[:2]
        self.dernier = 0
        while ch is not None and self.r.t < t0 + limite:
            self.r.tourner(); p = self.pose(); d = np.hypot(*(self.r.vrai[:2] - avant))
            if d > .02: parcouru += d; self.distance += d; avant = self.r.vrai[:2]
            if np.hypot(*(ch[-1] - p[:2])) < .12: break
            if parcouru > 2:                                        # recalage visuel : corrige la dérive
                self.dernier += parcouru; parcouru = 0; self.dernier = 0 if self.recaler(self.dernier) else self.dernier; ch = self.planifier(genre, but); continue
            if self.r.sonar < .18:                                  # arrêt d'urgence HC-SR04 (comme le PFE)
                q = compose(p, (.45, 0, 0)); i, j = cellule(*q[:2]); self.extra[i - 1:i + 2, j - 1:j + 2] = True; t = self.r.t
                while self.r.t < t + 1.2: self.r.vitesse(-.15, 0); self.r.tourner(); self.odometrie()
                self.recaler(self.dernier + parcouru); ch = self.planifier(genre, but); continue
            i = int(np.argmin(np.hypot(*(ch - p[:2]).T))); c = ch[min(i + 4, len(ch) - 1)]
            e = angle(math.atan2(*(c - p[:2])[::-1]) - p[2]); self.r.vitesse(VMAX * max(0, 1 - abs(e) / .7), 2.5 * e)
        self.r.vitesse(0, 0)
        if ch is None: print('Aucun chemin trouvé'); return False
        arrive = np.hypot(*(ch[-1] - self.pose()[:2])) < .2 and np.hypot(*(ch[-1] - but[:2])) < 1.5
        cap = but[2] if genre == 'pose' else math.atan2(*(but[:2] - self.pose()[:2])[::-1])
        self.pivoter(angle(cap - self.pose()[2])); return bool(arrive)

    def aller(self, but, depart=STATION):
        if os.environ.get('DEPART') == 'inconnu': sur = self.localiser()   # test avancé
        else:                                                       # normal : départ connu (station ou fin de la mission précédente)
            self.odo = None; self.corr = np.array(depart, float); sur = self.recaler(0)
        p = self.pose()
        print(f'Localisé en {np.round(p, 2)} ({"confirmé" if sur else "INCERTAIN"}) ; erreur réelle {np.hypot(*(p - self.r.vrai)[:2]):.2f} m')
        ok = self.aller_image(but) if os.path.exists(but) else self.suivre(*self.objectif(but))
        print('Arrivé.' if ok else 'Objectif non atteint.', 'Position :', np.round(self.pose(), 2)); return ok


def main():
    but = ' '.join(remove_ros_args(sys.argv)[1:])
    if not but: raise SystemExit('Usage : ros2 run agribot_nav aller "va au tracteur"   (ou le chemin d\'une photo)')
    nav = Navigateur(); depart = json.load(open(DERNIERE)) if os.path.exists(DERNIERE) else STATION
    try: nav.aller(but, depart)
    except KeyboardInterrupt: pass
    finally:
        if rclpy.ok(): nav.r.vitesse(0, 0)
        if nav.odo is not None: json.dump([float(v) for v in nav.pose()], open(DERNIERE, 'w'))
    img, _, _ = nav.r.image(); f = os.path.join(DATA, '..', '..', 'results', 'arrivee.png')
    cv2.imwrite(f, img[..., ::-1]); print('Photo prise à l\'arrivée :', os.path.normpath(f))


if __name__ == '__main__':
    main()
