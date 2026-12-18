"""Modèles fondationnels PRÉ-ENTRAÎNÉS (aucun entraînement ici) + calcul de position à partir d'une image.

DINOv2 : « à quoi ressemble ce lieu ? »        -> reconnaissance de lieux
CLIP   : « cette image correspond-elle au texte ? » -> recherche par le langage
OWL-ViT: « où est l'objet dans l'image ? »      -> détection d'objets par leur nom
"""
import cv2
import numpy as np
import torch
from PIL import Image as PIL
from transformers import AutoModel, CLIPModel, CLIPProcessor, OwlViTForObjectDetection, OwlViTProcessor
from agribot_nav.robot import CAM, CX, CY, F, compose, inverse

K = np.array([[F, 0, CX], [0, F, CY], [0, 0, 1]])
DEV = 'cuda' if torch.cuda.is_available() else 'cpu'
norme = lambda x: x / np.linalg.norm(x, axis=-1, keepdims=True)


def vocabulaire(zones, k=32, tours=15):
    """Regroupe les zones de la carte en k « mots visuels » (k-moyennes)."""
    g = torch.Generator().manual_seed(0); x = torch.from_numpy(zones.reshape(-1, zones.shape[-1]).astype(np.float32))
    x = x[torch.randperm(len(x), generator=g)[:40000]].to(DEV); c = x[:k].clone()
    for _ in range(tours):
        a = (x @ c.T).argmax(1)
        c = torch.nn.functional.normalize(torch.stack([x[a == i].mean(0) if (a == i).any() else c[i] for i in range(k)]), dim=1)
    return c.cpu().numpy()


def vlad(zones, voc):
    """Descripteur du lieu selon AnyLoc : somme des écarts entre chaque zone et son mot visuel."""
    z = zones.astype(np.float32); a = (z @ voc.T).argmax(1); v = np.zeros_like(voc)
    np.add.at(v, a, z - voc[a])
    return norme((v / (np.linalg.norm(v, axis=1, keepdims=True) + 1e-8)).ravel())


class Vision:
    def __init__(self):
        self.m_dino = AutoModel.from_pretrained('facebook/dinov2-small').to(DEV).eval()
        self.m_clip = None; self.m_owl = None; self.sift = cv2.SIFT_create(1500)

    @torch.no_grad()
    def dino(self, img):
        """Renvoie un descripteur simple du lieu (CLS + GeM) et les descripteurs locaux (24 x 32 zones)."""
        x = torch.from_numpy(cv2.resize(img, (448, 336))).to(DEV).permute(2, 0, 1)[None].float() / 255
        x = (x - x.new_tensor([.485, .456, .406])[:, None, None]) / x.new_tensor([.229, .224, .225])[:, None, None]
        h = self.m_dino(x).last_hidden_state[0]; cls, zones = h[0], h[1:]
        gem = zones.clamp(min=1e-6).pow(3).mean(0).pow(1 / 3)       # moyenne « GeM » des zones
        n = torch.nn.functional.normalize
        return torch.cat([n(cls, dim=0), n(gem, dim=0)]).cpu().numpy() / 2 ** .5, n(zones, dim=1).cpu().numpy()

    def _clip(self):
        if self.m_clip is None:
            self.p_clip = CLIPProcessor.from_pretrained('openai/clip-vit-base-patch32', use_fast=False)
            self.m_clip = CLIPModel.from_pretrained('openai/clip-vit-base-patch32').to(DEV).eval()
        return self.m_clip

    @torch.no_grad()
    def clip_image(self, img):
        self._clip(); e = self.p_clip(images=PIL.fromarray(img), return_tensors='pt').to(DEV)
        return norme(self._clip().get_image_features(**e)[0].cpu().numpy())

    @torch.no_grad()
    def clip_texte(self, t):
        self._clip(); e = self.p_clip(text=[f'a photo of {t}'], return_tensors='pt', padding=True).to(DEV)
        return norme(self._clip().get_text_features(**e)[0].cpu().numpy())

    @torch.no_grad()
    def detecter(self, img, mot, seuil=.1):
        """Liste de (score, boîte x1 y1 x2 y2) pour l'objet nommé `mot` (anglais)."""
        if self.m_owl is None:
            self.p_owl = OwlViTProcessor.from_pretrained('google/owlvit-base-patch32', use_fast=False)
            self.m_owl = OwlViTForObjectDetection.from_pretrained('google/owlvit-base-patch32').to(DEV).eval()
        e = self.p_owl(text=[[f'a photo of a {mot}']], images=PIL.fromarray(img), return_tensors='pt').to(DEV)
        r = self.p_owl.post_process_object_detection(self.m_owl(**e), threshold=seuil, target_sizes=torch.tensor([img.shape[:2]]))[0]
        return [(float(s), b.cpu().numpy()) for s, b in zip(r['scores'], r['boxes'])]

    def position(self, img, zones, img_c, zones_c, prof_c, pose_c):
        """Pose du robot qui a pris `img`, sachant l'image `img_c` de la carte (profondeur et pose connues).
        On apparie des points entre les deux images, puis PnP + RANSAC. Renvoie (pose, nombre de points cohérents)."""
        def pnp(a, b):
            if len(a) < 8: return None, 0
            z = prof_c[np.clip(b[:, 1].astype(int), 0, 359), np.clip(b[:, 0].astype(int), 0, 479)]
            ok = (z > .1) & (z < 9); a, b, z = a[ok], b[ok], z[ok]
            if len(a) < 8: return None, 0
            p3 = np.stack([(b[:, 0] - CX) * z / F, (b[:, 1] - CY) * z / F, z], 1).astype(np.float64)
            ok, rv, tv, ins = cv2.solvePnPRansac(p3, a.astype(np.float64), K, None, iterationsCount=300, reprojectionError=seuil, flags=cv2.SOLVEPNP_EPNP)
            if not ok or ins is None or len(ins) < 8: return None, 0
            i = ins[:, 0]; rv, tv = cv2.solvePnPRefineLM(p3[i], a[i].astype(np.float64), K, None, rv, tv)
            R = cv2.Rodrigues(rv)[0].T; c = (-R @ tv)[:, 0]; av = R[:, 2]
            if abs(c[1]) > .25 or abs(av[1]) > .2: return None, 0   # le robot roule à plat
            rel = np.array([c[2], -c[0], np.arctan2(-av[0], av[2])]); cam = np.array([CAM[0], 0, 0])
            return compose(pose_c, compose(cam, compose(rel, inverse(cam)))), len(i)
        seuil = 3.0
        ka, da = self.sift.detectAndCompute(cv2.cvtColor(img, cv2.COLOR_RGB2GRAY), None)
        kb, db = self.sift.detectAndCompute(cv2.cvtColor(img_c, cv2.COLOR_RGB2GRAY), None)
        meilleur = (None, 0)
        if da is not None and db is not None and len(kb) > 1:
            m = [x[0] for x in cv2.BFMatcher().knnMatch(da, db, k=2) if x[0].distance < .75 * x[1].distance]
            if m: meilleur = pnp(np.array([ka[x.queryIdx].pt for x in m]), np.array([kb[x.trainIdx].pt for x in m]))
        if meilleur[1] < 20:                                        # peu de points précis : zones DINOv2
            s = zones @ zones_c.T; j = s.argmax(1); i = np.arange(len(j)); ok = s.argmax(0)[j] == i
            c = lambda k: np.stack([(k % 32 + .5) * 15, (k // 32 + .5) * 15], 1)
            seuil = 12.0; r = pnp(c(i[ok]), c(j[ok]))
            if r[1] > 2 * meilleur[1]: meilleur = (r[0], r[1] // 2)  # moins précis, donc compte moitié
        return meilleur
